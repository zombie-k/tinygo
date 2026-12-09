"""串口客户端：连接 STM32、后台组帧、事件队列与请求发送。

================================================================================
线程/数据流（先看这里）
================================================================================
Tk 主线程                        读线程（daemon）
    │                                  │
    │ send(dev,cmd,payload)            │ serial.read(64)
    │   ├─ seq = (seq+1)&0xFF          │   ├─ Parser.feed() 处理粘包/半帧
    │   ├─ encode_request(...)         │   ├─ 完整帧 → events.put(RX)
    │   ├─ [lock] serial.write         │   └─ 异常 → events.put(ERR)
    │   └─ events.put(TX)              │
    │                                  │
    └─ drain() 每 50ms 取事件 <────────┘
--------------------------------------------------------------------------------
关键约定：
- 读线程绝不碰 Tk 控件；UI 只通过 `drain()` 消费事件，避免跨线程 GUI 调用。
- 写串口用锁串行化；`seq` 每帧递增，固件在 RSP 中原样回填。
- Parser 跨 read 保留半帧状态，自动处理粘包、拆包、噪声与坏 CRC。
- 未连接/短写会抛异常；UI 捕获后显示并退出 UART 驾驶。
================================================================================
"""
from __future__ import annotations

import glob
import json
import queue
import socket
import threading
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

# 注意：PyPI 上还有一个无关的 `serial` 序列化库。必须安装 pyserial，
# 它提供 serial.Serial 与 serial.tools.list_ports。这里做兼容检测，
# 缺依赖时给出明确提示，而不是在导入阶段直接崩溃（UDP 模式不依赖 pyserial）。
try:
    import serial
    from serial.tools import list_ports
    _HAS_PYSERIAL = hasattr(serial, "Serial")
except Exception:
    serial = None  # type: ignore[assignment]
    list_ports = None  # type: ignore[assignment]
    _HAS_PYSERIAL = False

import protocol as proto
import relay


def parse_endpoint(raw: str) -> Tuple[str, str]:
    """解析统一端点字符串：返回 ('udp', 'host:port') 或 ('serial', '/dev/ttyUSB0')。"""
    s = raw.strip()
    if not s:
        raise ValueError("empty endpoint")
    if s.startswith("udp://"):
        addr = s[len("udp://") :].rstrip("/")
        if ":" not in addr:
            raise ValueError(f"invalid udp endpoint (missing port): {raw}")
        host, port_str = addr.rsplit(":", 1)
        if not host or not port_str.isdigit():
            raise ValueError(f"invalid udp endpoint: {raw}")
        port_num = int(port_str)
        if port_num < 1 or port_num > 65535:
            raise ValueError(f"invalid udp port (1..65535): {raw}")
        return "udp", f"{host}:{port_num}"
    if s.startswith("serial://"):
        dev = s[len("serial://") :].strip()
        if not dev:
            raise ValueError(f"invalid serial endpoint: {raw}")
        return "serial", dev
    return "serial", s


def split_host_port(addr: str) -> Tuple[str, int]:
    host, port_str = addr.rsplit(":", 1)
    return host, int(port_str)


@dataclass
class FrameEvent:
    """一次串口/UDP 通信事件，供 UI 线程经 drain() 非阻塞消费。"""

    direction: str          # 事件类别："tx"(发送)、"rx"(收到协议帧)、"err"(传输错误)、"raw"(非协议文本行)
    packet: dict            # 解析后的帧字典（含 type/dev/cmd/seq/payload 或 error/text）
    ts: float               # 事件产生的本地时间戳（time.time() 秒）
    raw: bytes | None = None  # 可选原始线上字节流（用于调试日志十六进制展示）


class SerialClient:
    """统一传输客户端（兼容直连串口 serial:// 与经树莓派 car-agent 的 udp:// 隧道）。"""

    def __init__(self) -> None:
        self._ser = None                                    # pyserial.Serial 实例（仅 serial:// 模式有效）
        self._udp_sock: Optional[socket.socket] = None      # UDP 套接字（仅 udp:// 模式有效）
        self._udp_addr: Optional[Tuple[str, int]] = None    # 树莓派 car-agent 目标 (host, port)
        self._udp_fid = 0                                   # 上行 UDP 分片外层 FrameID 计数器
        self._udp_want_video = True                         # 向 car-agent 保活订阅时是否请求视频流
        self._parser = proto.Parser()                       # STM32 v1 协议流式解码器（处理粘包/半帧/CRC）
        self._lock = threading.Lock()     # 仅保护状态/统计/媒体快照（永不跨阻塞 I/O 持有，防 GUI 锁护航）
        self._tx_lock = threading.Lock()  # 仅串行化串口/UDP 写出 I/O
        self._conn_gen = 0                # 连接代数令牌：防止异步阻塞 open() 在 disconnect() 之后复活旧连接
        self._stop = threading.Event()                      # 后台读线程停止信号
        self._thread: threading.Thread | None = None        # 后台接收（及 UDP 保活）守护线程
        self._seq = 0                                       # 协议请求帧 Seq 序号（0..255 回绕）
        self._raw_line = bytearray()  # 非协议字节按行拼到 \n 再上报
        self.events: queue.Queue[FrameEvent] = queue.Queue(maxsize=1024)  # 有界事件队列（满时丢最旧）
        self.port = ""                                      # 当前连接的端点标识（串口路径或 udp://host:port）
        self.baud = 115200                                  # 串口波特率（默认 115200）
        self.tx_count = 0                                   # 累计发送协议帧数（由 _lock 保护）
        self.rx_count = 0                                   # 累计接收有效协议帧数（由 _lock 保护）
        self.error_count = 0                                # 累计传输/CRC 错误计数（由 _lock 保护）
        # UDP 模式下收到的最新同步媒体帧与树莓派 Agent 状态（均由 _lock 保护）
        self._media_seq = 0                                 # 最新同步媒体帧单调序号（供 UI 去重渲染）
        self._media_meta: Optional[Dict] = None             # 最新视觉 Meta JSON（检测框、误差、状态、帧率）
        self._media_jpeg: bytes = b""                       # 与 _media_meta 同帧配对的原始 JPEG 字节
        self._agent_state: Optional[Dict] = None            # 树莓派 Agent 状态快照（owner、视觉参数等）

    def _put_event(self, ev: FrameEvent) -> None:
        """有界入队：队列满时丢弃最旧事件，避免高频噪声耗尽内存。"""
        try:
            self.events.put_nowait(ev)
        except queue.Full:
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            try:
                self.events.put_nowait(ev)
            except queue.Full:
                pass

    # ------------------------------------------------------------------ 端口
    @staticmethod
    def list_ports() -> list[str]:
        """返回系统串口，并补充蓝牙常用的 /dev/rfcomm0（即使当前不存在）。

        没有 pyserial 时退化为 glob，至少能让 --list-ports 和界面选择框工作。
        """
        if _HAS_PYSERIAL and list_ports is not None:
            ports = [p.device for p in list_ports.comports()]
        else:
            ports = []
            for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/rfcomm*", "COM*"):
                ports.extend(glob.glob(pattern))
        ports = sorted(set(ports))
        for extra in ("/dev/rfcomm0",):
            if extra not in ports:
                ports.append(extra)
        return ports

    @property
    def connected(self) -> bool:
        with self._lock:
            if self._udp_sock is not None:
                return True
            return self._ser is not None and getattr(self._ser, "is_open", False)

    @property
    def is_udp(self) -> bool:
        with self._lock:
            return self._udp_sock is not None

    def latest_media(self) -> Tuple[int, Optional[Dict], bytes]:
        with self._lock:
            return self._media_seq, self._media_meta, self._media_jpeg

    def latest_agent_state(self) -> Optional[Dict]:
        with self._lock:
            return dict(self._agent_state) if self._agent_state is not None else None

    def stats(self) -> Tuple[int, int, int]:
        with self._lock:
            return self.tx_count, self.rx_count, self.error_count

    # ------------------------------------------------------------ 连接/断开
    def connect(self, port: str, baud: int = 115200) -> None:
        """打开统一端点（serial:///dev/ttyUSB0、裸串口路径或 udp://host:port）。"""
        kind, addr = parse_endpoint(port)
        self.disconnect()
        with self._lock:
            self._conn_gen += 1
            gen = self._conn_gen
        if kind == "udp":
            host, uport = split_host_port(addr)
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(0.05)
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 << 20)
            except OSError:
                pass
            stop_evt = threading.Event()
            parser = proto.Parser()
            with self._lock:
                if self._conn_gen != gen:
                    sock.close()
                    return
                self._udp_sock = sock
                self._udp_addr = (host, uport)
                self._udp_fid = 0
                self._stop = stop_evt
                self._parser = parser
                self._raw_line.clear()
                self._media_seq = 0
                self._media_meta = None
                self._media_jpeg = b""
                self._agent_state = None
                self.port = f"udp://{host}:{uport}"
                self.baud = baud
                t = threading.Thread(
                    target=self._udp_reader,
                    args=(sock, (host, uport), stop_evt, parser),
                    daemon=True,
                    name="relay-udp-reader",
                )
                self._thread = t
            try:
                self.send_agent_cmd({"op": relay.OP_SUBSCRIBE, "want_video": self._udp_want_video})
            except Exception:
                with self._lock:
                    if self._udp_sock is sock:
                        self._udp_sock = None
                        self._udp_addr = None
                        self._thread = None
                try:
                    sock.close()
                except Exception:
                    pass
                raise
            t.start()
            return

        if not _HAS_PYSERIAL:
            raise RuntimeError("未安装 pyserial，请执行: python3 -m pip install pyserial")
        # 显式设置 write_timeout=0.2s，防止 /dev/rfcomm0 卡顿时持锁永久阻塞 GUI 与急停
        ser = serial.Serial(addr, baud, timeout=0.05, write_timeout=0.2)
        stop_evt = threading.Event()
        parser = proto.Parser()
        with self._lock:
            if self._conn_gen != gen:
                # 阻塞 open() 期间已触发 disconnect() 或更新的 connect()：立刻关闭废弃句柄避免僵尸连接复活
                try:
                    ser.close()
                except Exception:
                    pass
                return
            self._ser = ser
            self._stop = stop_evt
            self._parser = parser
            self._raw_line.clear()
            self.port = addr
            self.baud = baud
            t = threading.Thread(
                target=self._reader,
                args=(ser, stop_evt, parser),
                daemon=True,
                name="serial-reader",
            )
            self._thread = t
        t.start()

    def disconnect(self) -> None:
        """停止读线程并关闭串口或 UDP 套接字；幂等，可在任意线程调用。"""
        with self._lock:
            self._conn_gen += 1
            stop_evt = self._stop
            stop_evt.set()
            ser, self._ser = self._ser, None
            sock, self._udp_sock = self._udp_sock, None
            uaddr, self._udp_addr = self._udp_addr, None
            t, self._thread = self._thread, None
        if sock is not None and uaddr is not None:
            try:
                raw = json.dumps({"op": relay.OP_UNSUBSCRIBE}).encode("utf-8")
                for c in relay.split_chunks(relay.CHAN_AGENT_CMD, 0, raw):
                    sock.sendto(c, uaddr)
            except Exception:
                pass
            try:
                sock.close()
            except Exception:
                pass
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        if t is not None and t is not threading.current_thread():
            t.join(timeout=0.5)
        self._emit_raw_lines(flush=True)

    # ------------------------------------------------------------------ 读
    def _emit_raw_lines(self, data: bytes = b"", flush: bool = False) -> None:
        """把非协议字节按行（\\n）切成 raw 事件；无换行过长时整段刷出。"""
        out: list[FrameEvent] = []
        with self._lock:
            if data:
                self._raw_line.extend(data)
            while True:
                nl = self._raw_line.find(b"\n")
                if nl < 0:
                    break
                chunk = bytes(self._raw_line[: nl + 1])
                del self._raw_line[: nl + 1]
                text = chunk.decode("utf-8", errors="replace").rstrip("\r\n")
                if text:
                    out.append(FrameEvent("raw", {"text": text}, time.time(), chunk))
            if flush and self._raw_line:
                text = bytes(self._raw_line).decode("utf-8", errors="replace").rstrip("\r\n")
                self._raw_line.clear()
                if text:
                    out.append(FrameEvent("raw", {"text": text}, time.time()))
            elif len(self._raw_line) >= 200:
                text = bytes(self._raw_line).decode("utf-8", errors="replace")
                self._raw_line.clear()
                if text:
                    out.append(FrameEvent("raw", {"text": text}, time.time()))
        for ev in out:
            self._put_event(ev)

    def _reader(self, ser, stop_evt: threading.Event, parser: proto.Parser) -> None:
        consec_err = 0
        while not stop_evt.is_set():
            try:
                chunk = ser.read(64)
                consec_err = 0
            except Exception as exc:  # 串口拔出、rfcomm 瞬断、多进程抢占等
                if stop_evt.is_set():
                    return
                consec_err += 1
                with self._lock:
                    self.error_count += 1
                msg = str(exc)
                # /dev/rfcomm0 刚建链或短暂抖动时 pyserial 常抛 "readiness to read"，容忍前 5 次短暂重试
                if "readiness to read" in msg and consec_err <= 5:
                    if consec_err == 1:
                        self._put_event(FrameEvent("err", {"error": f"{msg} (retrying...)"}, time.time()))
                    stop_evt.wait(0.15)
                    continue
                self._put_event(FrameEvent("err", {"error": msg}, time.time()))
                try:
                    ser.close()
                except Exception:
                    pass
                with self._lock:
                    if self._ser is ser:
                        self._ser = None
                return
            if not chunk:
                continue
            # 完整协议帧走 rx；同步头之外的字节（固件 printf 等）走 raw。
            packets, noise = parser.feed_ex(chunk)
            for pkt in packets:
                with self._lock:
                    self.rx_count += 1
                self._put_event(FrameEvent("rx", pkt, time.time()))
            if noise:
                self._emit_raw_lines(noise)

    def drain(self, max_events: int = 200) -> list[FrameEvent]:
        """非阻塞取出最多 max_events 个事件，供 Tk 主循环批量处理。"""
        out: list[FrameEvent] = []
        for _ in range(max_events):
            try:
                out.append(self.events.get_nowait())
            except queue.Empty:
                break
        return out

    # ------------------------------------------------------------------ 写
    def next_seq(self) -> int:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFF
            return self._seq

    def _udp_reader(
        self,
        sock: socket.socket,
        uaddr: Tuple[str, int],
        stop_evt: threading.Event,
        parser: proto.Parser,
    ) -> None:
        reasm = relay.Reassembler(max_slots=4, timeout_s=0.25)
        last_sub = time.monotonic()
        while not stop_evt.is_set():
            now = time.monotonic()
            if now - last_sub >= 1.0:
                last_sub = now
                try:
                    # 显式使用本线程绑定的 (sock, uaddr)，避免重连竞态下把旧线程心跳写进新套接字。
                    with self._lock:
                        want_v = self._udp_want_video
                        self._udp_fid = (self._udp_fid + 1) & 0xFFFFFFFF
                        fid = self._udp_fid
                    sub_raw = json.dumps(
                        {"op": relay.OP_SUBSCRIBE, "want_video": want_v},
                        separators=(",", ":"),
                    ).encode("utf-8")
                    chunks = relay.split_chunks(relay.CHAN_AGENT_CMD, fid, sub_raw)
                    with self._tx_lock:
                        for c in chunks:
                            sock.sendto(c, uaddr)
                except Exception:
                    pass
            try:
                data, _ = sock.recvfrom(relay.MAX_PACKET_BYTES)
            except socket.timeout:
                continue
            except OSError as exc:
                if stop_evt.is_set():
                    return
                with self._lock:
                    self.error_count += 1
                self._put_event(FrameEvent("err", {"error": str(exc)}, time.time()))
                with self._lock:
                    if self._udp_sock is sock:
                        self._udp_sock = None
                        self._udp_addr = None
                try:
                    sock.close()
                except Exception:
                    pass
                return
            pkt = relay.decode_chunk(data)
            if pkt is None:
                continue
            payload = reasm.feed(pkt, now)
            if payload is None:
                continue
            if pkt.channel == relay.CHAN_PROTO_RX:
                packets, _ = parser.feed_ex(payload)
                for p in packets:
                    with self._lock:
                        self.rx_count += 1
                    self._put_event(FrameEvent("rx", p, time.time()))
            elif pkt.channel == relay.CHAN_AGENT_RSP:
                try:
                    rsp = json.loads(payload.decode("utf-8"))
                except Exception:
                    continue
                with self._lock:
                    self._agent_state = rsp
            elif pkt.channel == relay.CHAN_MEDIA_FRAME:
                decoded = relay.decode_media_frame(payload)
                if decoded is not None:
                    meta, jpeg = decoded
                    with self._lock:
                        self._media_seq += 1
                        self._media_meta = meta
                        self._media_jpeg = jpeg

    def send_agent_cmd(self, cmd: Dict) -> None:
        """在 UDP 模式下向树莓派 car-agent 发送控制面 JSON 信令。"""
        raw = json.dumps(cmd, separators=(",", ":")).encode("utf-8")
        with self._lock:
            sock = self._udp_sock
            uaddr = self._udp_addr
            if sock is None or uaddr is None:
                raise RuntimeError("未通过 udp:// 连接树莓派 car-agent")
            self._udp_fid = (self._udp_fid + 1) & 0xFFFFFFFF
            fid = self._udp_fid
        chunks = relay.split_chunks(relay.CHAN_AGENT_CMD, fid, raw)
        with self._tx_lock:
            for c in chunks:
                sock.sendto(c, uaddr)

    def send(self, dev: int, cmd: int, payload: bytes = b"") -> int:
        """发送一条 REQ 帧（串口或 UDP 透明路由）；返回序号。写 I/O 仅持 _tx_lock，不阻塞状态快照。"""
        with self._lock:
            self._seq = (self._seq + 1) & 0xFF
            seq = self._seq
            frame = proto.encode_request(dev, cmd, seq, payload)
            sock = self._udp_sock
            uaddr = self._udp_addr
            ser = self._ser
            fid = 0
            if sock is not None and uaddr is not None:
                self._udp_fid = (self._udp_fid + 1) & 0xFFFFFFFF
                fid = self._udp_fid
        if sock is not None and uaddr is not None:
            chunks = relay.split_chunks(relay.CHAN_PROTO_TX, fid, frame)
            with self._tx_lock:
                for c in chunks:
                    sock.sendto(c, uaddr)
            with self._lock:
                self.tx_count += 1
        else:
            if ser is None or not getattr(ser, "is_open", False):
                raise RuntimeError("串口/UDP 未连接")
            with self._tx_lock:
                written = ser.write(frame)
            if written != len(frame):
                raise RuntimeError(f"串口短写: {written}/{len(frame)}")
            with self._lock:
                self.tx_count += 1
        pkt = {"type": proto.TYPE_REQ, "dev": dev, "cmd": cmd, "seq": seq, "payload": bytes(payload)}
        self._put_event(FrameEvent("tx", pkt, time.time(), frame))
        return seq


# 别名：对外语义更准确，同时保留 SerialClient 兼容既有调用与单测。
CarClient = SerialClient
