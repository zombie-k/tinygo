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
import queue
import threading
import time
from dataclasses import dataclass

# 注意：PyPI 上还有一个无关的 `serial` 序列化库。必须安装 pyserial，
# 它提供 serial.Serial 与 serial.tools.list_ports。这里做兼容检测，
# 缺依赖时给出明确提示，而不是在导入阶段直接崩溃。
try:
    import serial
    from serial.tools import list_ports
    _HAS_PYSERIAL = hasattr(serial, "Serial")
except Exception:
    serial = None  # type: ignore[assignment]
    list_ports = None  # type: ignore[assignment]
    _HAS_PYSERIAL = False

import protocol as proto


@dataclass
class FrameEvent:
    """一次串口事件：tx/rx/err/raw（非协议字节，原样文本）。"""

    direction: str
    packet: dict
    ts: float
    raw: bytes | None = None


class SerialClient:
    """pyserial 的薄封装，负责连接、读线程、解析与发送统计。"""

    def __init__(self) -> None:
        self._ser = None
        self._parser = proto.Parser()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._seq = 0
        self._raw_line = bytearray()  # 非协议字节按行拼到 \n 再上报
        self.events: queue.Queue[FrameEvent] = queue.Queue(maxsize=1024)
        self.port = ""
        self.baud = 115200
        self.tx_count = 0
        self.rx_count = 0
        self.error_count = 0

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
            return self._ser is not None and getattr(self._ser, "is_open", False)

    # ------------------------------------------------------------ 连接/断开
    def connect(self, port: str, baud: int = 115200) -> None:
        """打开串口并启动读线程；失败时抛出异常，由 UI 显示。"""
        if not _HAS_PYSERIAL:
            raise RuntimeError("未安装 pyserial，请执行: python3 -m pip install pyserial")
        self.disconnect()
        # 显式设置 write_timeout=0.2s，防止 /dev/rfcomm0 卡顿时持锁永久阻塞 GUI 与急停
        ser = serial.Serial(port, baud, timeout=0.05, write_timeout=0.2)
        stop_evt = threading.Event()
        parser = proto.Parser()
        with self._lock:
            self._ser = ser
            self._stop = stop_evt
            self._parser = parser
            self._raw_line.clear()
            self.port = port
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
        """停止读线程并关闭串口；幂等，可在任意线程调用。"""
        with self._lock:
            stop_evt = self._stop
            stop_evt.set()
            ser, self._ser = self._ser, None
            t, self._thread = self._thread, None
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

    def send(self, dev: int, cmd: int, payload: bytes = b"") -> int:
        """发送一条 REQ 帧；返回序号。未连接或短写时抛 RuntimeError。"""
        with self._lock:
            ser = self._ser
            if ser is None or not getattr(ser, "is_open", False):
                raise RuntimeError("串口未连接")
            self._seq = (self._seq + 1) & 0xFF
            seq = self._seq
            frame = proto.encode_request(dev, cmd, seq, payload)
            written = ser.write(frame)
            if written != len(frame):
                raise RuntimeError(f"串口短写: {written}/{len(frame)}")
            self.tx_count += 1
        pkt = {"type": proto.TYPE_REQ, "dev": dev, "cmd": cmd, "seq": seq, "payload": bytes(payload)}
        self._put_event(FrameEvent("tx", pkt, time.time(), frame))
        return seq
