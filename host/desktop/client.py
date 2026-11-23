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
    """一次串口事件：tx=已发送请求，rx=解析出的完整帧，err=串口异常。"""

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
        self.events: queue.Queue[FrameEvent] = queue.Queue()
        self.port = ""
        self.baud = 115200
        self.tx_count = 0
        self.rx_count = 0
        self.error_count = 0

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
        return self._ser is not None and getattr(self._ser, "is_open", False)

    # ------------------------------------------------------------ 连接/断开
    def connect(self, port: str, baud: int = 115200) -> None:
        """打开串口并启动读线程；失败时抛出异常，由 UI 显示。"""
        if not _HAS_PYSERIAL:
            raise RuntimeError("未安装 pyserial，请执行: python3 -m pip install pyserial")
        self.disconnect()
        self._ser = serial.Serial(port, baud, timeout=0.05)
        self.port = port
        self.baud = baud
        self._parser = proto.Parser()
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True, name="serial-reader")
        self._thread.start()

    def disconnect(self) -> None:
        """停止读线程并关闭串口；幂等，可在任意线程调用。"""
        self._stop.set()
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        self._thread = None

    # ------------------------------------------------------------------ 读
    def _reader(self) -> None:
        while not self._stop.is_set():
            ser = self._ser
            if ser is None:
                return
            try:
                chunk = ser.read(64)
            except Exception as exc:  # 串口拔出、驱动错误等
                if not self._stop.is_set():
                    self.error_count += 1
                    self.events.put(FrameEvent("err", {"error": str(exc)}, time.time()))
                return
            if not chunk:
                continue
            # Parser 可能一次产出多帧（粘包），全部入队，不能只取第一帧。
            for pkt in self._parser.feed(chunk):
                self.rx_count += 1
                self.events.put(FrameEvent("rx", pkt, time.time()))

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
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def send(self, dev: int, cmd: int, payload: bytes = b"") -> int:
        """发送一条 REQ 帧；返回序号。未连接或短写时抛 RuntimeError。"""
        if not self.connected:
            raise RuntimeError("串口未连接")
        seq = self.next_seq()
        frame = proto.encode_request(dev, cmd, seq, payload)
        with self._lock:
            written = self._ser.write(frame)
        if written != len(frame):
            raise RuntimeError(f"串口短写: {written}/{len(frame)}")
        self.tx_count += 1
        pkt = {"type": proto.TYPE_REQ, "dev": dev, "cmd": cmd, "seq": seq, "payload": bytes(payload)}
        self.events.put(FrameEvent("tx", pkt, time.time(), frame))
        return seq
