"""host/desktop/session.py — 单级事件驱动 CarSession（统一串口 / UDP 中继 / 仿真会话与状态真相源）。

线程与软依赖约定：
  - 后台运行独立读线程与保活线程；Qt 主线程仅通过 consume_dirty() 与快照查询交互（零阻塞 I/O）；
  - 软依赖：pyserial 仅在使用物理串口时惰性按需加载，UDP / Demo 模式零第三方依赖。

并发与锁不变量：
  - 仅保留 2 把锁：_io_lock（传输层连接/发送/关闭）与 _state_lock（遥测/日志/历史/脏标记/回调）；
  - 严格锁序：永不在持有 _state_lock 时调用阻塞 I/O 或获取 _io_lock；
  - 唯一 TelemetrySnapshot 真相源 + 单套 600 点历史 deque + _stop_gen 防急停后复活驱动；
  - 支持事件观察者与保活暂停，供 autotune.py 直接复用活跃连接（不中断连接、不黑屏、不禁用急停）。
"""
from __future__ import annotations

import collections
import glob
import json
import os
import socket
import struct
import threading
import time
from dataclasses import asdict, dataclass
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

import exporter
import protocol as proto
import relay
from sim_car import GIMBAL_PITCH_CENTER_AKEMAN, GIMBAL_PITCH_CENTER_ARCADE, GIMBAL_YAW_CENTER, SimCar

try:
    import serial
    from serial.tools import list_ports as _serial_list_ports

    HAS_PYSERIAL = hasattr(serial, "Serial")
except Exception:
    serial = None  # type: ignore[assignment]
    _serial_list_ports = None
    HAS_PYSERIAL = False

# 脏刷新位掩码（供 Qt UI 按 (rx_seq, dirty_bits) 增量刷新）
DIRTY_TEL = 1 << 0
DIRTY_MEDIA = 1 << 1
DIRTY_AGENT = 1 << 2
DIRTY_LOG = 1 << 3
DIRTY_CTRL = 1 << 4
DIRTY_TUNE = 1 << 5
DIRTY_ALL = DIRTY_TEL | DIRTY_MEDIA | DIRTY_AGENT | DIRTY_LOG | DIRTY_CTRL | DIRTY_TUNE

HISTORY_CAP = 600   # 60s @ 10Hz 单套历史缓冲
LOG_CAP = 400
KEEPALIVE_PERIOD_S = 0.15


def parse_endpoint(raw: str) -> Tuple[str, str, int]:
    """解析端点字符串，返回 (kind, host_or_dev, port)。kind ∈ {'serial', 'udp', 'demo'}。"""
    s = str(raw or "").strip()
    if not s:
        raise ValueError("端点不能为空")
    low = s.lower()
    if low.startswith("demo://"):
        car = s[7:].strip().lower() or "akeman"
        return "demo", car, 0
    if low.startswith("udp://"):
        body = s[6:].rstrip("/")
        if ":" not in body:
            raise ValueError(f"UDP 端点缺少端口: {raw}")
        host, port_s = body.rsplit(":", 1)
        host = host.strip("[] ")
        port = int(port_s)
        if not host or not (1 <= port <= 65535):
            raise ValueError(f"UDP 端点非法: {raw}")
        return "udp", host, port
    if low.startswith("serial://"):
        dev = s[9:].strip()
        if not dev:
            raise ValueError(f"串口端点为空: {raw}")
        return "serial", dev, 0
    return "serial", s, 0


def list_serial_ports() -> List[str]:
    """枚举本机可用串口（缺 pyserial 时退化到常见设备路径 glob）。"""
    if HAS_PYSERIAL and _serial_list_ports is not None:
        ports = sorted(p.device for p in _serial_list_ports.comports())
    else:
        found: List[str] = []
        for pat in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/rfcomm*", "/dev/cu.*"):
            found.extend(glob.glob(pat))
        ports = sorted(set(found))
    if "/dev/rfcomm0" not in ports and os.path.exists("/dev/rfcomm0"):
        ports.append("/dev/rfcomm0")
    return ports


@dataclass(frozen=True)
class TelemetrySnapshot:
    """全站唯一遥测状态快照（Protocol v2 24B 载荷 1:1 映射）。"""

    mode: int = proto.MODE_RC
    mode_name: str = "RC"
    flags: int = 0
    flags2: int = 0
    failsafe_reason: int = proto.FAILSAFE_NONE
    failsafe_reason_name: str = "NONE"
    throttle: int = 0
    turn: int = 0
    distance_mm: int = proto.DISTANCE_INVALID
    sensor_bits: int = 0
    ir_mask: int = 0
    line_mask: int = 0
    level: int = 40
    yaw_cdeg: int = 0
    yaw_deg: float = 0.0
    speed_l: int = 0
    speed_r: int = 0
    steer_deg: int = proto.ANGLE_INVALID
    sonar_deg: int = proto.ANGLE_INVALID
    gimbal_yaw_deg: int = proto.ANGLE_INVALID
    gimbal_pitch_deg: int = proto.ANGLE_INVALID
    uptime_ms16: int = 0
    odom_delta: int = 0
    odom_total: int = 0
    armed: bool = False
    ps2_ok: bool = False
    avoiding: bool = False
    obstacle: bool = False
    imu_ok: bool = False
    line_active: bool = False
    closed_loop: bool = False
    failsafe: bool = False
    steer_ackermann: bool = False
    mailbox_ovf: bool = False
    maneuver_state: int = proto.MANEUVER_IDLE
    maneuver_state_name: str = "IDLE"

    @classmethod
    def from_decoded(cls, d: Dict[str, Any], *, odom_total: int = 0) -> "TelemetrySnapshot":
        return cls(
            mode=int(d["mode"]),
            mode_name=str(d["mode_name"]),
            flags=int(d["flags"]),
            flags2=int(d["flags2"]),
            failsafe_reason=int(d["failsafe_reason"]),
            failsafe_reason_name=str(d["failsafe_reason_name"]),
            throttle=int(d["throttle"]),
            turn=int(d["turn"]),
            distance_mm=int(d["distance_mm"]),
            sensor_bits=int(d["sensor_bits"]),
            ir_mask=int(d["ir_mask"]),
            line_mask=int(d["line_mask"]),
            level=int(d["level"]),
            yaw_cdeg=int(d["yaw_cdeg"]),
            yaw_deg=float(d["yaw_deg"]),
            speed_l=int(d["speed_l"]),
            speed_r=int(d["speed_r"]),
            steer_deg=int(d["steer_deg"]),
            sonar_deg=int(d["sonar_deg"]),
            gimbal_yaw_deg=int(d["gimbal_yaw_deg"]),
            gimbal_pitch_deg=int(d["gimbal_pitch_deg"]),
            uptime_ms16=int(d["uptime_ms16"]),
            odom_delta=int(d["odom_delta"]),
            odom_total=int(odom_total),
            armed=bool(d["armed"]),
            ps2_ok=bool(d["ps2_ok"]),
            avoiding=bool(d["avoiding"]),
            obstacle=bool(d["obstacle"]),
            imu_ok=bool(d["imu_ok"]),
            line_active=bool(d["line_active"]),
            closed_loop=bool(d["closed_loop"]),
            failsafe=bool(d["failsafe"]),
            steer_ackermann=bool(d["steer_ackermann"]),
            mailbox_ovf=bool(d["mailbox_ovf"]),
            maneuver_state=int(d["maneuver_state"]),
            maneuver_state_name=str(d["maneuver_state_name"]),
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def _close_quiet(obj: Any) -> None:
    if obj is None:
        return
    try:
        obj.close()
    except Exception:
        pass


class CarSession:
    """统一上位机传输会话与状态存储（Serial / UDP Relay v2 / SimCar 三合一，单级事件驱动）。"""

    def __init__(self, *, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._t0 = clock()

        # 仅两把锁：_io_lock（传输 I/O 与连接生命周期）、_state_lock（状态/缓冲/脏位/观察者）
        self._io_lock = threading.RLock()
        self._state_lock = threading.RLock()

        # 传输层句柄（仅在 _io_lock 下变更）
        self._kind: str = ""
        self._port: str = ""
        self._baud: int = 115200
        self._connected: bool = False
        self._ser: Any = None
        self._sock: Optional[socket.socket] = None
        self._udp_addr: Optional[Tuple[str, int]] = None
        self._sim: Optional[SimCar] = None
        self._rx_stop = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._ka_thread: Optional[threading.Thread] = None
        self._seq: int = 0
        self._udp_fid: int = 0
        self._req_id_seq: int = 0

        # 状态存储（仅在 _state_lock 下读写）
        self._rx_seq: int = 0
        self._dirty_bits: int = DIRTY_ALL
        self._tx_count: int = 0
        self._rx_count: int = 0
        self._err_count: int = 0
        self._tel_rx_count: int = 0
        self._last_tel_mono: Optional[float] = None
        self._telemetry = TelemetrySnapshot()
        self._odom_total: int = 0
        self._fw_caps: Optional[int] = None

        # 驾驶与标定目标状态
        self._stop_gen: int = 0
        self._uart_drive: bool = False
        self._keepalive_suspended: bool = False
        self._drive_mode: str = "drive"  # "drive" | "wheel"
        self._cmd_throttle: int = 0
        self._cmd_turn: int = 0
        self._cmd_wheel_l: int = 0
        self._cmd_wheel_r: int = 0
        self._steer_pulse: int = 1550
        self._line_pid: Tuple[int, int, int] = (300, 0, 800)
        self._heading_pi: Tuple[int, int, int] = (85, 15, 150)
        self._speed_pid: Tuple[int, int, int] = (750, 200, 0)
        self._max_pulses: Tuple[int, int] = (422, 418)
        self._telemetry_enabled: bool = True

        # 滑块写入代际回显锁（control_key -> (write_gen, mono_ts)）
        self._ctrl_edit_gen: int = 0
        self._ctrl_echo_lock: Dict[str, Tuple[int, float]] = {}

        # 媒体帧与车端 Agent 状态
        self._agent_state: Optional[Dict[str, Any]] = None
        self._media_seq: int = 0
        self._media_meta: Optional[Dict[str, Any]] = None
        self._media_jpeg: bytes = b""

        # 命令应答追踪（cmd_seq -> (mono_ts, desc)）与同步等待者
        self._pending_cmds: Dict[int, Tuple[float, str]] = {}
        self._rsp_waiters: Dict[int, Tuple[threading.Event, List[Dict[str, Any]]]] = {}
        self._agent_waiters: Dict[int, Tuple[threading.Event, List[Dict[str, Any]]]] = {}
        self._last_cmd_reject: Optional[Dict[str, Any]] = None

        # 单套 600 点遥测历史与日志缓冲
        self._history: Deque[Dict[str, Any]] = collections.deque(maxlen=HISTORY_CAP)
        self._logs: Deque[Dict[str, Any]] = collections.deque(maxlen=LOG_CAP)
        self._log_seq: int = 0

        # Auto-Tune 状态与事件观察者
        self._autotune_running: bool = False
        self._autotune_status: str = "就绪"
        self._autotune_result: Optional[Dict[str, Any]] = None
        self._autotune_cancel = threading.Event()
        self._autotune_thread: Optional[threading.Thread] = None
        self._observers: List[Callable[[str, Any], None]] = []

    # ------------------------------------------------------------------ 公开只读属性与观察者
    @property
    def connected(self) -> bool:
        with self._state_lock:
            return self._connected

    @property
    def is_udp(self) -> bool:
        with self._state_lock:
            if not self._connected:
                return False
            if self._kind == "udp":
                return True
            return self._kind == "demo" and self._sim is not None and self._sim.with_vision

    @property
    def port(self) -> str:
        with self._state_lock:
            return self._port

    @property
    def sim_car(self) -> Optional[SimCar]:
        """当前处于 demo:// 仿真模式时返回底层 SimCar 实例（供测试故障注入）。"""
        return self._sim

    def list_ports(self) -> List[str]:
        return list_serial_ports()

    def add_observer(self, fn: Callable[[str, Any], None]) -> None:
        """注册事件观察者 fn(event_type, payload)，event_type ∈ {'telemetry', 'rsp', 'agent', 'media', 'error'}。"""
        with self._state_lock:
            if fn not in self._observers:
                self._observers.append(fn)

    def remove_observer(self, fn: Callable[[str, Any], None]) -> None:
        with self._state_lock:
            if fn in self._observers:
                self._observers.remove(fn)

    def _notify_observers(self, event_type: str, payload: Any) -> None:
        with self._state_lock:
            obs = list(self._observers)
        for fn in obs:
            try:
                fn(event_type, payload)
            except Exception:
                pass

    def mark_control_edit(self, key: str) -> int:
        """记录本地滑块/控件写入代际，抑制短时内旧遥测回显造成的滑块回弹。"""
        with self._state_lock:
            self._ctrl_edit_gen += 1
            self._ctrl_echo_lock[key] = (self._ctrl_edit_gen, self._clock())
            return self._ctrl_edit_gen

    def is_echo_locked(self, key: str, window_s: float = 0.6) -> bool:
        with self._state_lock:
            rec = self._ctrl_echo_lock.get(key)
            if rec is None:
                return False
            return (self._clock() - rec[1]) < window_s

    def set_keepalive_suspended(self, suspended: bool) -> None:
        """Auto-Tune 期间暂停普通摇杆 150ms 保活（不中断连接、不清空遥测）。"""
        with self._state_lock:
            self._keepalive_suspended = bool(suspended)

    def consume_dirty(self) -> Tuple[int, int]:
        """原子读取并清零脏位掩码，返回 (rx_seq, dirty_bits)。"""
        with self._state_lock:
            seq, bits = self._rx_seq, self._dirty_bits
            self._dirty_bits = 0
            return seq, bits

    def _touch_locked(self, bits: int) -> None:
        self._rx_seq += 1
        self._dirty_bits |= bits

    # ------------------------------------------------------------------ 日志
    def log(self, tag: str, msg: str) -> None:
        with self._state_lock:
            self._log_seq += 1
            self._logs.append(
                {
                    "seq": self._log_seq,
                    "ts": round(self._clock() - self._t0, 2),
                    "tag": str(tag).upper(),
                    "msg": str(msg),
                }
            )
            self._touch_locked(DIRTY_LOG)

    def clear_logs(self) -> None:
        with self._state_lock:
            self._logs.clear()
            self._log_seq += 1
            self._touch_locked(DIRTY_LOG)

    # ------------------------------------------------------------------ 连接生命周期
    def connect(self, endpoint: str, baud: int = 115200, *, sim_car: Optional[SimCar] = None) -> bool:
        """连接串口、UDP 中继或本地 SimCar（demo://akeman | demo://arcade）。"""
        self.disconnect()
        kind, target, udp_port = parse_endpoint(endpoint)
        with self._io_lock:
            self._rx_stop = threading.Event()
            stop_evt = self._rx_stop
            if kind == "demo":
                sim = sim_car if sim_car is not None else SimCar(car=target, with_vision=True)
                sim.set_callbacks(on_frame=self._on_rx_frame, on_agent=self._on_agent_rsp)
                sim.connect(f"demo://{sim.car}", baud)
                self._sim = sim
                self._kind = "demo"
                self._port = sim.port
                self._baud = baud
            elif kind == "udp":
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.settimeout(0.05)
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 << 20)
                except OSError:
                    pass
                sock.connect((target, udp_port))
                self._sock = sock
                self._udp_addr = (target, udp_port)
                self._kind = "udp"
                self._port = f"udp://{target}:{udp_port}"
                self._baud = baud
                th = threading.Thread(target=self._udp_reader_loop, args=(sock, stop_evt), daemon=True, name="session-udp-rx")
                th.start()
                self._rx_thread = th
            else:
                if not HAS_PYSERIAL:
                    raise RuntimeError("未安装 pyserial，请执行: pip install pyserial")
                ser = serial.Serial(target, int(baud), timeout=0.05)
                self._ser = ser
                self._kind = "serial"
                self._port = target
                self._baud = int(baud)
                th = threading.Thread(target=self._serial_reader_loop, args=(ser, stop_evt), daemon=True, name="session-ser-rx")
                th.start()
                self._rx_thread = th

            with self._state_lock:
                self._connected = True
                self._reset_session_state_locked()
                if self._sim is not None:
                    self._agent_state = self._sim.latest_agent_state()
                self._touch_locked(DIRTY_ALL)

            ka = threading.Thread(target=self._keepalive_loop, args=(stop_evt,), daemon=True, name="session-keepalive")
            ka.start()
            self._ka_thread = ka

        self.log("SYS", f"已连接 {self._port}" + (f" @ {baud}" if kind == "serial" else ""))
        if kind == "udp":
            self._send_udp_subscribe(want_video=True)
            self.send_agent_cmd({"op": relay.OP_GET_STATE})
        try:
            self.ping()
            self.request_status()
            self.set_telemetry(True)
        except Exception as exc:
            self.log("WARN", f"初始握手警告: {exc}")
        return True

    def disconnect(self) -> None:
        """断开当前连接并安全回收后台线程与在途等待者。"""
        self._autotune_cancel.set()
        with self._io_lock:
            was_udp = self._kind == "udp" and self._sock is not None
            if was_udp:
                try:
                    self._send_udp_json_locked(relay.RELAY_CHAN_AGENT_CMD, {"op": relay.OP_UNSUBSCRIBE})
                except Exception:
                    pass
            self._rx_stop.set()
            ser, self._ser = self._ser, None
            sock, self._sock = self._sock, None
            sim, self._sim = self._sim, None
            rx_th, self._rx_thread = self._rx_thread, None
            ka_th, self._ka_thread = self._ka_thread, None
            old_port = self._port
            self._kind = ""
            self._udp_addr = None

            if sim is not None:
                sim.disconnect()
            _close_quiet(ser)
            _close_quiet(sock)

        cur = threading.current_thread()
        for th in (rx_th, ka_th):
            if th is not None and th is not cur:
                th.join(timeout=0.5)

        with self._state_lock:
            was_conn = self._connected
            self._connected = False
            self._uart_drive = False
            self._keepalive_suspended = False
            self._cmd_throttle = self._cmd_turn = 0
            self._cmd_wheel_l = self._cmd_wheel_r = 0
            self._agent_state = None
            self._fw_caps = None
            self._media_meta = None
            self._media_jpeg = b""
            self._media_seq += 1
            for ev, _box in self._rsp_waiters.values():
                ev.set()
            self._rsp_waiters.clear()
            for ev, _box in self._agent_waiters.values():
                ev.set()
            self._agent_waiters.clear()
            self._touch_locked(DIRTY_ALL)

        if was_conn:
            self.log("SYS", f"已断开 {old_port}")

    def close(self) -> None:
        self.disconnect()
        th = self._autotune_thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=1.0)

    def _reset_session_state_locked(self) -> None:
        self._tx_count = self._rx_count = self._err_count = 0
        self._tel_rx_count = 0
        self._last_tel_mono = None
        self._telemetry = TelemetrySnapshot()
        self._odom_total = 0
        self._fw_caps = None
        self._uart_drive = False
        self._keepalive_suspended = False
        self._cmd_throttle = self._cmd_turn = 0
        self._cmd_wheel_l = self._cmd_wheel_r = 0
        self._pending_cmds.clear()
        self._last_cmd_reject = None
        self._history.clear()
        self._agent_state = None
        self._media_meta = None
        self._media_jpeg = b""
        self._media_seq += 1

    # ------------------------------------------------------------------ 底层收发与后台循环
    def _next_seq_locked(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        if self._seq == 0:
            self._seq = 1
        return self._seq

    def _send_udp_chunks_locked(self, channel: int, payload: bytes) -> None:
        if self._sock is None:
            raise RuntimeError("UDP 未连接")
        self._udp_fid = (self._udp_fid + 1) & 0xFFFFFFFF
        for chunk in relay.split_chunks(channel, self._udp_fid, payload):
            self._sock.send(chunk)

    def _send_udp_json_locked(self, channel: int, obj: Dict[str, Any]) -> None:
        raw = json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        self._send_udp_chunks_locked(channel, raw)

    def _send_udp_subscribe(self, *, want_video: bool = True) -> None:
        with self._io_lock:
            if self._kind == "udp" and self._sock is not None:
                try:
                    self._send_udp_json_locked(
                        relay.RELAY_CHAN_AGENT_CMD,
                        {"op": relay.OP_SUBSCRIBE, "want_video": bool(want_video)},
                    )
                except OSError:
                    pass

    def send_frame(self, dev: int, cmd: int, payload: bytes = b"", *, desc: str = "") -> int:
        """发送一条 Protocol v2 REQ 帧，记录 cmd_seq -> desc 供拒收告警追踪。"""
        with self._io_lock:
            if not self.connected:
                raise RuntimeError("尚未连接设备")
            seq = self._next_seq_locked()
            raw = proto.encode_request(dev, cmd, seq, payload)
            with self._state_lock:
                self._tx_count += 1
                if desc:
                    self._pending_cmds[seq] = (self._clock(), desc)
                    if len(self._pending_cmds) > 64:
                        cutoff = self._clock() - 5.0
                        self._pending_cmds = {k: v for k, v in self._pending_cmds.items() if v[0] >= cutoff}
            if self._kind == "demo" and self._sim is not None:
                self._sim.send(dev, cmd, payload, seq=seq)
            elif self._kind == "udp":
                self._send_udp_chunks_locked(relay.RELAY_CHAN_PROTO_TX, raw)
            elif self._kind == "serial" and self._ser is not None:
                self._ser.write(raw)
            else:
                raise RuntimeError("传输通道不可用")
        if desc and not desc.startswith("drive(") and not desc.startswith("wheel("):
            self.log("TX", f"#{seq} {desc}")
        return seq

    def request_frame(self, dev: int, cmd: int, payload: bytes = b"", *, desc: str = "", timeout_s: float = 1.5) -> Dict[str, Any]:
        """同步发送 Protocol v2 请求帧并等待匹配 seq 的 RSP 帧。"""
        evt = threading.Event()
        box: List[Dict[str, Any]] = []
        with self._io_lock:
            if not self.connected:
                raise RuntimeError("尚未连接设备")
            seq = self._next_seq_locked()
            raw = proto.encode_request(dev, cmd, seq, payload)
            with self._state_lock:
                self._tx_count += 1
                self._rsp_waiters[seq] = (evt, box)
                if desc:
                    self._pending_cmds[seq] = (self._clock(), desc)
            try:
                if self._kind == "demo" and self._sim is not None:
                    self._sim.send(dev, cmd, payload, seq=seq)
                elif self._kind == "udp":
                    self._send_udp_chunks_locked(relay.RELAY_CHAN_PROTO_TX, raw)
                elif self._kind == "serial" and self._ser is not None:
                    self._ser.write(raw)
                else:
                    raise RuntimeError("传输通道不可用")
            except Exception:
                with self._state_lock:
                    self._rsp_waiters.pop(seq, None)
                raise

        try:
            if not evt.wait(timeout_s) or not box:
                raise TimeoutError(f"等待固件应答超时 dev={dev} cmd={cmd} seq={seq}")
            return box[0]
        finally:
            with self._state_lock:
                self._rsp_waiters.pop(seq, None)

    def send_agent_cmd(self, cmd: Dict[str, Any]) -> int:
        """向树莓派 car-agent（或仿真视觉插件）发送带 req_id 的控制信令。"""
        with self._io_lock:
            if not self.is_udp:
                raise RuntimeError("当前连接不支持树莓派 Agent 控制信令（需 udp:// 或 demo）")
            self._req_id_seq = (self._req_id_seq + 1) & 0xFFFFFFFF
            if self._req_id_seq == 0:
                self._req_id_seq = 1
            req_id = self._req_id_seq
            payload = dict(cmd)
            payload["req_id"] = req_id
            if self._kind == "demo" and self._sim is not None:
                self._sim.send_agent_cmd(payload)
            else:
                self._send_udp_json_locked(relay.RELAY_CHAN_AGENT_CMD, payload)
        return req_id

    def request_agent_cmd(self, cmd: Dict[str, Any], *, timeout_s: float = 1.0) -> Dict[str, Any]:
        """发送带 req_id 的 AgentCmd 并等待精确匹配的 AgentRsp。"""
        evt = threading.Event()
        box: List[Dict[str, Any]] = []
        with self._io_lock:
            if not self.is_udp:
                raise RuntimeError("当前连接不支持树莓派 Agent 控制信令")
            self._req_id_seq = (self._req_id_seq + 1) & 0xFFFFFFFF
            if self._req_id_seq == 0:
                self._req_id_seq = 1
            req_id = self._req_id_seq
            payload = dict(cmd)
            payload["req_id"] = req_id
            with self._state_lock:
                self._agent_waiters[req_id] = (evt, box)
            try:
                if self._kind == "demo" and self._sim is not None:
                    self._sim.send_agent_cmd(payload)
                else:
                    self._send_udp_json_locked(relay.RELAY_CHAN_AGENT_CMD, payload)
            except Exception:
                with self._state_lock:
                    self._agent_waiters.pop(req_id, None)
                raise
        try:
            if not evt.wait(timeout_s) or not box:
                raise TimeoutError(f"等待 Agent 应答超时 op={cmd.get('op')} req_id={req_id}")
            return box[0]
        finally:
            with self._state_lock:
                self._agent_waiters.pop(req_id, None)

    def _serial_reader_loop(self, ser: Any, stop_evt: threading.Event) -> None:
        parser = proto.Parser()
        raw_buf = bytearray()
        while not stop_evt.is_set():
            try:
                data = ser.read(256)
            except Exception as exc:
                if not stop_evt.is_set():
                    with self._state_lock:
                        self._err_count += 1
                    self.log("ERR", f"串口读取异常: {exc}")
                    self._notify_observers("error", str(exc))
                return
            if not data:
                continue
            pkts, noise = parser.feed_ex(data)
            if noise:
                raw_buf.extend(noise)
                while b"\n" in raw_buf:
                    idx = raw_buf.index(b"\n")
                    line = bytes(raw_buf[:idx]).decode("utf-8", errors="replace").strip()
                    del raw_buf[: idx + 1]
                    if line:
                        self.log("RAW", line)
            for pkt in pkts:
                self._on_rx_frame(pkt)

    def _udp_reader_loop(self, sock: socket.socket, stop_evt: threading.Event) -> None:
        parser = proto.Parser()
        reasm = relay.Reassembler(max_slots=4, timeout_s=0.25)
        last_sub = self._clock()
        while not stop_evt.is_set():
            now = self._clock()
            if now - last_sub >= 1.0:
                self._send_udp_subscribe(want_video=True)
                last_sub = now
            try:
                raw = sock.recv(relay.MAX_PACKET_BYTES)
            except socket.timeout:
                continue
            except OSError as exc:
                if not stop_evt.is_set():
                    with self._state_lock:
                        self._err_count += 1
                    self.log("ERR", f"UDP 接收异常: {exc}")
                    self._notify_observers("error", str(exc))
                return
            chunk = relay.decode_chunk(raw)
            if chunk is None:
                continue
            payload = reasm.feed(chunk, now)
            if payload is None:
                continue
            if chunk.channel == relay.RELAY_CHAN_PROTO_RX:
                for pkt in parser.feed(payload):
                    self._on_rx_frame(pkt)
            elif chunk.channel == relay.RELAY_CHAN_AGENT_RSP:
                try:
                    rsp = json.loads(payload.decode("utf-8"))
                except Exception:
                    continue
                if isinstance(rsp, dict):
                    self._on_agent_rsp(rsp)
            elif chunk.channel == relay.RELAY_CHAN_MEDIA_FRAME:
                mf = relay.decode_media_frame(payload)
                if mf is not None:
                    self._on_media_frame(mf)

    def _keepalive_loop(self, stop_evt: threading.Event) -> None:
        while not stop_evt.wait(KEEPALIVE_PERIOD_S):
            with self._state_lock:
                if not self._connected or not self._uart_drive or self._keepalive_suspended:
                    continue
                if self._agent_state and self._agent_state.get("owner") == relay.OWNER_VISION:
                    self._uart_drive = False
                    self._cmd_throttle = self._cmd_turn = 0
                    self._cmd_wheel_l = self._cmd_wheel_r = 0
                    continue
                if self._telemetry.maneuver_state == proto.MANEUVER_RUNNING:
                    # 对齐 firmware/comm/system.go：机动期间发 PING 维持 500ms Offboard 心跳而不抢占机动
                    gen = self._stop_gen
                    is_maneuver = True
                else:
                    gen = self._stop_gen
                    is_maneuver = False
                dmode = self._drive_mode
                thr, trn = self._cmd_throttle, self._cmd_turn
                wl, wr = self._cmd_wheel_l, self._cmd_wheel_r
            try:
                if gen != self._stop_gen:
                    continue
                if is_maneuver:
                    self.send_frame(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING)
                elif dmode == "wheel":
                    self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, proto.pack_wheel(wl, wr))
                else:
                    self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_DRIVE, proto.pack_drive(thr, trn))
            except Exception:
                pass

    # ------------------------------------------------------------------ 事件处理（rx_frame / agent / media）
    def _ingest_telemetry_dict(self, dec: Dict[str, Any]) -> TelemetrySnapshot:
        now = self._clock()
        with self._state_lock:
            self._tel_rx_count += 1
            self._last_tel_mono = now
            self._odom_total += int(dec.get("odom_delta", 0))
            snap = TelemetrySnapshot.from_decoded(dec, odom_total=self._odom_total)
            self._telemetry = snap
            if snap.failsafe or snap.mode != proto.MODE_OFFBOARD or not snap.armed:
                if self._uart_drive:
                    self._uart_drive = False
                    self._cmd_throttle = self._cmd_turn = 0
                    self._cmd_wheel_l = self._cmd_wheel_r = 0
            self._history.append(
                {
                    "t_s": round(now - self._t0, 3),
                    "uptime_ms16": snap.uptime_ms16,
                    "mode": snap.mode_name,
                    "armed": int(snap.armed),
                    "failsafe": int(snap.failsafe),
                    "throttle": snap.throttle,
                    "turn": snap.turn,
                    "speed_l": snap.speed_l,
                    "speed_r": snap.speed_r,
                    "distance_mm": snap.distance_mm,
                    "yaw_deg": snap.yaw_deg,
                    "steer_deg": snap.steer_deg,
                    "sonar_deg": snap.sonar_deg,
                    "gimbal_yaw_deg": snap.gimbal_yaw_deg,
                    "gimbal_pitch_deg": snap.gimbal_pitch_deg,
                    "odom_delta": snap.odom_delta,
                    "odom_total": snap.odom_total,
                    "maneuver_state": snap.maneuver_state_name,
                }
            )
            self._touch_locked(DIRTY_TEL)
        self._notify_observers("telemetry", snap)
        return snap

    def _on_rx_frame(self, pkt: Dict[str, Any]) -> None:
        with self._state_lock:
            self._rx_count += 1
        ftype = pkt["type"]
        dev = pkt["dev"]
        cmd = pkt["cmd"]
        seq = pkt["seq"]
        payload = pkt["payload"]

        if ftype == proto.TYPE_EVT and dev == proto.DEV_SYSTEM and cmd == proto.CMD_EVT_TELEMETRY:
            dec = proto.decode_telemetry(payload)
            if dec is not None:
                self._ingest_telemetry_dict(dec)
            return

        if ftype == proto.TYPE_RSP:
            if dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_STATUS:
                st = proto.decode_status(payload)
                if st is not None:
                    with self._state_lock:
                        self._fw_caps = int(st["caps"])
                        self._touch_locked(DIRTY_TEL | DIRTY_CTRL)
            res = payload[0] if payload else None
            with self._state_lock:
                rec = self._pending_cmds.pop(seq, None)
                waiter = self._rsp_waiters.get(seq)
                if res is not None and res != proto.RESULT_OK:
                    desc = rec[1] if rec else f"dev=0x{dev:02X} cmd=0x{cmd:02X}"
                    rname = proto.RESULT_NAMES.get(res, str(res))
                    self._last_cmd_reject = {
                        "seq": seq,
                        "desc": desc,
                        "result": res,
                        "result_name": rname,
                        "ts": self._clock(),
                    }
                    self._touch_locked(DIRTY_CTRL)
                else:
                    desc = rec[1] if rec else ""
                    rname = "OK"
            if res is not None and res != proto.RESULT_OK:
                self.log("WARN", f"命令被固件拒绝 #{seq} {desc}: {rname}")
            if waiter is not None:
                evt, box = waiter
                box.append(pkt)
                evt.set()
            self._notify_observers("rsp", pkt)

    def _on_agent_rsp(self, rsp: Dict[str, Any]) -> None:
        req_id = int(rsp.get("req_id", 0) or 0)
        with self._state_lock:
            self._agent_state = dict(rsp)
            if rsp.get("owner") == relay.OWNER_VISION:
                self._uart_drive = False
                self._cmd_throttle = self._cmd_turn = 0
                self._cmd_wheel_l = self._cmd_wheel_r = 0
            waiter = self._agent_waiters.get(req_id) if req_id != 0 else None
            self._touch_locked(DIRTY_AGENT | DIRTY_CTRL)
        if waiter is not None:
            evt, box = waiter
            box.append(rsp)
            evt.set()
        self._notify_observers("agent", rsp)

    def _on_media_frame(self, mf: relay.MediaFrame) -> None:
        if mf.telemetry is not None:
            self._ingest_telemetry_dict(mf.telemetry)
        with self._state_lock:
            self._media_seq += 1
            self._media_meta = mf.meta
            self._media_jpeg = mf.jpeg
            self._touch_locked(DIRTY_MEDIA)
        self._notify_observers("media", mf)

    # ------------------------------------------------------------------ 控制指令封装
    def ping(self) -> int:
        return self.send_frame(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, desc="System.Ping")

    def request_status(self) -> int:
        return self.send_frame(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS, desc="System.Status")

    def set_telemetry(self, enabled: bool) -> int:
        with self._state_lock:
            self._telemetry_enabled = bool(enabled)
        return self.send_frame(
            proto.DEV_SYSTEM,
            proto.CMD_SYSTEM_SET_TELEMETRY,
            bytes([1 if enabled else 0]),
            desc=f"SetTelemetry({int(bool(enabled))})",
        )

    def set_mode(self, mode: int) -> int:
        with self._state_lock:
            self._uart_drive = False
            self._cmd_throttle = self._cmd_turn = 0
            self._cmd_wheel_l = self._cmd_wheel_r = 0
            self._touch_locked(DIRTY_CTRL)
        return self.send_frame(
            proto.DEV_SYSTEM,
            proto.CMD_SYSTEM_SET_MODE,
            bytes([int(mode) & 0xFF]),
            desc=f"SetMode({proto.MODE_NAMES.get(mode, mode)})",
        )

    def set_ready(self, armed: bool) -> int:
        if not armed:
            with self._state_lock:
                self._uart_drive = False
                self._cmd_throttle = self._cmd_turn = 0
                self._cmd_wheel_l = self._cmd_wheel_r = 0
                self._touch_locked(DIRTY_CTRL)
        return self.send_frame(
            proto.DEV_SYSTEM,
            proto.CMD_SYSTEM_SET_READY,
            bytes([1 if armed else 0]),
            desc=f"SetReady({int(bool(armed))})",
        )

    def enter_link_and_arm(self) -> bool:
        """进入 Offboard 并武装：SetMode(OFFBOARD) -> SetReady(1) -> Drive(0,0) 并开启 150ms 保活。"""
        if not self.connected:
            return False
        with self._state_lock:
            gen = self._stop_gen
        try:
            r1 = self.request_frame(
                proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, bytes([proto.MODE_OFFBOARD]), desc="SetMode(OFFBOARD)"
            )
            if not r1["payload"] or r1["payload"][0] != proto.RESULT_OK:
                return False
            r2 = self.request_frame(
                proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, bytes([1]), desc="SetReady(1)"
            )
            if not r2["payload"] or r2["payload"][0] != proto.RESULT_OK:
                return False
            if gen != self._stop_gen:
                return False
            self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_DRIVE, proto.pack_drive(0, 0), desc="drive(0,0)")
            with self._state_lock:
                if gen != self._stop_gen:
                    return False
                self._uart_drive = True
                self._drive_mode = "drive"
                self._cmd_throttle = self._cmd_turn = 0
                self._cmd_wheel_l = self._cmd_wheel_r = 0
                self._touch_locked(DIRTY_CTRL)
            return True
        except Exception as exc:
            self.log("ERR", f"Offboard+Arm 失败: {exc}")
            return False

    def emergency_stop(self) -> None:
        """最高优先级急停：递增 _stop_gen、中止 Auto-Tune、清零目标并直发 System.Stop。"""
        self._autotune_cancel.set()
        with self._state_lock:
            self._stop_gen += 1
            self._uart_drive = False
            self._cmd_throttle = self._cmd_turn = 0
            self._cmd_wheel_l = self._cmd_wheel_r = 0
            self._touch_locked(DIRTY_CTRL)
        if self.connected:
            try:
                self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_DRIVE, proto.pack_drive(0, 0))
            except Exception:
                pass
            try:
                self.send_frame(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP, desc="EMERGENCY_STOP")
            except Exception as exc:
                self.log("ERR", f"急停发送失败: {exc}")

    def set_drive_target(self, throttle: int, turn: int, *, stop_gen: Optional[int] = None) -> None:
        """更新并立即下发底盘 (throttle, turn)；若 stop_gen 过期则拒绝复活驱动。"""
        thr = max(-100, min(100, int(throttle)))
        trn = max(-100, min(100, int(turn)))
        with self._state_lock:
            if stop_gen is not None and stop_gen != self._stop_gen:
                return
            self._drive_mode = "drive"
            self._cmd_throttle = thr
            self._cmd_turn = trn
            self._touch_locked(DIRTY_CTRL)
        if self.connected:
            self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_DRIVE, proto.pack_drive(thr, trn), desc=f"drive({thr},{trn})")

    def set_wheel_target(self, left: int, right: int, *, stop_gen: Optional[int] = None) -> None:
        wl = max(-100, min(100, int(left)))
        wr = max(-100, min(100, int(right)))
        with self._state_lock:
            if stop_gen is not None and stop_gen != self._stop_gen:
                return
            self._drive_mode = "wheel"
            self._cmd_wheel_l = wl
            self._cmd_wheel_r = wr
            self._touch_locked(DIRTY_CTRL)
        if self.connected:
            self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_WHEEL, proto.pack_wheel(wl, wr), desc=f"wheel({wl},{wr})")

    def turn_angle(self, delta_cdeg: int, max_speed_pct: int = 45, timeout_ms: int = 6000) -> Dict[str, Any]:
        """下发 STM32 100Hz 闭环定角原地旋转（CCW 左转为正，CW 右转为负，单位 0.01°）。"""
        payload = proto.pack_turn_angle(delta_cdeg, max_speed_pct, timeout_ms)
        return self.request_frame(
            proto.DEV_CHASSIS,
            proto.CMD_CHASSIS_TURN_ANGLE,
            payload,
            desc=f"TurnAngle({delta_cdeg/100.0:+.1f}°, spd={max_speed_pct}%, to={timeout_ms}ms)",
        )

    def drive_distance(
        self, dist_pulses: int, max_speed_pct: int = 40, *, hold_heading: bool = True, timeout_ms: int = 8000
    ) -> Dict[str, Any]:
        """下发 STM32 100Hz 闭环定距直行。"""
        payload = proto.pack_drive_dist(dist_pulses, max_speed_pct, hold_heading=hold_heading, timeout_ms=timeout_ms)
        return self.request_frame(
            proto.DEV_CHASSIS,
            proto.CMD_CHASSIS_DRIVE_DIST,
            payload,
            desc=f"DriveDist({dist_pulses}p, spd={max_speed_pct}%, hold={int(hold_heading)})",
        )

    def set_level(self, level: int) -> int:
        lv = max(0, min(90, int(level)))
        self.mark_control_edit("level")
        return self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_LEVEL, bytes([lv]), desc=f"SetLevel({lv})")

    def set_closed_loop(self, enabled: bool) -> int:
        self.mark_control_edit("closed_loop")
        return self.send_frame(
            proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP, bytes([1 if enabled else 0]), desc=f"SetClosedLoop({int(bool(enabled))})"
        )

    def set_steer_strategy(self, ackermann: bool) -> int:
        self.mark_control_edit("steer_strategy")
        return self.send_frame(
            proto.DEV_CHASSIS,
            proto.CMD_CHASSIS_SET_STEER_STRATEGY,
            bytes([1 if ackermann else 0]),
            desc=f"SetSteerStrategy({'AK' if ackermann else 'AR'})",
        )

    def set_line_pid(self, kp: int, ki: int, kd: int) -> int:
        with self._state_lock:
            self._line_pid = (int(kp), int(ki), int(kd))
        return self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_LINE_PID, proto.pack_pid3(kp, ki, kd), desc=f"SetLinePID({kp},{ki},{kd})")

    def set_heading_pi(self, kp: int, ki: int, deadband: int) -> int:
        with self._state_lock:
            self._heading_pi = (int(kp), int(ki), int(deadband))
        return self.send_frame(
            proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_HEADING_PID, proto.pack_pid3(kp, ki, deadband), desc=f"SetHeadingPID({kp},{ki},{deadband})"
        )

    def set_speed_pid(self, kp: int, ki: int, kd: int) -> int:
        with self._state_lock:
            self._speed_pid = (int(kp), int(ki), int(kd))
        return self.send_frame(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_SPEED_PID, proto.pack_pid3(kp, ki, kd), desc=f"SetSpeedPID({kp},{ki},{kd})")

    def set_max_pulses(self, left: int, right: int) -> int:
        with self._state_lock:
            self._max_pulses = (max(1, int(left)), max(1, int(right)))
        return self.send_frame(
            proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES, proto.pack_max_pulses(left, right), desc=f"SetMaxPulses({left},{right})"
        )

    def set_steering_angle(self, angle: int) -> int:
        ang = max(0, min(180, int(angle)))
        self.mark_control_edit("steer")
        return self.send_frame(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, bytes([ang]), desc=f"SteerAngle({ang}°)")

    def set_steering_pulse(self, pulse_us: int) -> int:
        us = max(500, min(2500, int(pulse_us)))
        self.mark_control_edit("steer_pulse")
        with self._state_lock:
            self._steer_pulse = us
        return self.send_frame(proto.DEV_STEERING, proto.CMD_STEERING_SET_PULSE, struct.pack(">H", us), desc=f"SteerPulse({us}µs)")

    def center_steering(self) -> int:
        self.mark_control_edit("steer")
        self.mark_control_edit("gimbal")
        return self.send_frame(proto.DEV_STEERING, proto.CMD_STEERING_CENTER, desc="Steering.Center")

    def set_gimbal_angle(self, pitch: int, yaw: int) -> int:
        p = max(0, min(180, int(pitch)))
        y = max(0, min(180, int(yaw)))
        self.mark_control_edit("gimbal")
        return self.send_frame(proto.DEV_STEERING, proto.CMD_STEERING_SET_GIMBAL, proto.pack_gimbal(p, y), desc=f"Gimbal(P={p}°,Y={y}°)")

    def default_gimbal_center(self) -> Tuple[int, int]:
        """根据 fw_caps 返回 (pitch, yaw) 默认前视水平中位：AkeMan=75° / Arcade=80°。"""
        with self._state_lock:
            caps = self._fw_caps
        has_steer = True if caps is None else bool(caps & proto.CAP_STEER_SERVO)
        return (GIMBAL_PITCH_CENTER_AKEMAN if has_steer else GIMBAL_PITCH_CENTER_ARCADE), GIMBAL_YAW_CENTER

    def set_sonar_angle(self, angle: int) -> int:
        ang = max(0, min(180, int(angle)))
        self.mark_control_edit("sonar")
        return self.send_frame(proto.DEV_SONAR, proto.CMD_SONAR_SET_SERVO, bytes([ang]), desc=f"SonarServo({ang}°)")

    def reset_yaw(self) -> int:
        return self.send_frame(proto.DEV_IMU, proto.CMD_IMU_RESET_YAW, desc="IMU.ResetYaw")

    def set_agent_owner(self, owner: str) -> int:
        return self.send_agent_cmd({"op": relay.OP_SET_OWNER, "owner": str(owner)})

    def set_agent_vision(
        self,
        *,
        vision_mode: Optional[str] = None,
        track_mode: Optional[str] = None,
        yaw_kp: Optional[float] = None,
        yaw_kd: Optional[float] = None,
        pitch_kp: Optional[float] = None,
        pitch_kd: Optional[float] = None,
    ) -> int:
        cmd: Dict[str, Any] = {"op": relay.OP_SET_VISION}
        if vision_mode:
            cmd["vision_mode"] = str(vision_mode)
        if track_mode:
            cmd["track_mode"] = str(track_mode)
        for k, v in (("yaw_kp", yaw_kp), ("yaw_kd", yaw_kd), ("pitch_kp", pitch_kp), ("pitch_kd", pitch_kd)):
            if v is not None:
                cmd[k] = float(v)
        return self.send_agent_cmd(cmd)

    def reset_agent_tracker(self) -> int:
        return self.send_agent_cmd({"op": relay.OP_RESET_TRACKER})

    # ------------------------------------------------------------------ Auto-Tune（共享活跃连接，不断连不黑屏）
    def start_autotune(self, *, duration_s: float = 2.0) -> bool:
        """异步启动速度环 Auto-Tune：已连接时直接复用本 CarSession（兼容 Serial/BT/UDP/Demo），未连接时使用离线仿真。"""
        import autotune

        with self._state_lock:
            if self._autotune_running:
                return False
            self._autotune_running = True
            self._autotune_status = "正在运行速度环 Auto-Tune…"
            self._autotune_cancel.clear()
            is_conn = self._connected
            self._touch_locked(DIRTY_TUNE | DIRTY_CTRL)

        def _worker() -> None:
            try:
                if is_conn:
                    target: autotune.TuneTarget = autotune.SessionTarget(self, cancel_event=self._autotune_cancel)
                else:
                    target = autotune.SimulatedPlant()
                res = autotune.run_autotune(target, duration_s=duration_s)
                best = res["best"]
                ml, mr = res["model_left"], res["model_right"]
                summary = (
                    f"完成：MaxPulses=({ml['max_pulses_50ms']}, {mr['max_pulses_50ms']}) "
                    f"Kp={best['kp']} Ki={best['ki']} Kd={best['kd']} "
                    f"Mp={best['overshoot_pct']:.1f}% ess={best['steady_err_pct']:.1f}%"
                )
                with self._state_lock:
                    self._autotune_result = res
                    self._autotune_status = summary
                    self._touch_locked(DIRTY_TUNE | DIRTY_CTRL)
                self.log("TUNE", summary)
            except Exception as exc:
                with self._state_lock:
                    self._autotune_status = f"Auto-Tune 中止: {exc}"
                    self._touch_locked(DIRTY_TUNE | DIRTY_CTRL)
                self.log("WARN", f"Auto-Tune 中止: {exc}")
            finally:
                with self._state_lock:
                    self._autotune_running = False
                    self._touch_locked(DIRTY_TUNE | DIRTY_CTRL)

        th = threading.Thread(target=_worker, daemon=True, name="session-autotune")
        self._autotune_thread = th
        th.start()
        return True

    def apply_autotune_to_firmware(self) -> bool:
        with self._state_lock:
            res = self._autotune_result
        if not res or not self.connected:
            return False
        ml = int(res["model_left"]["max_pulses_50ms"])
        mr = int(res["model_right"]["max_pulses_50ms"])
        best = res["best"]
        self.set_max_pulses(ml, mr)
        self.set_speed_pid(int(best["kp"]), int(best["ki"]), int(best["kd"]))
        self.set_closed_loop(True)
        return True

    # ------------------------------------------------------------------ 导出与快照
    def build_go_config_snippet(self) -> str:
        with self._state_lock:
            caps = self._fw_caps
            car = "akeman" if (caps is None or (caps & proto.CAP_STEER_SERVO)) else "arcade"
            return exporter.build_go_config_snippet(
                car_name=car,
                steer_pulse=self._steer_pulse,
                line_pid=self._line_pid,
                heading_pi=self._heading_pi,
                speed_pid=self._speed_pid,
                max_pulses=self._max_pulses,
                closed_loop=self._telemetry.closed_loop,
            )

    def export_csv(self, path: str) -> int:
        with self._state_lock:
            rows = list(self._history)
        return exporter.export_telemetry_csv(path, rows)

    def latest_media(self) -> Tuple[int, Optional[Dict[str, Any]], bytes]:
        with self._state_lock:
            return self._media_seq, self._media_meta, self._media_jpeg

    def telemetry_snapshot(self) -> TelemetrySnapshot:
        with self._state_lock:
            return self._telemetry

    def snapshot(self) -> Dict[str, Any]:
        """返回供 UI / Voice / CLI 消费的线程安全只读快照字典。"""
        now = self._clock()
        with self._state_lock:
            age = (now - self._last_tel_mono) if self._last_tel_mono is not None else None
            tel_dict = self._telemetry.to_dict()
            return {
                "rx_seq": self._rx_seq,
                "connected": self._connected,
                "is_udp": self.is_udp,
                "port": self._port,
                "baud": self._baud,
                "fw_caps": self._fw_caps,
                "stop_gen": self._stop_gen,
                "uart_drive": self._uart_drive,
                "telemetry_enabled": self._telemetry_enabled,
                "telemetry_rx_count": self._tel_rx_count,
                "telemetry_age_s": age,
                "tx_count": self._tx_count,
                "rx_count": self._rx_count,
                "err_count": self._err_count,
                "cmd_throttle": self._cmd_throttle,
                "cmd_turn": self._cmd_turn,
                "cmd_wheel_l": self._cmd_wheel_l,
                "cmd_wheel_r": self._cmd_wheel_r,
                "level": self._telemetry.level,
                "closed_loop": self._telemetry.closed_loop,
                "steer_pulse": self._steer_pulse,
                "line_pid": self._line_pid,
                "heading_pi": self._heading_pi,
                "speed_pid": self._speed_pid,
                "max_pulses": self._max_pulses,
                "telemetry": tel_dict,
                "agent": dict(self._agent_state) if self._agent_state is not None else None,
                "last_cmd_reject": dict(self._last_cmd_reject) if self._last_cmd_reject else None,
                "autotune": {
                    "running": self._autotune_running,
                    "status": self._autotune_status,
                    "result": self._autotune_result,
                },
                "history": list(self._history),
                "logs": list(self._logs),
                "log_seq": self._log_seq,
            }
