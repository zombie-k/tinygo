"""
host/desktop/ground_station.py — STM32 智能小车上位机核心引擎（纯 Python，无 GUI 依赖）

复用既有已验证模块：
  - protocol.py : v1 串口帧编解码、CRC-8、16B 遥测解析
  - client.py   : SerialClient 串口读线程与事件队列
  - autotune.py : FOPDT 辨识 + IMC + 闭环坐标下降自动 PID 整定

本模块服务于：
  - Python Qt 原生可视化上位机（host/desktop/dashboard_qt.py），支持直连串口（serial://）与树莓派中继（udp://）
"""

from __future__ import annotations

import csv
import math
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, fields
from typing import Deque, Dict, List, Optional, Tuple

import autotune
import protocol as proto
from client import SerialClient

MODE_NAMES = proto.MODE_NAMES
RESULT_NAMES = proto.RESULT_NAMES

_CMD_NAMES: Dict[Tuple[int, int], str] = {
    (proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING): "System.Ping",
    (proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS): "System.GetStatus",
    (proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP): "System.Stop",
    (proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE): "System.SetMode",
    (proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY): "System.SetReady",
    (proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_TELEMETRY): "System.SetTelemetry",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_DRIVE): "Chassis.SetDrive",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL): "Chassis.SetWheel",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP): "Chassis.Stop",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_PID): "Chassis.SetLinePID",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_LEVEL): "Chassis.SetLevel",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_SPEED_PID): "Chassis.SetSpeedPID",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP): "Chassis.SetClosedLoop",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES): "Chassis.SetMaxPulses",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_HEADING_PI): "Chassis.SetHeadingPI",
    (proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_STEER): "Chassis.SetSteer",
    (proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE): "Steering.SetAngle",
    (proto.DEV_STEERING, proto.CMD_STEERING_SET_PULSE): "Steering.SetPulse",
    (proto.DEV_STEERING, proto.CMD_STEERING_CENTER): "Steering.Center",
    (proto.DEV_STEERING, proto.CMD_STEERING_SET_GIMBAL): "Steering.SetGimbal",
    (proto.DEV_SONAR, proto.CMD_SONAR_SET_SERVO_ANGLE): "Sonar.SetAngle",
    (proto.DEV_IMU, proto.CMD_IMU_RESET_YAW): "IMU.ResetYaw",
}
_CMD_REJECT_TTL_S = 6.0

_FLAG_BITS = (
    ("armed", "flags", 0x01),
    ("ps2_ok", "flags", 0x02),
    ("avoiding", "flags", 0x04),
    ("obstacle", "flags", 0x08),
    ("imu_ok", "flags", 0x10),
    ("line_active", "flags", 0x20),
    ("link_ok", "flags", 0x40),
    ("failsafe", "flags", 0x80),
    ("closed_loop_active", "flags2", proto.FLAG2_CLOSED_LOOP),
    ("stalled", "flags2", proto.FLAG2_STALL),
    ("has_gimbal_yaw", "flags2", proto.FLAG2_HAS_GIMBAL_YAW),
    ("steer_ackermann", "flags2", proto.FLAG2_STEER_ACKERMANN),
)
_FLAG_MAP = {name: (attr, mask) for name, attr, mask in _FLAG_BITS}
_PROTO_SAME_KEYS = (
    "mode", "flags", "throttle", "turn", "distance_mm", "speed_l", "speed_r",
    "has_ext", "failsafe_reason", "level", "flags2",
    "pwm_l", "pwm_r", "pitch_deg", "gimbal_yaw_deg", "sonar_deg",
)


def _clamp(val: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(val)))


@dataclass
class TelemetrySnapshot:
    """单帧 16B/24B STM32 遥测解码快照（与 pkg/protocol.Telemetry 逐字段对应）。"""

    ts: float = 0.0                          # 地面站接收该遥测的相对时间戳（秒）
    mode: int = 0                            # 当前运行模式（0=RC, 1=AutoLine, 2=AutoAvoid, 3=Offboard）
    flags: int = 0                           # 基础状态位掩码（bit0..7: Armed/PS2/Avoiding/Obstacle/IMU/Line/Link/Failsafe）
    throttle: int = 0                        # 当前油门意图 [-100,100]
    turn: int = 0                            # 当前转向意图 [-100,100]（右为正）
    distance_mm: int = 0xFFFF                # 超声波测距（mm）；0xFFFF 表示无回波或超有效窗口
    ir_mask: int = 0                         # 左右前向红外障碍位掩码（bit0=左前，bit1=右前）
    line_mask: int = 0                       # 5 路循迹传感器位掩码（bit0..4，1=压线）
    yaw_deg: float = 0.0                     # IMU 偏航角（度，源自线上 0.01° 定点值）
    speed_l: int = 0                         # 左轮编码器转速（counts/s，前进为正）
    speed_r: int = 0                         # 右轮编码器转速（counts/s，前进为正）
    has_ext: bool = False                    # 是否包含 24B 扩展载荷（旧 16B 固件为 False）
    failsafe_reason: int = 0                 # 故障锁存原因码（0=无，1..6 见 proto.FAILSAFE_REASON_NAMES）
    level: int = 0                           # 当前速度档位 [0, MaxLevel]
    flags2: int = 0                          # 扩展状态位掩码（bit0=速度闭环，bit1=堵转，bit2=带水平云台，bit3=阿克曼转向）
    pwm_l: int = 0                           # 速度环输出给左轮的实际 PWM 占空比 [-100,100]
    pwm_r: int = 0                           # 速度环输出给右轮的实际 PWM 占空比 [-100,100]
    pitch_deg: int = proto.ANGLE_INVALID     # 云台俯仰角或转向等效角（0..180°，0xFF=无效）
    gimbal_yaw_deg: int = proto.ANGLE_INVALID  # 二维云台水平角（0..180°，0xFF=无水平云台）
    sonar_deg: int = proto.ANGLE_INVALID     # 超声扫描舵机当前角（0..180°，0xFF=无扫描舵机）

    def __getattr__(self, name: str):
        spec = _FLAG_MAP.get(name)
        if spec is not None:
            return bool(getattr(self, spec[0]) & spec[1])
        raise AttributeError(name)

    @property
    def failsafe_reason_name(self) -> str:
        return proto.FAILSAFE_REASON_NAMES.get(self.failsafe_reason, f"R{self.failsafe_reason}")

    @classmethod
    def from_proto(cls, tel: Dict, ts: float) -> "TelemetrySnapshot":
        return cls(
            ts=ts,
            ir_mask=tel["ir"],
            line_mask=tel["line"],
            yaw_deg=tel["yaw_cdeg"] / 100.0,
            **{k: tel[k] for k in _PROTO_SAME_KEYS},
        )

    def to_dict(self) -> Dict:
        d = {f.name: getattr(self, f.name) for f in fields(self)}
        d["ts"] = round(self.ts, 3)
        d["yaw_deg"] = round(self.yaw_deg, 2)
        d["mode_name"] = MODE_NAMES.get(self.mode, f"M{self.mode}")
        d["failsafe_reason_name"] = self.failsafe_reason_name
        for name, attr, mask in _FLAG_BITS:
            d[name] = bool(getattr(self, attr) & mask)
        return d


class GroundStation:
    """线程安全的上位机核心控制器：管理串口/UDP 连接、150ms Offboard 续期、遥测缓存与自动 PID 整定。"""

    def __init__(self, *, poll_interval_s: float = 0.03) -> None:
        self._lock = threading.Lock()
        self._tx_lock = threading.Lock()  # 串行化驾驶帧与保活帧写出，杜绝旧高油门覆盖松手零值（TOCTOU）
        self._poll_interval_s = max(0.001, float(poll_interval_s))
        self.client = SerialClient()
        self.port: str = ""
        self.baud: int = 115200

        # 控制状态
        self.uart_drive: bool = False
        self._drive_enabled_at: float = 0.0
        self._drive_gen: int = 0  # 驾驶保活代次：区分当前与上一轮驾驶会话的在途 RSP，避免旧 BUSY 误杀新会话
        self._stop_gen: int = 0  # 急停/退权代数令牌：防止在途 enter_link_and_arm 在急停或切入视觉后复活 uart_drive
        self.wheel_mode: bool = False
        self.cmd_throttle: int = 0
        self.cmd_turn: int = 0
        self.cmd_wheel_l: int = 0
        self.cmd_wheel_r: int = 0
        self.steer_angle: int = 90
        self.steer_pulse: int = 1500
        self.sonar_angle: int = 90
        self.level: int = 40
        self.closed_loop: bool = True
        self.telemetry_enabled: bool = True
        self.line_pid: List[int] = [300, 0, 800]
        self.speed_pid: List[int] = [180, 50, 0]
        self.max_pulses: List[int] = [370, 370]
        self.heading_pi: List[int] = [85, 15, 150]  # [Kp, Ki, DeadbandCentiDeg] 与 TT 优化默认值对齐
        self.fw_caps: Optional[int] = None          # 7B GetStatus 上报的编译期固件能力位掩码；None 表示未知/老固件
        self._status_rsp_received: bool = False
        self._status_probe_attempts: int = 0
        self._last_status_probe_mono: float = 0.0

        # 遥测与历史曲线（60s @ 10Hz = 600 点；同步维护 180 点视图避免 snapshot 重复切片与舍入）
        self.t0: float = time.monotonic()
        self.telemetry = TelemetrySnapshot()
        self._telemetry_dict: Dict = self.telemetry.to_dict()
        self.telemetry_rx_count: int = 0
        self.last_telemetry_mono: float = 0.0
        self.hist_t: Deque[float] = deque(maxlen=600)
        self.hist_sl: Deque[int] = deque(maxlen=600)
        self.hist_sr: Deque[int] = deque(maxlen=600)
        self.hist_dist: Deque[float] = deque(maxlen=600)
        self.hist_yaw: Deque[float] = deque(maxlen=600)
        self._h180_t: Deque[float] = deque(maxlen=180)
        self._h180_sl: Deque[int] = deque(maxlen=180)
        self._h180_sr: Deque[int] = deque(maxlen=180)
        self._h180_dist: Deque[Optional[float]] = deque(maxlen=180)
        self._h180_yaw: Deque[float] = deque(maxlen=180)
        self.logs: Deque[Dict] = deque(maxlen=200)
        self._logs_cache: Optional[List[Dict]] = None
        self._log_seq: int = 0
        self._seq_desc: Dict[int, Tuple[str, int]] = {}
        self._last_cmd_reject: Optional[Dict] = None

        # 自动 PID 调参状态
        self.autotune_running: bool = False
        self.autotune_status: str = "Ready"
        self.autotune_result: Optional[Dict] = None
        self.autotune_curve_t: List[float] = []
        self.autotune_curve_y: List[float] = []
        self.autotune_curve_sp: float = 0.0
        self._autotune_cancel = threading.Event()
        self._autotune_target = None
        self._autotune_thread: Optional[threading.Thread] = None

        # 后台调度线程（30ms 事件处理 + 150ms Offboard 心跳）
        self._stop = threading.Event()
        self._bg_thread = threading.Thread(target=self._bg_loop, daemon=True, name="gs-loop")
        self._bg_thread.start()

    # ------------------------------------------------------------------ 生命周期
    def close(self) -> None:
        self._stop.set()
        self._autotune_cancel.set()
        with self._lock:
            need_stop = self.uart_drive or self.autotune_running
            at_thread = self._autotune_thread
        if need_stop:
            try:
                self.emergency_stop()
            except Exception:
                pass
        if at_thread is not None and at_thread.is_alive() and threading.current_thread() is not at_thread:
            at_thread.join(timeout=1.5)
        self.disconnect()
        if self._bg_thread.is_alive() and threading.current_thread() is not self._bg_thread:
            self._bg_thread.join(timeout=0.5)

    @staticmethod
    def list_ports() -> List[str]:
        return SerialClient.list_ports()

    @property
    def connected(self) -> bool:
        return self.client.connected

    @property
    def is_udp(self) -> bool:
        return self.client.is_udp

    def latest_media(self) -> Tuple[int, Optional[Dict], bytes]:
        return self.client.latest_media()

    def _is_vision_owned(self) -> bool:
        """读取最新 UDP car-agent 状态，判断当前是否处于 OwnerVision / TRACK 视觉接管态。

        调用方不得在持有 self._lock 时调用本方法（遵循无 _lock 读 client 快照的锁序约定）。
        """
        if not self.client.is_udp:
            return False
        ag = self.client.latest_agent_state()
        if not ag:
            return False
        owner = str(ag.get("owner") or "").strip().lower()
        vmode = str(ag.get("vision_mode") or "").strip().lower()
        return owner == "vision" or vmode == "track"

    def _clear_drive_state_locked(self, *, bump_stop_gen: bool = False) -> bool:
        """在持有 self._lock 下关闭 UART 驾驶保活并清零所有速度目标，返回原先是否处于保活态。"""
        was_active = self.uart_drive
        if bump_stop_gen:
            self._stop_gen += 1
        self.uart_drive = False
        self.wheel_mode = False
        self.cmd_throttle = 0
        self.cmd_turn = 0
        self.cmd_wheel_l = 0
        self.cmd_wheel_r = 0
        return was_active

    def _sync_vision_owner_guard(self, reason: str = "Agent switched to OwnerVision/TRACK -> UART drive OFF") -> bool:
        """若当前处于 OwnerVision/TRACK，则立即关闭 UART 驾驶保活并清零残留速度目标；返回是否处于视觉接管态。"""
        if not self._is_vision_owned():
            return False
        with self._lock:
            was_active = self._clear_drive_state_locked(bump_stop_gen=self.uart_drive)
            if was_active:
                self._append_log("SYS", reason)
        return True

    def _send_agent(
        self, payload: Dict, log_msg: str, *, clear_drive: bool = False, clear_log: str = ""
    ) -> None:
        if clear_drive:
            with self._tx_lock:
                self.client.send_agent_cmd(payload)
                with self._lock:
                    if self._clear_drive_state_locked(bump_stop_gen=True) and clear_log:
                        self._append_log("SYS", clear_log)
        else:
            self.client.send_agent_cmd(payload)
        self.log("SYS", log_msg)

    def set_agent_owner(self, owner: str) -> None:
        is_vis = str(owner or "").strip().lower() == "vision"
        self._send_agent(
            {"op": "set_owner", "owner": owner},
            f"请求切换树莓派控制权 -> {owner}",
            clear_drive=is_vis,
            clear_log="请求切入 OwnerVision -> UART drive OFF",
        )

    def set_agent_vision(
        self,
        track_mode: str = "",
        yaw_kp: Optional[float] = None,
        yaw_kd: Optional[float] = None,
        pitch_kp: Optional[float] = None,
        pitch_kd: Optional[float] = None,
        vision_mode: str = "",
    ) -> None:
        payload: Dict = {"op": "set_vision"}
        for k, v in (("vision_mode", vision_mode), ("track_mode", track_mode)):
            if v:
                payload[k] = v
        for k, v in (("yaw_kp", yaw_kp), ("yaw_kd", yaw_kd), ("pitch_kp", pitch_kp), ("pitch_kd", pitch_kd)):
            if v is not None:
                payload[k] = float(v)
        self._send_agent(
            payload,
            f"下发树莓派视觉参数: {payload}",
            clear_drive=(str(vision_mode or "").strip().lower() == "track"),
            clear_log="请求切入 TRACK (OwnerVision) -> UART drive OFF",
        )

    def reset_agent_tracker(self) -> None:
        self._send_agent({"op": "reset_tracker"}, "请求复位树莓派视觉跟踪器（云台回 90°）")

    def set_gimbal_angle(self, pitch: int, yaw: int) -> None:
        p, y = _clamp(pitch, 0, 180), _clamp(yaw, 0, 180)
        self._send_cmd(
            proto.DEV_STEERING,
            proto.CMD_STEERING_SET_GIMBAL,
            struct.pack(">BB", p, y),
            f"Gimbal(P={p}°,Y={y}°)",
        )

    def set_steer_strategy(self, ackermann: bool) -> None:
        val = 1 if ackermann else 0
        self._send_cmd(
            proto.DEV_CHASSIS,
            proto.CMD_CHASSIS_SET_STEER,
            struct.pack(">B", val),
            f"SetSteer({'AK' if ackermann else 'AR'})",
        )

    def _reset_session_telemetry_locked(self) -> None:
        """清空上一会话的遥测快照、历史曲线与计数，防止断连/切车后残留污染 UI。"""
        self.telemetry = TelemetrySnapshot()
        self._telemetry_dict = self.telemetry.to_dict()
        self.telemetry_rx_count = 0
        self.last_telemetry_mono = 0.0
        for dq in (
            self.hist_t, self.hist_sl, self.hist_sr, self.hist_dist, self.hist_yaw,
            self._h180_t, self._h180_sl, self._h180_sr, self._h180_dist, self._h180_yaw,
        ):
            dq.clear()
        self._seq_desc.clear()
        self._last_cmd_reject = None

    def _reset_status_probe_locked(self, *, clear_caps: bool = False) -> None:
        if clear_caps:
            self.fw_caps = None
        self._status_rsp_received = False
        self._status_probe_attempts = 0
        self._last_status_probe_mono = 0.0

    def connect_serial(self, port: str, baud: int = 115200) -> None:
        self.disconnect()
        if self.client.connect(port, baud) is False:
            return
        with self._lock:
            self.port = port
            self.baud = baud
            self._reset_session_telemetry_locked()
            self._reset_status_probe_locked(clear_caps=True)
            self._append_log("SYS", f"Connected {port} @ {baud}")
        # 不在打开串口第 0ms 立刻写帧（/dev/rfcomm0 刚建链即写会报错）；首帧遥测到达后再自动查 1 次 GetStatus。

    def disconnect(self) -> None:
        with self._tx_lock:
            with self._lock:
                self._clear_drive_state_locked(bump_stop_gen=True)
                self._reset_status_probe_locked(clear_caps=True)
                self._reset_session_telemetry_locked()
            self.client.disconnect()

    def _append_log(self, tag: str, msg: str) -> None:
        self._log_seq += 1
        self.logs.append({"seq": self._log_seq, "ts": round(time.monotonic() - self.t0, 2), "tag": tag, "msg": msg})
        self._logs_cache = None

    def _record_cmd_reject_locked(
        self, cmd_label: str, result: str, *, seq: Optional[int] = None, detail: str = ""
    ) -> None:
        self._last_cmd_reject = {
            "mono": time.monotonic(),
            "seq": seq,
            "cmd": cmd_label,
            "result": result,
            "msg": detail or f"{cmd_label} -> {result}",
        }

    def clear_logs(self) -> None:
        with self._lock:
            self.logs.clear()
            self._logs_cache = None
            self._log_seq += 1

    def log(self, tag: str, msg: str) -> None:
        """线程安全地追加一条日志（供 GUI 层报告本地错误/提示）。"""
        with self._lock:
            self._append_log(tag, msg)

    # ------------------------------------------------------------------ 指令下发
    def _send_cmd(self, dev: int, cmd: int, payload: bytes = b"", desc: str = "") -> None:
        if not self.connected:
            raise RuntimeError("尚未连接端点（请先连接串口或 udp://）")
        seq = self.client.send(dev, cmd, payload)
        label = desc or _CMD_NAMES.get((dev, cmd), f"dev={dev} cmd={cmd}")
        with self._lock:
            self._seq_desc[seq] = (label, self._drive_gen)
            while len(self._seq_desc) > 64:
                self._seq_desc.pop(next(iter(self._seq_desc)))
            if desc:
                self._append_log("TX", f"#{seq} {desc}")

    refresh_ports = list_ports

    def ping(self) -> None:
        self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, b"", "System.Ping")

    def request_status(self) -> None:
        self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS, b"", "System.GetStatus")

    def _set_scalar(
        self, dev: int, cmd: int, fmt: str, val: int, lo: int, hi: int, desc: str, attr: Optional[str] = None,
        *, store_bool: bool = False,
    ) -> None:
        v = _clamp(val, lo, hi)
        self._send_cmd(dev, cmd, struct.pack(fmt, v), desc.format(v))
        if attr:
            with self._lock:
                setattr(self, attr, bool(v) if store_bool else v)

    def set_telemetry(self, enabled: bool) -> None:
        self._set_scalar(
            proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_TELEMETRY, ">B",
            1 if enabled else 0, 0, 1, "SetTelemetry({})", "telemetry_enabled", store_bool=True,
        )

    def set_mode(self, mode: int) -> None:
        mode = _clamp(mode, 0, 3)
        with self._tx_lock:
            if mode != 3:
                with self._lock:
                    self._clear_drive_state_locked(bump_stop_gen=True)
            self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, struct.pack(">B", mode), f"SetMode({MODE_NAMES.get(mode, mode)})")

    def set_ready(self, armed: bool) -> None:
        val = 1 if armed else 0
        with self._tx_lock:
            if not armed:
                with self._lock:
                    self._clear_drive_state_locked(bump_stop_gen=True)
            self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, struct.pack(">B", val), f"SetReady({val})")

    def enter_link_and_arm(self) -> bool:
        """一键安全进入 Offboard 并武装，同时开启 150ms 驾驶保活续期。"""
        if not self.connected:
            with self._lock:
                self._append_log("WARN", "Offboard+Arm 被拦：尚未连接端点")
                self._record_cmd_reject_locked("Offboard+Arm", "NOT_CONNECTED", detail="Offboard+Arm 失败：尚未连接端点")
            return False
        if self._is_vision_owned():
            with self._lock:
                self._append_log("WARN", "Offboard+Arm 被拦：视觉追踪接管中 (OwnerVision)，请先切回 PC 或 DISARM")
                self._record_cmd_reject_locked("Offboard+Arm", "BUSY", detail="视觉追踪接管中，请先切回 PC 或 DISARM")
            return False
        with self._lock:
            if self.fw_caps is not None and not (int(self.fw_caps) & proto.CAP_OFFBOARD):
                self._append_log("WARN", "Offboard+Arm 被拦：固件未启用 Offboard (CAP_OFFBOARD=0)")
                self._record_cmd_reject_locked("Offboard+Arm", "UNSUPPORTED", detail="固件未启用 Offboard (CAP_OFFBOARD=0)")
                return False
            gen = self._stop_gen
        self.set_mode(3)
        if not self.client.connected or self._is_vision_owned():
            return False
        with self._lock:
            if self._stop_gen != gen:
                return False
        self.set_ready(True)
        aborted = (not self.client.connected) or self._is_vision_owned()
        with self._lock:
            if aborted or self._stop_gen != gen:
                aborted = True
            else:
                self._drive_gen += 1
                self.uart_drive = True
                self.wheel_mode = False
                self._drive_enabled_at = time.monotonic()
                self.cmd_throttle = 0
                self.cmd_turn = 0
                self.cmd_wheel_l = 0
                self.cmd_wheel_r = 0
        if aborted:
            if self.client.connected:
                try:
                    self.set_ready(False)
                except Exception:
                    pass
            return False
        with self._tx_lock:
            self._flush_drive_locked()
        with self._lock:
            return self.uart_drive

    def emergency_stop(self) -> None:
        """最高优先级急停：清零目标、中止正在运行的实机 Auto-Tune、退出 UART 驾驶并下发 Chassis.Stop。"""
        with self._lock:
            self._clear_drive_state_locked(bump_stop_gen=True)
            self._autotune_cancel.set()
            active_target = self._autotune_target
        if active_target is not None:
            try:
                if hasattr(active_target, "stop_async"):
                    active_target.stop_async()
                else:
                    active_target.stop()
            except Exception as exc:
                with self._lock:
                    self._append_log("ERR", f"Auto-Tune 急停发送失败: {exc}")
        # 与驾驶/保活写出共持 _tx_lock，确保 STOP 严格排在任何在途保活帧之后，绝不出现 STOP 后残留非零驱动帧。
        with self._tx_lock:
            if self.connected:
                try:
                    self._send_cmd(proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP, b"", "EMERGENCY STOP")
                except Exception as exc:
                    with self._lock:
                        self._append_log("ERR", f"急停发送失败: {exc}")

    def _flush_drive_locked(self) -> None:
        """在持有 _tx_lock 的前提下重读最新驾驶目标并写出，彻底杜绝保活旧快照覆盖松手 0,0 的竞态。"""
        if self._sync_vision_owner_guard():
            return
        with self._lock:
            active = self.uart_drive
            wm = self.wheel_mode
            thr, trn = self.cmd_throttle, self.cmd_turn
            wl, wr = self.cmd_wheel_l, self.cmd_wheel_r
        if not active or not self.client.connected:
            return
        if wm:
            self.send_wheel(wl, wr)
        else:
            self.send_drive(thr, trn)

    def _set_motion_target(self, wheel_mode: bool, a: int, b: int) -> None:
        if self._sync_vision_owner_guard():
            return
        va, vb = _clamp(a, -100, 100), _clamp(b, -100, 100)
        with self._lock:
            self.wheel_mode = wheel_mode
            if wheel_mode:
                self.cmd_wheel_l, self.cmd_wheel_r = va, vb
            else:
                self.cmd_throttle, self.cmd_turn = va, vb
        with self._tx_lock:
            self._flush_drive_locked()

    def _send_chassis_pair(self, cmd: int, a: int, b: int) -> None:
        self._send_cmd(proto.DEV_CHASSIS, cmd, struct.pack(">bb", _clamp(a, -100, 100), _clamp(b, -100, 100)), "")

    def set_drive_target(self, throttle: int, turn: int) -> None:
        self._set_motion_target(False, throttle, turn)

    def send_drive(self, throttle: int, turn: int) -> None:
        self._send_chassis_pair(proto.CMD_CHASSIS_SET_DRIVE, throttle, turn)

    def send_wheel(self, left: int, right: int) -> None:
        """纯发送轮速帧（供保活线程调用，不覆写 wheel_mode 避免与 Drive 切换竞态）。"""
        self._send_chassis_pair(proto.CMD_CHASSIS_SET_WHEEL, left, right)

    def set_wheel_target(self, left: int, right: int) -> None:
        self._set_motion_target(True, left, right)

    def set_level(self, level: int) -> None:
        self._set_scalar(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_LEVEL, ">B", level, 0, 90, "SetLevel({})", "level")

    def _set_pid3(
        self, cmd: int, attr: str, vals: Tuple[int, int, int], limits: Tuple[int, int, int], desc: str
    ) -> None:
        clamped = [_clamp(v, 0, hi) for v, hi in zip(vals, limits)]
        self._send_cmd(proto.DEV_CHASSIS, cmd, struct.pack(">hhh", *clamped), desc.format(*clamped))
        with self._lock:
            setattr(self, attr, clamped)

    def set_line_pid(self, kp: int, ki: int, kd: int) -> None:
        self._set_pid3(proto.CMD_CHASSIS_SET_PID, "line_pid", (kp, ki, kd), (10000, 10000, 10000), "LinePID({},{},{})")

    def set_heading_pi(self, kp: int, ki: int, deadband_cdeg: int = 100) -> None:
        self._set_pid3(
            proto.CMD_CHASSIS_SET_HEADING_PI, "heading_pi", (kp, ki, deadband_cdeg),
            (5000, 5000, 2000), "HeadingPI(Kp={},Ki={},DB={})",
        )

    def set_speed_pid(self, kp: int, ki: int, kd: int) -> None:
        self._set_pid3(proto.CMD_CHASSIS_SET_SPEED_PID, "speed_pid", (kp, ki, kd), (10000, 10000, 10000), "SpeedPID({},{},{})")

    def set_closed_loop(self, enabled: bool) -> None:
        self._set_scalar(
            proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP, ">B",
            1 if enabled else 0, 0, 1, "ClosedLoop({})", "closed_loop", store_bool=True,
        )

    def set_max_pulses(self, left: int, right: int) -> None:
        l, r = _clamp(left, 1, 65535), _clamp(right, 1, 65535)
        self._send_cmd(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES, struct.pack(">HH", l, r), f"MaxPulses({l},{r})")
        with self._lock:
            self.max_pulses = [l, r]

    def set_steering_angle(self, angle: int) -> None:
        self._set_scalar(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, ">B", angle, 0, 180, "SteerAngle({})", "steer_angle")

    def set_steering_pulse(self, us: int) -> None:
        self._set_scalar(proto.DEV_STEERING, proto.CMD_STEERING_SET_PULSE, ">H", us, 500, 2500, "SteerPulse({}us)", "steer_pulse")

    def center_steering(self) -> None:
        self._send_cmd(proto.DEV_STEERING, proto.CMD_STEERING_CENTER, b"", "SteerCenter(90)")
        with self._lock:
            self.steer_angle = 90
            self.steer_pulse = 1500

    def set_sonar_angle(self, angle: int) -> None:
        self._set_scalar(proto.DEV_SONAR, proto.CMD_SONAR_SET_SERVO_ANGLE, ">B", angle, 0, 180, "SonarAngle({})", "sonar_angle")

    def reset_yaw(self) -> None:
        self._send_cmd(proto.DEV_IMU, proto.CMD_IMU_RESET_YAW, b"", "IMU.ResetYaw")

    # ------------------------------------------------------------------ 自动 PID 整定
    def start_autotune(self, simulate: Optional[bool] = None) -> bool:
        """在后台线程启动 FOPDT + IMC + 坐标下降自动速度环整定。"""
        cli_connected = self.client.connected
        with self._lock:
            if self.autotune_running:
                return False
            use_sim = (not cli_connected) if simulate is None else simulate
            port, baud = self.port, self.baud
            self.autotune_running = True
            self._autotune_cancel.clear()  # 在开线程前持锁清零，杜绝启动瞬间按 Space 急停被 _worker 抹除
            self.autotune_status = "Running FOPDT + IMC Auto-Tune..."
            self._append_log("TUNE", f"启动自动速度环整定 ({'仿真电机模型' if use_sim else f'实机 {port}'})")

        def _worker() -> None:
            reopen_serial = False
            try:
                if self._autotune_cancel.is_set():
                    raise InterruptedError("Auto-Tune 已由操作员急停取消")
                if not use_sim and self.client.connected:
                    # 临时释放串口给 HardwareTarget 独占，结束后自动重连
                    with self._lock:
                        self._clear_drive_state_locked()
                    self.client.disconnect()
                    reopen_serial = True
                    time.sleep(0.15)
                if self._autotune_cancel.is_set():
                    raise InterruptedError("Auto-Tune 已由操作员急停取消")
                target = (
                    autotune.SimulatedPlant()
                    if use_sim
                    else autotune.HardwareTarget(port, baud, cancel_event=self._autotune_cancel)
                )
                with self._lock:
                    self._autotune_target = target
                res = autotune.run_autotune(target)
                best = res["best"]
                curve = res.get("best_curve") or {"t": [], "y": [], "sp": 0.0}

                with self._lock:
                    self.autotune_result = res
                    self.autotune_curve_t = list(curve["t"])
                    self.autotune_curve_y = list(curve["y"])
                    self.autotune_curve_sp = float(curve["sp"])
                    self.autotune_status = (
                        f"OK: Kp={best['kp']} Ki={best['ki']} Kd={best['kd']} "
                        f"(Mp={best['overshoot_pct']:.1f}%, ts={best['settling_time_s']:.2f}s)"
                    )
                    self._append_log("TUNE", self.autotune_status)
            except Exception as exc:
                with self._lock:
                    self.autotune_status = f"ERR: {exc}"
                    self._append_log("ERR", self.autotune_status)
            finally:
                with self._lock:
                    self._autotune_target = None
                if reopen_serial and not self._stop.is_set() and not self.client.connected:
                    try:
                        self.client.connect(port, baud)
                        with self._lock:
                            self._reset_status_probe_locked()
                    except Exception as exc:
                        with self._lock:
                            self.autotune_status = f"{self.autotune_status} (串口重连失败: {exc})"
                            self._append_log("ERR", f"Auto-Tune 结束后串口重连失败: {exc}")
                with self._lock:
                    self.autotune_running = False
                    if self._autotune_thread is threading.current_thread():
                        self._autotune_thread = None

        t = threading.Thread(target=_worker, daemon=True, name="gs-autotune")
        with self._lock:
            self._autotune_thread = t
        t.start()
        return True

    def apply_autotune_to_firmware(self) -> bool:
        with self._lock:
            res = self.autotune_result
        if not res:
            return False
        best = res["best"]
        ml, mr = res["model_left"], res["model_right"]
        self.set_max_pulses(ml["max_pulses_50ms"], mr["max_pulses_50ms"])
        self.set_speed_pid(best["kp"], best["ki"], best["kd"])
        self.set_closed_loop(True)
        return True

    def _export_cold_fields(self) -> Tuple[int, int]:
        """按 fw_caps 选择导出用的车型冷字段：(HeadingHoldMaxTurn, SlewLimit)。

        含 CAP_STEER_SERVO 视为 akeman（25/25）；否则视为 arcade（15/30）。
        fw_caps 未知时按全外设兼容，走 akeman 默认。
        """
        caps = self.fw_caps
        steer = True if caps is None else bool(int(caps) & proto.CAP_STEER_SERVO)
        if steer:
            return 25, 25
        return 15, 30

    def build_go_config_snippet(self) -> str:
        with self._lock:
            hkp, hki, hdb = self.heading_pi
            lkp, lki, lkd = self.line_pid
            kp, ki, kd = self.speed_pid
            ml, mr = self.max_pulses
            cl_enabled = self.closed_loop
            at_res = self.autotune_result
            max_turn, slew = self._export_cold_fields()
        header = (
            "Heading: control.HeadingHoldConfig{\n"
            f"\tKp:               {hkp},\n"
            f"\tKi:               {hki},\n"
            f"\tDeadbandCentiDeg: {hdb},\n"
            f"\tMaxTurn:          {max_turn},\n"
            "},\n\n"
            "Line: control.LineConfig{\n"
            f"\tKp: {lkp},\n"
            f"\tKi: {lki},\n"
            f"\tKd: {lkd},\n"
            "},\n\n"
        )
        if at_res and isinstance(at_res.get("best"), dict) and isinstance(at_res.get("model_left"), dict):
            best = at_res["best"]
            speed = autotune.format_speed_config(
                at_res["model_left"]["max_pulses_50ms"],
                at_res["model_right"]["max_pulses_50ms"],
                best["kp"], best["ki"], best["kd"],
                enabled=True, slew_limit=slew,
            )
        else:
            speed = autotune.format_speed_config(ml, mr, kp, ki, kd, enabled=cl_enabled, slew_limit=slew)
        return header + speed

    def export_csv(self, out_path: str) -> int:
        with self._lock:
            rows = list(zip(self.hist_t, self.hist_sl, self.hist_sr, self.hist_dist, self.hist_yaw))
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "speed_l_cps", "speed_r_cps", "distance_mm", "yaw_deg"])
            for r in rows:
                w.writerow([round(r[0], 3), r[1], r[2], round(r[3], 1), round(r[4], 2)])
        return len(rows)

    # ------------------------------------------------------------------ 后台循环
    def _record_telemetry(self, snap: TelemetrySnapshot) -> None:
        self.telemetry = snap
        self._telemetry_dict = snap.to_dict()
        self.telemetry_rx_count += 1
        self.last_telemetry_mono = time.monotonic()
        self.hist_t.append(snap.ts)
        self.hist_sl.append(snap.speed_l)
        self.hist_sr.append(snap.speed_r)
        is_inv_dist = snap.distance_mm == 0xFFFF
        dist_f = float("nan") if is_inv_dist else float(snap.distance_mm)
        self.hist_dist.append(dist_f)
        self.hist_yaw.append(snap.yaw_deg)
        self._h180_t.append(round(snap.ts, 2))
        self._h180_sl.append(snap.speed_l)
        self._h180_sr.append(snap.speed_r)
        self._h180_dist.append(None if is_inv_dist else round(dist_f, 1))
        self._h180_yaw.append(round(snap.yaw_deg, 2))

    def _drain_serial(self) -> None:
        self._sync_vision_owner_guard()
        cli_is_udp = self.client.is_udp
        for ev in self.client.drain():
            if ev.direction == "err":
                err_msg = str(ev.packet.get("error", "serial error"))
                with self._lock:
                    self._append_log("ERR", err_msg)
                    if ev.packet.get("agent_rsp"):
                        self._record_cmd_reject_locked("Agent", "ERROR", detail=err_msg)
                    else:
                        self._clear_drive_state_locked()
                continue
            if ev.direction == "raw":
                with self._lock:
                    self._append_log("RAW", str(ev.packet.get("text", "")))
                continue
            if ev.direction == "rx":
                pkt = ev.packet
                if (
                    pkt.get("type") == proto.TYPE_EVT
                    and pkt.get("dev") == proto.DEV_SYSTEM
                    and pkt.get("cmd") == proto.EVT_TELEMETRY
                ):
                    tel = proto.decode_telemetry(pkt["payload"])
                    if not tel:
                        continue
                    snap = TelemetrySnapshot.from_proto(tel, time.monotonic() - self.t0)
                    now_m = time.monotonic()
                    need_status_probe = False
                    cli_conn = self.client.connected
                    with self._lock:
                        if tel["has_ext"]:
                            self.level = tel["level"]
                            self.closed_loop = bool(tel["flags2"] & proto.FLAG2_CLOSED_LOOP)
                            # 仅无水平云台时 pitch_deg 才代表 ch0 转向角，避免云台俯仰角污染转向滑条与画布前轮角
                            if not (tel["flags2"] & proto.FLAG2_HAS_GIMBAL_YAW) and tel["pitch_deg"] <= 180:
                                self.steer_angle = tel["pitch_deg"]
                            if tel["sonar_deg"] <= 180:
                                self.sonar_angle = tel["sonar_deg"]
                        self._record_telemetry(snap)
                        # 首帧遥测到达后自动查 1 次 GetStatus（超时最多补发 1 次，收到 5B/7B 响应即停止）
                        if (
                            cli_conn
                            and not self._status_rsp_received
                            and self._status_probe_attempts < 2
                            and (self._status_probe_attempts == 0 or (now_m - self._last_status_probe_mono) >= 2.0)
                        ):
                            self._status_probe_attempts += 1
                            self._last_status_probe_mono = now_m
                            need_status_probe = True
                        # 给 Offboard+Arm 切换留 1.0s 宽限期，防止切换前已在途的旧遥测帧立刻误关 uart_drive
                        if (
                            self.uart_drive
                            and (now_m - self._drive_enabled_at > 1.0)
                            and (snap.mode != 3 or not snap.armed or snap.failsafe)
                        ):
                            self._clear_drive_state_locked()
                            self._append_log("WARN", "Telemetry left Offboard/Armed -> UART drive OFF")
                    if need_status_probe:
                        try:
                            self.request_status()
                        except Exception as exc:
                            with self._lock:
                                self._append_log("ERR", f"自动查询固件状态失败: {exc}")
                elif pkt.get("type") == proto.TYPE_RSP:
                    seq = pkt.get("seq")
                    dev = pkt.get("dev")
                    cmd = pkt.get("cmd")
                    payload = pkt.get("payload") or b""
                    res_code = payload[0] if payload else 0
                    rname = RESULT_NAMES.get(res_code, f"R{res_code}")
                    with self._lock:
                        seq_meta = self._seq_desc.pop(seq, None)
                        if seq_meta is not None:
                            cmd_label, sent_drive_gen = seq_meta
                        else:
                            cmd_label = _CMD_NAMES.get((dev, cmd), f"dev={dev} cmd={cmd}")
                            sent_drive_gen = None
                        if res_code != proto.RESULT_OK:
                            self._append_log("WARN", f"#{seq} {cmd_label} -> {rname}")
                            self._record_cmd_reject_locked(cmd_label, rname, seq=seq)
                        else:
                            self._append_log("RX", f"#{seq} {cmd_label} -> {rname}")
                        # 解析 System.GetStatus 响应: [result, mode, armed, level, flags(, caps_hi, caps_lo)]
                        if (
                            res_code == proto.RESULT_OK
                            and dev == proto.DEV_SYSTEM
                            and cmd == proto.CMD_SYSTEM_STATUS
                            and len(payload) >= 5
                        ):
                            mode, armed, level, flags = payload[1], payload[2], payload[3], payload[4]
                            self._status_rsp_received = True
                            self.level = level
                            self.telemetry.mode = mode
                            # 仅保留遥测实时位 bit3 (obstacle，Status 固定 0)；bit4 与遥测同为实时 IMUOK
                            keep_bits = self.telemetry.flags & (1 << 3)
                            status_bits = flags & ~((1 << 0) | (1 << 3))
                            self.telemetry.flags = keep_bits | status_bits | (0x01 if armed else 0)
                            if len(payload) >= 7:
                                self.fw_caps = (payload[5] << 8) | payload[6]
                            self._telemetry_dict = self.telemetry.to_dict()
                        is_drive_cmd = dev == proto.DEV_CHASSIS and cmd in (
                            proto.CMD_CHASSIS_SET_DRIVE,
                            proto.CMD_CHASSIS_SET_WHEEL,
                        )
                        if res_code == proto.RESULT_NOT_ARMED:
                            self._clear_drive_state_locked()
                        elif (
                            cli_is_udp
                            and is_drive_cmd
                            and res_code == proto.RESULT_BUSY
                            and self.uart_drive
                            and (sent_drive_gen is None or sent_drive_gen == self._drive_gen)
                        ):
                            # 固件 SetDrive/SetWheel 绝不返回 BUSY，仅 edge/agent 在 OwnerVision 仲裁时回 BUSY；
                            # 仅针对当前驾驶代次的 UDP 驱动帧兜底停保活，避免普通拒收或旧会话在途帧误停。
                            self._clear_drive_state_locked(bump_stop_gen=True)
                            self._append_log("WARN", f"{cmd_label} -> BUSY (OwnerVision 仲裁) -> UART drive OFF")

    def _bg_loop(self) -> None:
        last_keepalive = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            if self.client.connected:
                try:
                    self._drain_serial()
                except Exception as exc:
                    with self._lock:
                        self._append_log("ERR", f"遥测解析异常: {exc}")

            # UART Offboard 驾驶 150ms 保活续期：全程在 _tx_lock 内重读最新目标写出，彻底杜绝 TOCTOU 蹿车竞态。
            if now - last_keepalive >= 0.15:
                last_keepalive = now
                with self._lock:
                    should_try = self.uart_drive
                if should_try:
                    try:
                        with self._tx_lock:
                            self._flush_drive_locked()
                    except Exception:
                        with self._lock:
                            self._clear_drive_state_locked()
            self._stop.wait(self._poll_interval_s)

    # ------------------------------------------------------------------ 状态快照（供 Python/Qt UI 与语音执行器）
    def telemetry_snapshot(self) -> Dict:
        """零历史/零日志拷贝的轻量控制态快照（供语音闭环等待等高频轮询使用）。"""
        cli_connected = self.client.connected
        cli_is_udp = self.client.is_udp
        cli_agent = self.client.latest_agent_state()
        now_m = time.monotonic()
        with self._lock:
            return {
                "connected": cli_connected,
                "is_udp": cli_is_udp,
                "agent": cli_agent,
                "fw_caps": self.fw_caps,
                "telemetry_rx_count": self.telemetry_rx_count,
                "telemetry_age_s": round(now_m - self.last_telemetry_mono, 2) if self.last_telemetry_mono > 0 else None,
                "uart_drive": self.uart_drive,
                "cmd_throttle": self.cmd_throttle,
                "cmd_turn": self.cmd_turn,
                "cmd_wheel_l": self.cmd_wheel_l,
                "cmd_wheel_r": self.cmd_wheel_r,
                "sonar_angle": self.sonar_angle,
                "level": self.level,
                "telemetry": self._telemetry_dict,
            }

    def snapshot(self, *, include_history: bool = True, include_logs: bool = True) -> Dict:
        # 先在无 _lock 下读取 client 原子快照，避免 _lock -> client._lock 嵌套锁序。
        cli_connected = self.client.connected
        cli_is_udp = self.client.is_udp
        cli_agent = self.client.latest_agent_state()
        cli_tx, cli_rx, cli_err = self.client.stats()
        now_m = time.monotonic()
        with self._lock:
            reject = None
            if self._last_cmd_reject is not None:
                rej_age = now_m - self._last_cmd_reject["mono"]
                if rej_age <= _CMD_REJECT_TTL_S:
                    reject = {
                        "seq": self._last_cmd_reject["seq"],
                        "cmd": self._last_cmd_reject["cmd"],
                        "result": self._last_cmd_reject["result"],
                        "msg": self._last_cmd_reject["msg"],
                        "age_s": round(rej_age, 2),
                    }
            if include_history:
                history = {
                    "t": list(self._h180_t),
                    "speed_l": list(self._h180_sl),
                    "speed_r": list(self._h180_sr),
                    "dist": list(self._h180_dist),
                    "yaw": list(self._h180_yaw),
                }
            else:
                history = {"t": [], "speed_l": [], "speed_r": [], "dist": [], "yaw": []}
            if include_logs:
                if self._logs_cache is None:
                    self._logs_cache = list(self.logs)
                logs_out = self._logs_cache
            else:
                logs_out = []
            return {
                "connected": cli_connected,
                "is_udp": cli_is_udp,
                "agent": cli_agent,
                "port": self.port,
                "baud": self.baud,
                "telemetry_rx_count": self.telemetry_rx_count,
                "telemetry_age_s": round(now_m - self.last_telemetry_mono, 2) if self.last_telemetry_mono > 0 else None,
                "uart_drive": self.uart_drive,
                "wheel_mode": self.wheel_mode,
                "cmd_throttle": self.cmd_throttle,
                "cmd_turn": self.cmd_turn,
                "cmd_wheel_l": self.cmd_wheel_l,
                "cmd_wheel_r": self.cmd_wheel_r,
                "steer_angle": self.steer_angle,
                "steer_pulse": self.steer_pulse,
                "sonar_angle": self.sonar_angle,
                "level": self.level,
                "closed_loop": self.closed_loop,
                "telemetry_enabled": self.telemetry_enabled,
                "line_pid": list(self.line_pid),
                "speed_pid": list(self.speed_pid),
                "max_pulses": list(self.max_pulses),
                "heading_pi": list(self.heading_pi),
                "fw_caps": self.fw_caps,
                "last_cmd_reject": reject,
                "stats": {"tx": cli_tx, "rx": cli_rx, "err": cli_err},
                "telemetry": dict(self._telemetry_dict),
                "history": history,
                "autotune": {
                    "running": self.autotune_running,
                    "status": self.autotune_status,
                    "result": self.autotune_result,
                    "curve_t": self.autotune_curve_t,
                    "curve_y": self.autotune_curve_y,
                    "curve_sp": self.autotune_curve_sp,
                },
                "log_seq": self._log_seq,
                "logs": logs_out,
            }
