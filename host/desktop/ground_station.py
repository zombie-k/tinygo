"""
host/desktop/ground_station.py — STM32 智能小车上位机核心引擎（纯 Python，无 GUI 依赖）

复用既有已验证模块：
  - protocol.py : v1 串口帧编解码、CRC-8、16B 遥测解析
  - client.py   : SerialClient 串口读线程与事件队列
  - autotune.py : FOPDT 辨识 + IMC + 闭环坐标下降自动 PID 整定

本模块同时服务于：
  1. Python 原生可视化上位机（host/desktop/dashboard_py.py）
  2. 可选本地 Web 仪表盘后端（host/desktop/web_server.py）
  3. 离线 --demo 仿真模式（无需连接真机即可完整体验驾驶、传感可视化与自动调参）
"""

from __future__ import annotations

import csv
import math
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Deque, Dict, List, Optional, Tuple

import autotune
import protocol as proto
from client import SerialClient

MODE_NAMES = proto.MODE_NAMES
RESULT_NAMES = proto.RESULT_NAMES


@dataclass
class TelemetrySnapshot:
    ts: float = 0.0
    mode: int = 0
    flags: int = 0
    throttle: int = 0
    turn: int = 0
    distance_mm: int = 0xFFFF
    ir_mask: int = 0
    line_mask: int = 0
    yaw_deg: float = 0.0
    speed_l: int = 0
    speed_r: int = 0
    has_ext: bool = False
    failsafe_reason: int = 0
    level: int = 0
    flags2: int = 0
    pwm_l: int = 0
    pwm_r: int = 0
    pitch_deg: int = proto.ANGLE_INVALID
    gimbal_yaw_deg: int = proto.ANGLE_INVALID
    sonar_deg: int = proto.ANGLE_INVALID

    @property
    def closed_loop_active(self) -> bool:
        return bool(self.flags2 & proto.FLAG2_CLOSED_LOOP)

    @property
    def stalled(self) -> bool:
        return bool(self.flags2 & proto.FLAG2_STALL)

    @property
    def failsafe_reason_name(self) -> str:
        return proto.FAILSAFE_REASON_NAMES.get(self.failsafe_reason, f"R{self.failsafe_reason}")

    @property
    def armed(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def ps2_ok(self) -> bool:
        return bool(self.flags & 0x02)

    @property
    def avoiding(self) -> bool:
        return bool(self.flags & 0x04)

    @property
    def obstacle(self) -> bool:
        return bool(self.flags & 0x08)

    @property
    def imu_ok(self) -> bool:
        return bool(self.flags & 0x10)

    @property
    def line_active(self) -> bool:
        return bool(self.flags & 0x20)

    @property
    def link_ok(self) -> bool:
        return bool(self.flags & 0x40)

    @property
    def failsafe(self) -> bool:
        return bool(self.flags & 0x80)

    def to_dict(self) -> Dict:
        return {
            "ts": round(self.ts, 3),
            "mode": self.mode,
            "mode_name": MODE_NAMES.get(self.mode, f"M{self.mode}"),
            "flags": self.flags,
            "armed": self.armed,
            "ps2_ok": self.ps2_ok,
            "avoiding": self.avoiding,
            "obstacle": self.obstacle,
            "imu_ok": self.imu_ok,
            "line_active": self.line_active,
            "link_ok": self.link_ok,
            "failsafe": self.failsafe,
            "throttle": self.throttle,
            "turn": self.turn,
            "distance_mm": self.distance_mm,
            "ir_mask": self.ir_mask,
            "line_mask": self.line_mask,
            "yaw_deg": round(self.yaw_deg, 2),
            "speed_l": self.speed_l,
            "speed_r": self.speed_r,
            "has_ext": self.has_ext,
            "failsafe_reason": self.failsafe_reason,
            "failsafe_reason_name": self.failsafe_reason_name,
            "level": self.level,
            "flags2": self.flags2,
            "closed_loop_active": self.closed_loop_active,
            "stalled": self.stalled,
            "pwm_l": self.pwm_l,
            "pwm_r": self.pwm_r,
            "pitch_deg": self.pitch_deg,
            "gimbal_yaw_deg": self.gimbal_yaw_deg,
            "sonar_deg": self.sonar_deg,
        }


class GroundStation:
    """线程安全的上位机核心控制器：管理串口/仿真连接、150ms Offboard 续期、遥测缓存与自动 PID 整定。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.client = SerialClient()
        self.demo_mode: bool = False
        self.port: str = ""
        self.baud: int = 115200

        # 控制状态
        self.uart_drive: bool = False
        self._drive_enabled_at: float = 0.0
        self.wheel_mode: bool = False
        self._cached_ports: List[str] = self.list_ports()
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

        # 遥测与历史曲线（60s @ 10Hz = 600 点）
        self.t0: float = time.monotonic()
        self.telemetry = TelemetrySnapshot()
        self.telemetry_rx_count: int = 0
        self.last_telemetry_mono: float = 0.0
        self.hist_t: Deque[float] = deque(maxlen=600)
        self.hist_sl: Deque[int] = deque(maxlen=600)
        self.hist_sr: Deque[int] = deque(maxlen=600)
        self.hist_dist: Deque[float] = deque(maxlen=600)
        self.hist_yaw: Deque[float] = deque(maxlen=600)
        self.logs: Deque[Dict] = deque(maxlen=200)
        self._log_seq: int = 0

        # 统计计数（兼容 Demo 与串口模式）
        self.demo_tx: int = 0
        self.demo_rx: int = 0
        self.demo_err: int = 0

        # Demo 仿真内部状态
        self._demo_mode_id: int = 0
        self._demo_armed: bool = False
        self._demo_failsafe: bool = False
        self._demo_yaw: float = 0.0
        self._demo_sl: float = 0.0
        self._demo_sr: float = 0.0
        self._demo_last_drive: float = 0.0

        # 自动 PID 调参状态
        self.autotune_running: bool = False
        self.autotune_status: str = "Ready"
        self.autotune_result: Optional[Dict] = None
        self.autotune_curve_t: List[float] = []
        self.autotune_curve_y: List[float] = []
        self.autotune_curve_sp: float = 0.0
        self._autotune_cancel = threading.Event()
        self._autotune_target = None

        # 后台调度线程（50ms 事件处理 + 150ms Offboard 心跳 + 100ms Demo 遥测）
        self._stop = threading.Event()
        self._bg_thread = threading.Thread(target=self._bg_loop, daemon=True, name="gs-loop")
        self._bg_thread.start()

    # ------------------------------------------------------------------ 生命周期
    def close(self) -> None:
        self._stop.set()
        if self.uart_drive or self.autotune_running:
            try:
                self.emergency_stop()
            except Exception:
                pass
        self.disconnect()
        if self._bg_thread.is_alive() and threading.current_thread() is not self._bg_thread:
            self._bg_thread.join(timeout=0.5)

    @staticmethod
    def list_ports() -> List[str]:
        return SerialClient.list_ports()

    @property
    def connected(self) -> bool:
        return self.demo_mode or self.client.connected

    @property
    def is_udp(self) -> bool:
        return (not self.demo_mode) and self.client.is_udp

    def latest_media(self) -> Tuple[int, Optional[Dict], bytes]:
        if self.demo_mode:
            return 0, None, b""
        return self.client.latest_media()

    def agent_state(self) -> Optional[Dict]:
        if self.demo_mode:
            return None
        return self.client.latest_agent_state()

    def set_agent_owner(self, owner: str) -> None:
        self.client.send_agent_cmd({"op": "set_owner", "owner": owner})
        self.log("SYS", f"请求切换树莓派控制权 -> {owner}")

    def set_agent_vision(
        self,
        track_mode: str = "",
        yaw_kp: Optional[float] = None,
        yaw_kd: Optional[float] = None,
        pitch_kp: Optional[float] = None,
        pitch_kd: Optional[float] = None,
    ) -> None:
        payload: Dict = {"op": "set_vision"}
        if track_mode:
            payload["track_mode"] = track_mode
        if yaw_kp is not None:
            payload["yaw_kp"] = float(yaw_kp)
        if yaw_kd is not None:
            payload["yaw_kd"] = float(yaw_kd)
        if pitch_kp is not None:
            payload["pitch_kp"] = float(pitch_kp)
        if pitch_kd is not None:
            payload["pitch_kd"] = float(pitch_kd)
        self.client.send_agent_cmd(payload)
        self.log("SYS", f"下发树莓派视觉参数: {payload}")

    def reset_agent_tracker(self) -> None:
        self.client.send_agent_cmd({"op": "reset_tracker"})
        self.log("SYS", "请求复位树莓派视觉跟踪器（云台回 90°）")

    def set_gimbal_angle(self, pitch: int, yaw: int) -> None:
        p = max(0, min(180, int(pitch)))
        y = max(0, min(180, int(yaw)))
        self._send_cmd(
            proto.DEV_STEERING,
            proto.CMD_STEERING_SET_GIMBAL,
            struct.pack(">BB", p, y),
            f"Gimbal(P={p}°,Y={y}°)",
        )

    def connect_serial(self, port: str, baud: int = 115200) -> None:
        self.disconnect()
        self.client.connect(port, baud)
        with self._lock:
            self.demo_mode = False
            self.port = port
            self.baud = baud
            self.telemetry_rx_count = 0
            self.last_telemetry_mono = 0.0
            self._cached_ports = self.list_ports()
            self._append_log("SYS", f"Connected {port} @ {baud}")
        # 注意：不在打开串口第 0ms 立刻写帧（/dev/rfcomm0 蓝牙刚建链时立刻写会触发 readiness 报错）；
        # 固件开机默认 TelemetryEnabled=true，直接被动接收 10Hz 遥测，按需点 Ping 按钮即可同步状态。

    def connect_demo(self) -> None:
        self.disconnect()
        with self._lock:
            self.demo_mode = True
            self.port = "DEMO"
            self.baud = 115200
            self._demo_mode_id = 0
            self._demo_armed = False
            self._demo_failsafe = False
            self._demo_yaw = 0.0
            self._demo_sl = 0.0
            self._demo_sr = 0.0
            self._append_log("SYS", "已进入本地 Demo 仿真模式（无需 STM32 硬件）")

    def disconnect(self) -> None:
        with self._lock:
            self.uart_drive = False
            self.wheel_mode = False
            self.cmd_throttle = 0
            self.cmd_turn = 0
            self.cmd_wheel_l = 0
            self.cmd_wheel_r = 0
            self.demo_mode = False
        self.client.disconnect()

    def _append_log(self, tag: str, msg: str) -> None:
        self._log_seq += 1
        self.logs.append({"seq": self._log_seq, "ts": round(time.monotonic() - self.t0, 2), "tag": tag, "msg": msg})

    def clear_logs(self) -> None:
        with self._lock:
            self.logs.clear()
            self._log_seq += 1

    def log(self, tag: str, msg: str) -> None:
        """线程安全地追加一条日志（供 GUI 层报告本地错误/提示）。"""
        with self._lock:
            self._append_log(tag, msg)

    # ------------------------------------------------------------------ 指令下发
    def _send_cmd(self, dev: int, cmd: int, payload: bytes = b"", desc: str = "") -> None:
        if not self.connected:
            raise RuntimeError("尚未连接串口或 Demo 模式")
        if self.demo_mode:
            with self._lock:
                self.demo_tx += 1
                self.demo_rx += 1
                if desc:
                    self._append_log("TX", f"{desc} -> OK (DEMO)")
            return
        seq = self.client.send(dev, cmd, payload)
        with self._lock:
            if desc:
                self._append_log("TX", f"#{seq} {desc}")

    def refresh_ports(self) -> List[str]:
        ports = self.list_ports()
        with self._lock:
            self._cached_ports = ports
        return ports

    def ping(self) -> None:
        self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, b"", "System.Ping")

    def request_status(self) -> None:
        self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS, b"", "System.GetStatus")

    def set_telemetry(self, enabled: bool) -> None:
        with self._lock:
            self.telemetry_enabled = bool(enabled)
        if self.connected:
            self._send_cmd(
                proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_TELEMETRY,
                struct.pack(">B", 1 if enabled else 0),
                f"SetTelemetry({1 if enabled else 0})",
            )

    def set_mode(self, mode: int) -> None:
        mode = max(0, min(3, int(mode)))
        self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_MODE, struct.pack(">B", mode), f"SetMode({MODE_NAMES.get(mode, mode)})")
        with self._lock:
            if mode != 3:
                self.uart_drive = False
            if self.demo_mode:
                self._demo_mode_id = mode
                self._demo_armed = False
                self._demo_last_drive = time.monotonic()

    def set_ready(self, armed: bool) -> None:
        val = 1 if armed else 0
        self._send_cmd(proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY, struct.pack(">B", val), f"SetReady({val})")
        with self._lock:
            if not armed:
                self.uart_drive = False
            if self.demo_mode:
                self._demo_armed = bool(armed)
                if armed:
                    self._demo_failsafe = False
                    self._demo_last_drive = time.monotonic()

    def enter_link_and_arm(self) -> None:
        """一键安全进入 Offboard 并武装，同时开启 150ms 驾驶保活续期。"""
        self.set_mode(3)
        self.set_ready(True)
        with self._lock:
            self.uart_drive = True
            self.wheel_mode = False
            self._drive_enabled_at = time.monotonic()
            self.cmd_throttle = 0
            self.cmd_turn = 0
            self.cmd_wheel_l = 0
            self.cmd_wheel_r = 0
            self._demo_last_drive = time.monotonic()
        self.send_drive(0, 0)

    def emergency_stop(self) -> None:
        """最高优先级急停：清零目标、中止正在运行的实机 Auto-Tune、退出 UART 驾驶并下发 Chassis.Stop。"""
        with self._lock:
            self.uart_drive = False
            self.wheel_mode = False
            self.cmd_throttle = 0
            self.cmd_turn = 0
            self.cmd_wheel_l = 0
            self.cmd_wheel_r = 0
            if self.demo_mode:
                self._demo_armed = False
                self._demo_failsafe = True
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
        if self.connected:
            try:
                self._send_cmd(proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP, b"", "EMERGENCY STOP")
            except Exception as exc:
                with self._lock:
                    self._append_log("ERR", f"急停发送失败: {exc}")

    def set_drive_target(self, throttle: int, turn: int) -> None:
        thr = max(-100, min(100, int(throttle)))
        trn = max(-100, min(100, int(turn)))
        with self._lock:
            self.wheel_mode = False
            self.cmd_throttle = thr
            self.cmd_turn = trn
        if self.connected and self.uart_drive:
            self.send_drive(thr, trn)

    def send_drive(self, throttle: int, turn: int) -> None:
        thr = max(-100, min(100, int(throttle)))
        trn = max(-100, min(100, int(turn)))
        self._send_cmd(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_DRIVE, struct.pack(">bb", thr, trn), "")
        with self._lock:
            if self.demo_mode:
                self._demo_last_drive = time.monotonic()

    def send_wheel(self, left: int, right: int) -> None:
        """纯发送轮速帧（供保活线程调用，不覆写 wheel_mode 避免与 Drive 切换竞态）。"""
        l = max(-100, min(100, int(left)))
        r = max(-100, min(100, int(right)))
        self._send_cmd(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_WHEEL, struct.pack(">bb", l, r), "")
        with self._lock:
            if self.demo_mode:
                self._demo_last_drive = time.monotonic()

    def set_wheel_target(self, left: int, right: int) -> None:
        l = max(-100, min(100, int(left)))
        r = max(-100, min(100, int(right)))
        with self._lock:
            self.wheel_mode = True
            self.cmd_wheel_l = l
            self.cmd_wheel_r = r
        if self.connected and self.uart_drive:
            self.send_wheel(l, r)

    def set_level(self, level: int) -> None:
        lv = max(0, min(90, int(level)))
        with self._lock:
            self.level = lv
        if self.connected:
            self._send_cmd(proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_LEVEL, struct.pack(">B", lv), f"SetLevel({lv})")

    def set_line_pid(self, kp: int, ki: int, kd: int) -> None:
        kp_i = max(0, min(10000, int(kp)))
        ki_i = max(0, min(10000, int(ki)))
        kd_i = max(0, min(10000, int(kd)))
        if self.connected:
            self._send_cmd(
                proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_PID,
                struct.pack(">hhh", kp_i, ki_i, kd_i),
                f"LinePID({kp_i},{ki_i},{kd_i})",
            )
        with self._lock:
            self.line_pid = [kp_i, ki_i, kd_i]

    def set_heading_pi(self, kp: int, ki: int, deadband_cdeg: int = 100) -> None:
        kp_i = max(0, min(5000, int(kp)))
        ki_i = max(0, min(5000, int(ki)))
        db_i = max(0, min(2000, int(deadband_cdeg)))
        if self.connected:
            self._send_cmd(
                proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_HEADING_PI,
                struct.pack(">hhh", kp_i, ki_i, db_i),
                f"HeadingPI(Kp={kp_i},Ki={ki_i},DB={db_i})",
            )
        with self._lock:
            self.heading_pi = [kp_i, ki_i, db_i]

    def set_speed_pid(self, kp: int, ki: int, kd: int) -> None:
        kp_i = max(0, min(10000, int(kp)))
        ki_i = max(0, min(10000, int(ki)))
        kd_i = max(0, min(10000, int(kd)))
        if self.connected:
            self._send_cmd(
                proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_SPEED_PID,
                struct.pack(">hhh", kp_i, ki_i, kd_i),
                f"SpeedPID({kp_i},{ki_i},{kd_i})",
            )
        with self._lock:
            self.speed_pid = [kp_i, ki_i, kd_i]

    def set_closed_loop(self, enabled: bool) -> None:
        with self._lock:
            self.closed_loop = bool(enabled)
        if self.connected:
            self._send_cmd(
                proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_CLOSED_LOOP,
                struct.pack(">B", 1 if enabled else 0),
                f"ClosedLoop({1 if enabled else 0})",
            )

    def set_max_pulses(self, left: int, right: int) -> None:
        l = max(1, min(65535, int(left)))
        r = max(1, min(65535, int(right)))
        with self._lock:
            self.max_pulses = [l, r]
        if self.connected:
            self._send_cmd(
                proto.DEV_CHASSIS, proto.CMD_CHASSIS_SET_MAX_PULSES,
                struct.pack(">HH", l, r),
                f"MaxPulses({l},{r})",
            )

    def set_steering_angle(self, angle: int) -> None:
        ang = max(0, min(180, int(angle)))
        with self._lock:
            self.steer_angle = ang
            self.steer_pulse = int(round(500 + ang * 2000.0 / 180.0))
        if self.connected:
            self._send_cmd(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, struct.pack(">B", ang), f"SteerAngle({ang})")

    def set_steering_pulse(self, us: int) -> None:
        pulse = max(500, min(2500, int(us)))
        with self._lock:
            self.steer_pulse = pulse
            self.steer_angle = int(round((pulse - 500) * 180.0 / 2000.0))
        if self.connected:
            self._send_cmd(proto.DEV_STEERING, proto.CMD_STEERING_SET_PULSE, struct.pack(">H", pulse), f"SteerPulse({pulse}us)")

    def center_steering(self) -> None:
        with self._lock:
            self.steer_angle = 90
            self.steer_pulse = 1500
        if self.connected:
            self._send_cmd(proto.DEV_STEERING, proto.CMD_STEERING_CENTER, b"", "SteerCenter(90)")

    def set_sonar_angle(self, angle: int) -> None:
        ang = max(0, min(180, int(angle)))
        with self._lock:
            self.sonar_angle = ang
        if self.connected:
            self._send_cmd(proto.DEV_SONAR, proto.CMD_SONAR_SET_SERVO_ANGLE, struct.pack(">B", ang), f"SonarAngle({ang})")

    def reset_yaw(self) -> None:
        if self.connected:
            self._send_cmd(proto.DEV_IMU, proto.CMD_IMU_RESET_YAW, b"", "IMU.ResetYaw")
        with self._lock:
            if self.demo_mode:
                self._demo_yaw = 0.0

    # ------------------------------------------------------------------ 自动 PID 整定
    def start_autotune(self, simulate: Optional[bool] = None) -> bool:
        """在后台线程启动 FOPDT + IMC + 坐标下降自动速度环整定。"""
        with self._lock:
            if self.autotune_running:
                return False
            use_sim = self.demo_mode or (not self.client.connected) if simulate is None else simulate
            port, baud = self.port, self.baud
            self.autotune_running = True
            self.autotune_status = "Running FOPDT + IMC Auto-Tune..."
            self._append_log("TUNE", f"启动自动速度环整定 ({'仿真电机模型' if use_sim else f'实机 {port}'})")

        def _worker() -> None:
            reopen_serial = False
            try:
                self._autotune_cancel.clear()
                if not use_sim and self.client.connected:
                    # 临时释放串口给 HardwareTarget 独占，结束后自动重连
                    self.uart_drive = False
                    self.client.disconnect()
                    reopen_serial = True
                    time.sleep(0.15)
                target = (
                    autotune.SimulatedPlant()
                    if use_sim
                    else autotune.HardwareTarget(port, baud, cancel_event=self._autotune_cancel)
                )
                with self._lock:
                    self._autotune_target = target
                res = autotune.run_autotune(target)
                best = res["best"]
                ml, mr = res["model_left"], res["model_right"]

                # 用最优参数生成一条平滑的闭环阶跃响应曲线供仪表盘绘制
                # max_pulses_50ms 已是实测带载稳态值，load_factor 置 1.0 避免二次衰减。
                sim_eval = autotune.SimulatedPlant(
                    max_pulses_l=float(ml["max_pulses_50ms"]),
                    max_pulses_r=float(mr["max_pulses_50ms"]),
                    tau_s=max(0.08, 0.5 * (ml["tau_s"] + mr["tau_s"])),
                    dead_time_s=max(0.02, 0.5 * (ml["theta_s"] + mr["theta_s"])),
                    load_factor=1.0,
                )
                t_c, yl_c, yr_c, _ = sim_eval.run_closed_loop_step(
                    ml["max_pulses_50ms"], mr["max_pulses_50ms"],
                    best["kp"], best["ki"], best["kd"], 50, 2.0,
                )
                y_avg = [round(0.5 * (a + b), 2) for a, b in zip(yl_c, yr_c)]
                sp = 50.0 * (ml["max_pulses_50ms"] + mr["max_pulses_50ms"]) / 200.0

                with self._lock:
                    self.autotune_result = res
                    self.autotune_curve_t = [round(x, 3) for x in t_c]
                    self.autotune_curve_y = y_avg
                    self.autotune_curve_sp = round(sp, 1)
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
                if reopen_serial and not self._stop.is_set() and not self.demo_mode and not self.client.connected:
                    try:
                        self.client.connect(port, baud)
                    except Exception:
                        pass
                with self._lock:
                    self.autotune_running = False

        threading.Thread(target=_worker, daemon=True, name="gs-autotune").start()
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

    def build_go_config_snippet(self) -> str:
        with self._lock:
            hkp, hki, hdb = self.heading_pi
            lkp, lki, lkd = self.line_pid
            kp, ki, kd = self.speed_pid
            ml, mr = self.max_pulses
            cl = "true" if self.closed_loop else "false"
            auto_snip = self.autotune_result.get("go_snippet") if self.autotune_result else None
        header = (
            f"HeadingHoldKp:               {hkp},\n"
            f"HeadingHoldKi:               {hki},\n"
            f"HeadingHoldDeadbandCentiDeg: {hdb},\n"
            "HeadingHoldMaxTurn:          25,\n\n"
            f"LineKp:                      {lkp},\n"
            f"LineKi:                      {lki},\n"
            f"LineKd:                      {lkd},\n\n"
        )
        if auto_snip:
            return header + auto_snip
        return (
            header
            + "Speed: control.SpeedConfig{\n"
            f"\tEnabled:         {cl},\n"
            f"\tMaxPulsesL:      {ml},\n"
            f"\tMaxPulsesR:      {mr},\n"
            "\tEncoderSignL:    1,\n"
            "\tEncoderSignR:    1,\n"
            "\tMinPWM:          5,\n"
            f"\tKp:              {kp},\n"
            f"\tKi:              {ki},\n"
            f"\tKd:              {kd},\n"
            "\tSlewLimit:       30,\n"
            "\tStallPWM:        60,\n"
            "\tStallCycles:     20,\n"
            "\tControlPeriodMs: 50,\n"
            "},"
        )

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
        self.telemetry_rx_count += 1
        self.last_telemetry_mono = time.monotonic()
        self.hist_t.append(snap.ts)
        self.hist_sl.append(snap.speed_l)
        self.hist_sr.append(snap.speed_r)
        self.hist_dist.append(float(snap.distance_mm) if snap.distance_mm != 0xFFFF else float("nan"))
        self.hist_yaw.append(snap.yaw_deg)

    def _step_demo(self, dt: float) -> None:
        now = time.monotonic()
        t = now - self.t0
        with self._lock:
            if self._demo_mode_id == 3 and self._demo_armed:
                if now - self._demo_last_drive > 0.55:
                    self._demo_armed = False
                    self._demo_failsafe = True
                    self._demo_mode_id = 0
                    self.uart_drive = False
                    self._append_log("WARN", "DEMO Offboard 链路超时 (>500ms)，自动解除武装")

            if self._demo_armed and not self._demo_failsafe:
                if self.wheel_mode:
                    tl, tr = self.cmd_wheel_l, self.cmd_wheel_r
                else:
                    l = self.cmd_throttle + self.cmd_turn
                    r = self.cmd_throttle - self.cmd_turn
                    pk = max(abs(l), abs(r), 100)
                    tl, tr = l * 100.0 / pk, r * 100.0 / pk
            else:
                tl, tr = 0.0, 0.0

            # 一阶电机响应近似 (counts/s)
            max_cps_l = self.max_pulses[0] * 20.0
            max_cps_r = self.max_pulses[1] * 20.0
            alpha = min(1.0, dt / 0.18)
            self._demo_sl += alpha * (tl / 100.0 * max_cps_l - self._demo_sl)
            self._demo_sr += alpha * (tr / 100.0 * max_cps_r - self._demo_sr)
            self._demo_yaw = (self._demo_yaw + (self._demo_sl - self._demo_sr) * 0.008 * dt) % 360.0
            if self._demo_yaw > 180.0:
                self._demo_yaw -= 360.0

            # 模拟超声障碍物距离 & 5 路循迹扫描
            dist_mm = int(max(180, min(2200, 950 + 700 * math.sin(t * 0.45))))
            line_idx = int((math.sin(t * 0.8) + 1.0) * 2.49)
            line_mask = (1 << line_idx) & 0x1F
            ir_mask = 0x01 if dist_mm < 320 else 0
            flags = 0
            if self._demo_armed:
                flags |= 0x01
            flags |= 0x02  # PS2 OK
            if self._demo_mode_id == 2 and dist_mm < 350:
                flags |= 0x04  # Avoiding
            if dist_mm < 350:
                flags |= 0x08  # Obstacle
            flags |= 0x10  # IMU OK
            if line_mask:
                flags |= 0x20
            if self._demo_mode_id == 3:
                flags |= 0x40
            if self._demo_failsafe:
                flags |= 0x80

            snap = TelemetrySnapshot(
                ts=t,
                mode=self._demo_mode_id,
                flags=flags,
                throttle=self.cmd_throttle if self._demo_armed else 0,
                turn=self.cmd_turn if self._demo_armed else 0,
                distance_mm=dist_mm,
                ir_mask=ir_mask,
                line_mask=line_mask,
                yaw_deg=self._demo_yaw,
                speed_l=int(round(self._demo_sl)),
                speed_r=int(round(self._demo_sr)),
            )
            self.demo_rx += 1
            self._record_telemetry(snap)

    def _drain_serial(self) -> None:
        for ev in self.client.drain():
            if ev.direction == "err":
                with self._lock:
                    self._append_log("ERR", str(ev.packet.get("error", "serial error")))
                    self.uart_drive = False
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
                    snap = TelemetrySnapshot(
                        ts=time.monotonic() - self.t0,
                        mode=tel["mode"],
                        flags=tel["flags"],
                        throttle=tel["throttle"],
                        turn=tel["turn"],
                        distance_mm=tel["distance"],
                        ir_mask=tel["ir"],
                        line_mask=tel["line"],
                        yaw_deg=tel["yaw"] / 100.0,
                        speed_l=tel["speed_l"],
                        speed_r=tel["speed_r"],
                        has_ext=tel["has_ext"],
                        failsafe_reason=tel["failsafe_reason"],
                        level=tel["level"],
                        flags2=tel["flags2"],
                        pwm_l=tel["pwm_l"],
                        pwm_r=tel["pwm_r"],
                        pitch_deg=tel["pitch_deg"],
                        gimbal_yaw_deg=tel["yaw_deg"],
                        sonar_deg=tel["sonar_deg"],
                    )
                    with self._lock:
                        if tel["has_ext"]:
                            self.level = tel["level"]
                            self.closed_loop = bool(tel["flags2"] & proto.FLAG2_CLOSED_LOOP)
                            if tel["sonar_deg"] <= 180:
                                self.sonar_angle = tel["sonar_deg"]
                        self._record_telemetry(snap)
                        # 给 Offboard+Arm 切换留 1.0s 宽限期，防止切换前已在途的旧遥测帧立刻误关 uart_drive
                        if (
                            self.uart_drive
                            and (time.monotonic() - self._drive_enabled_at > 1.0)
                            and (snap.mode != 3 or not snap.armed or snap.failsafe)
                        ):
                            self.uart_drive = False
                            self._append_log("WARN", "Telemetry left Offboard/Armed -> UART drive OFF")
                elif pkt.get("type") == proto.TYPE_RSP:
                    payload = pkt.get("payload") or b""
                    res_code = payload[0] if payload else 0
                    rname = RESULT_NAMES.get(res_code, f"R{res_code}")
                    with self._lock:
                        self._append_log("RX", f"#{pkt.get('seq')} dev={pkt.get('dev')} cmd={pkt.get('cmd')} -> {rname}")
                        # 解析 System.GetStatus 响应: [result, mode, armed, level, flags]
                        if (
                            res_code == proto.RESULT_OK
                            and pkt.get("dev") == proto.DEV_SYSTEM
                            and pkt.get("cmd") == proto.CMD_SYSTEM_STATUS
                            and len(payload) >= 5
                        ):
                            mode, armed, level, flags = payload[1], payload[2], payload[3], payload[4]
                            self.level = level
                            self.telemetry.mode = mode
                            # 保留遥测实时位 bit3 (obstacle) 与 bit4 (IMU health)，避免被 Status 静态能力位覆盖
                            keep_bits = self.telemetry.flags & ((1 << 3) | (1 << 4))
                            status_bits = flags & ~((1 << 0) | (1 << 3) | (1 << 4))
                            self.telemetry.flags = keep_bits | status_bits | (0x01 if armed else 0)
                        if res_code == proto.RESULT_NOT_ARMED:
                            self.uart_drive = False

    def _bg_loop(self) -> None:
        last_keepalive = 0.0
        last_demo = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if self.client.connected:
                try:
                    self._drain_serial()
                except Exception as exc:
                    with self._lock:
                        self._append_log("ERR", f"遥测解析异常: {exc}")
            elif self.demo_mode and (now - last_demo >= 0.1):
                self._step_demo(now - last_demo)
                last_demo = now

            # UART Offboard 驾驶 150ms 保活续期（固件超时 500ms；锁内二次校验 uart_drive 防急停竞态）
            if now - last_keepalive >= 0.15:
                with self._lock:
                    should_send = self.connected and self.uart_drive
                    wm = self.wheel_mode
                    thr, trn = self.cmd_throttle, self.cmd_turn
                    wl, wr = self.cmd_wheel_l, self.cmd_wheel_r
                if should_send:
                    try:
                        if wm:
                            self.send_wheel(wl, wr)
                        else:
                            self.send_drive(thr, trn)
                    except Exception:
                        with self._lock:
                            self.uart_drive = False
                    last_keepalive = now
            time.sleep(0.03)

    # ------------------------------------------------------------------ 状态快照（供 Python/Web UI）
    def snapshot(self) -> Dict:
        with self._lock:
            tx = self.demo_tx if self.demo_mode else self.client.tx_count
            rx = self.demo_rx if self.demo_mode else self.client.rx_count
            err = self.demo_err if self.demo_mode else self.client.error_count
            return {
                "connected": self.connected,
                "is_udp": self.is_udp,
                "agent": self.agent_state(),
                "demo_mode": self.demo_mode,
                "port": self.port,
                "baud": self.baud,
                "ports": list(self._cached_ports),
                "telemetry_rx_count": self.telemetry_rx_count,
                "telemetry_age_s": round(time.monotonic() - self.last_telemetry_mono, 2) if self.last_telemetry_mono > 0 else None,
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
                "stats": {"tx": tx, "rx": rx, "err": err},
                "telemetry": self.telemetry.to_dict(),
                "history": {
                    "t": [round(x, 2) for x in list(self.hist_t)[-180:]],
                    "speed_l": list(self.hist_sl)[-180:],
                    "speed_r": list(self.hist_sr)[-180:],
                    "dist": [None if math.isnan(x) else round(x, 1) for x in list(self.hist_dist)[-180:]],
                    "yaw": [round(x, 2) for x in list(self.hist_yaw)[-180:]],
                },
                "autotune": {
                    "running": self.autotune_running,
                    "status": self.autotune_status,
                    "result": self.autotune_result,
                    "curve_t": self.autotune_curve_t,
                    "curve_y": self.autotune_curve_y,
                    "curve_sp": self.autotune_curve_sp,
                },
                "log_seq": self._log_seq,
                "logs": list(self.logs),
            }
