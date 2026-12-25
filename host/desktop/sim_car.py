"""host/desktop/sim_car.py — 高保真 Protocol v2 离线仿真小车（GUI --demo / Voice / Auto-Tune 统一复用）。

线程与依赖约定：
  - 内部以 100Hz 后台线程推进物理状态机，外部接口受单把可重入锁保护；零第三方依赖。

物理与控制建模（与 STM32 固件对齐）：
  - AkeMan 云台 Pitch 水平中位统一 75°（Arcade 为 80°），云台斜坡 200°/s；
  - 统一右手系偏航角：CCW 左转为正、CW 右转为负（YawCentiDeg 与 CMD_CHASSIS_TURN_ANGLE 符号完全一致）；
  - 50ms 速度环：归一化 ‰ 误差前馈+PI 闭环、SlewLimit (akeman=25%/50ms, arcade=30%/50ms)、一阶电机机电惯性；
  - 阿克曼转向几何：AK 模式下内轮比 inner = t * (1 - 0.45*|u|)，且原地无油门(throttle=0)无差速力矩；
  - 本地 100Hz 闭环机动原语：
      * CMD_CHASSIS_TURN_ANGLE：AK 下自动回正前轮并临时切差速原地转，退出恢复策略，±1.5° 收敛+100ms 稳态确认；
      * CMD_CHASSIS_DRIVE_DIST：编码器累计里程闭环 + 可选航向保持 + 350mm 前向障碍立即中止；
  - 24B Protocol v2 遥测（含 SteerDeg / UptimeMs16 / OdomDelta / ManeuverState / SensorBits）与 7B Status。
"""
from __future__ import annotations

import math
import queue
import struct
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

import protocol as proto
import relay

GIMBAL_PITCH_MIN = 15
GIMBAL_PITCH_MAX = 175
GIMBAL_YAW_MIN = 10
GIMBAL_YAW_MAX = 170
GIMBAL_YAW_CENTER = 90
GIMBAL_PITCH_CENTER_AKEMAN = 75
GIMBAL_PITCH_CENTER_ARCADE = 80
SONAR_STOP_MM = 350

AKEMAN_CAPS = (
    proto.CAP_STEER_SERVO
    | proto.CAP_GIMBAL
    | proto.CAP_IMU
    | proto.CAP_ENCODERS
    | proto.CAP_LINE
    | proto.CAP_IR
    | proto.CAP_SONAR_SERVO
    | proto.CAP_AUTO_AVOID
    | proto.CAP_OFFBOARD
)
ARCADE_CAPS = AKEMAN_CAPS & ~proto.CAP_STEER_SERVO


def _clamp(val: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(val)))


def wrap180(angle_deg: float) -> float:
    """将偏航角规约到 (-180.0, 180.0]。"""
    d = (float(angle_deg) + 180.0) % 360.0 - 180.0
    return 180.0 if d <= -180.0 else d


class SimCar:
    """高保真本地仿真后端（对外提供与串口/UDP 相同的帧收发与事件推送接口）。"""

    def __init__(
        self,
        *,
        car: str = "akeman",
        with_vision: bool = True,
        clock: Callable[[], float] = time.monotonic,
        sleep: Optional[Callable[[float], None]] = None,
        tick_s: float = 0.01,
        auto_loop: bool = True,
    ) -> None:
        car_norm = str(car or "akeman").strip().lower()
        if car_norm not in ("akeman", "arcade"):
            car_norm = "akeman"
        self.car = car_norm
        self.with_vision = bool(with_vision)
        self._clock = clock
        self._sleep = sleep
        self._tick_s = max(0.001, float(tick_s))
        self._auto_loop = bool(auto_loop)

        self.fw_caps = AKEMAN_CAPS if car_norm == "akeman" else ARCADE_CAPS
        self._default_pitch = GIMBAL_PITCH_CENTER_AKEMAN if car_norm == "akeman" else GIMBAL_PITCH_CENTER_ARCADE
        self._slew_limit = 25 if car_norm == "akeman" else 30

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._connected = False
        self._seq = 0
        self.port = f"demo://{car_norm}"
        self.baud = 115200

        # 回调钩子（由 CarSession 注册，事件驱动零额外轮询线程）
        self._on_frame: Optional[Callable[[Dict[str, Any]], None]] = None
        self._on_agent: Optional[Callable[[Dict[str, Any]], None]] = None
        self._inbox: "queue.Queue[Dict[str, Any]]" = queue.Queue(maxsize=512)

        # 固件物理状态
        self._sim_ms = 0
        self._tick_count = 0
        self._mode = proto.MODE_RC
        self._armed = False
        self._failsafe = False
        self._failsafe_reason = proto.FAILSAFE_NONE
        self._telemetry_enabled = True
        self._last_link_ms = 0

        # 底盘命令与执行器状态
        self._cmd_mode = "drive"  # "drive" | "wheel"
        self._cmd_throttle = 0
        self._cmd_turn = 0
        self._cmd_wheel_l = 0
        self._cmd_wheel_r = 0
        self._eff_throttle = 0
        self._eff_turn = 0
        self._pwm_l = 0.0
        self._pwm_r = 0.0
        self._speed_l_50ms = 0.0
        self._speed_r_50ms = 0.0
        self._odom_accum = 0.0

        # 速度环配置与积分器（归一化 ‰ 误差量纲，与 firmware/control/speed.go 对齐）
        self._level = 40
        self._closed_loop = True
        self._max_pulses_l = 422 if car_norm == "akeman" else 370
        self._max_pulses_r = 418 if car_norm == "akeman" else 370
        self._plant_max_l = 420.0 if car_norm == "akeman" else 365.0
        self._plant_max_r = 415.0 if car_norm == "akeman" else 360.0
        self._plant_tau_s = 0.18
        self._speed_kp = 750 if car_norm == "akeman" else 560
        self._speed_ki = 200 if car_norm == "akeman" else 180
        self._speed_kd = 0
        self._corr_l = 0.0
        self._corr_r = 0.0
        self._prev_err_l = 0.0
        self._prev_err_r = 0.0

        # 转向/云台/声呐/传感器状态
        self._steer_ak = car_norm == "akeman"
        self._steer_deg = 90 if car_norm == "akeman" else proto.ANGLE_INVALID
        self._sonar_deg = 90
        self._pitch_cur = float(self._default_pitch)
        self._pitch_tgt = float(self._default_pitch)
        self._yaw_cur = float(GIMBAL_YAW_CENTER)
        self._yaw_tgt = float(GIMBAL_YAW_CENTER)
        self._distance_mm = 1200
        self._ir_mask = 0
        self._line_mask = 0
        self._imu_ok = True
        self._imu_yaw_deg = 0.0  # CCW 左转为正、CW 右转为负
        self._imu_yaw_unwrapped_deg = 0.0  # 连续积分角（供 100Hz TurnAngle 防 ±180° 跳变）

        # 本地 100Hz 闭环机动原语状态（TurnAngle / DriveDist）
        self._maneuver_state = proto.MANEUVER_IDLE
        self._maneuver_kind = ""  # "turn" | "dist"
        self._maneuver_saved_steer: Optional[bool] = None
        self._maneuver_start_ms = 0
        self._maneuver_timeout_ms = 0
        self._maneuver_max_speed = 40
        self._maneuver_settle_ms = 0
        self._turn_start_yaw = 0.0
        self._turn_target_deg = 0.0  # CCW 为正
        self._dist_target_pulses = 0.0
        self._dist_traveled_pulses = 0.0
        self._dist_hold_heading = False
        self._dist_start_yaw = 0.0

        self._agent_state: Optional[Dict[str, Any]] = (
            {
                "req_id": 0,
                "ok": True,
                "owner": relay.OWNER_PC,
                "has_vision": True,
                "has_detector": True,
                "vision_mode": relay.VISION_DETECT,
                "track_mode": "cascade",
                "yaw_kp": 60.0,
                "yaw_kd": 10.0,
                "pitch_kp": 40.0,
                "pitch_kd": 8.0,
            }
            if self.with_vision
            else None
        )

    # ------------------------------------------------------------------ 测试与故障注入辅助
    def set_callbacks(
        self,
        on_frame: Optional[Callable[[Dict[str, Any]], None]] = None,
        on_agent: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> None:
        with self._lock:
            self._on_frame = on_frame
            self._on_agent = on_agent

    def set_obstacle_distance(self, mm: int) -> None:
        """注入超声波距离（0=无回波，1..349=触发前向遇障）。"""
        with self._lock:
            self._distance_mm = _clamp(mm, 0, 0xFFFF)
            if self._connected:
                self._emit_telemetry_locked()

    def set_imu_state(self, *, ok: Optional[bool] = None, yaw_deg: Optional[float] = None) -> None:
        """测试辅助：设置 IMU 健康标志或偏航角（CCW 为正）。"""
        with self._lock:
            if ok is not None:
                self._imu_ok = bool(ok)
            if yaw_deg is not None:
                self._imu_yaw_deg = wrap180(yaw_deg)
                self._imu_yaw_unwrapped_deg = float(yaw_deg)
            if self._connected:
                self._emit_telemetry_locked()

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def is_udp(self) -> bool:
        with self._lock:
            return self._connected and self.with_vision

    def latest_agent_state(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._agent_state) if (self._connected and self._agent_state is not None) else None

    def connect(self, port: str = "", baud: int = 115200) -> bool:
        self.disconnect()
        with self._lock:
            self._connected = True
            self.port = port or f"demo://{self.car}"
            self.baud = baud
            self._stop_evt = threading.Event()
            stop_evt = self._stop_evt
            self._emit_telemetry_locked()
            if self._agent_state is not None and self._on_agent is not None:
                ag = dict(self._agent_state)
            else:
                ag = None
            if self._auto_loop:
                t = threading.Thread(target=self._sim_loop, args=(stop_evt,), daemon=True, name="sim-car")
                t.start()
                self._thread = t
        if ag is not None and self._on_agent is not None:
            self._on_agent(ag)
        return True

    def disconnect(self) -> None:
        with self._lock:
            self._connected = False
            stop_evt = self._stop_evt
            stop_evt.set()
            t, self._thread = self._thread, None
        if t is not None and t is not threading.current_thread():
            t.join(timeout=0.5)

    def _emit_pkt_locked(self, pkt: Dict[str, Any]) -> None:
        cb = self._on_frame
        if cb is not None:
            # 推给事件回调（避免持锁回调死锁，由外部调用者或在放锁后触发更安全；此处入队或无锁触发）
            self._inbox.put_nowait(pkt) if not self._inbox.full() else None
        else:
            if self._inbox.full():
                try:
                    self._inbox.get_nowait()
                except queue.Empty:
                    pass
            self._inbox.put_nowait(pkt)

    def _flush_inbox(self) -> None:
        cb = self._on_frame
        if cb is None:
            return
        while True:
            try:
                pkt = self._inbox.get_nowait()
            except queue.Empty:
                break
            cb(pkt)

    def drain_packets(self) -> list[Dict[str, Any]]:
        out: list[Dict[str, Any]] = []
        while True:
            try:
                out.append(self._inbox.get_nowait())
            except queue.Empty:
                break
        return out

    def _is_vision_owned_locked(self) -> bool:
        return bool(self._agent_state and self._agent_state.get("owner") == relay.OWNER_VISION)

    def _restore_maneuver_steer_locked(self) -> None:
        if self._maneuver_saved_steer is not None:
            self._steer_ak = self._maneuver_saved_steer
            self._maneuver_saved_steer = None

    def _abort_maneuver_locked(self, *, status: int = proto.MANEUVER_ABORTED) -> None:
        was_running = self._maneuver_state == proto.MANEUVER_RUNNING
        self._restore_maneuver_steer_locked()
        self._maneuver_kind = ""
        self._maneuver_settle_ms = 0
        self._maneuver_state = status if was_running else proto.MANEUVER_IDLE

    def _zero_drive_locked(
        self,
        *,
        disarm: bool = False,
        mode: Optional[int] = None,
        relinquish_vision: bool = False,
        failsafe_reason: Optional[int] = None,
    ) -> None:
        self._cmd_throttle = self._cmd_turn = 0
        self._cmd_wheel_l = self._cmd_wheel_r = 0
        self._eff_throttle = self._eff_turn = 0
        self._pwm_l = self._pwm_r = 0.0
        self._corr_l = self._corr_r = 0.0
        self._prev_err_l = self._prev_err_r = 0.0
        self._abort_maneuver_locked(
            status=proto.MANEUVER_ABORTED if failsafe_reason is not None else proto.MANEUVER_IDLE
        )
        if disarm:
            self._armed = False
        if mode is not None:
            self._mode = mode
        if relinquish_vision and self._agent_state is not None:
            self._agent_state["owner"] = relay.OWNER_PC
            if self._agent_state.get("vision_mode") == relay.VISION_TRACK:
                self._agent_state["vision_mode"] = relay.VISION_DETECT
        if failsafe_reason is not None:
            self._failsafe = True
            self._failsafe_reason = failsafe_reason

    def _emit_telemetry_locked(self) -> None:
        obstacle = (0 < self._distance_mm < SONAR_STOP_MM) or bool(self._ir_mask)
        flags = proto.FLAG_IMU_OK if self._imu_ok else 0
        if self._armed:
            flags |= proto.FLAG_ARMED
        if obstacle:
            flags |= proto.FLAG_OBSTACLE
        if self._closed_loop:
            flags |= proto.FLAG_CLOSED_LOOP
        if self._failsafe:
            flags |= proto.FLAG_FAILSAFE

        flags2 = proto.pack_flags2(
            ackermann=self._steer_ak,
            mailbox_ovf=False,
            maneuver_state=self._maneuver_state,
        )
        odom_i16 = _clamp(int(round(self._odom_accum)), -32768, 32767)
        self._odom_accum -= odom_i16
        payload = proto.encode_telemetry_payload(
            mode=self._mode,
            flags=flags,
            flags2=flags2,
            failsafe_reason=self._failsafe_reason,
            throttle=self._eff_throttle,
            turn=self._eff_turn,
            distance_mm=self._distance_mm,
            sensor_bits=proto.pack_sensor_bits(self._ir_mask, self._line_mask),
            level=self._level,
            yaw_cdeg=int(round(wrap180(self._imu_yaw_deg) * 100.0)),
            speed_l=int(round(self._speed_l_50ms * 20.0)),
            speed_r=int(round(self._speed_r_50ms * 20.0)),
            steer_deg=self._steer_deg if (self.fw_caps & proto.CAP_STEER_SERVO) else proto.ANGLE_INVALID,
            sonar_deg=self._sonar_deg if (self.fw_caps & proto.CAP_SONAR_SERVO) else proto.ANGLE_INVALID,
            gimbal_yaw_deg=int(round(self._yaw_cur)) if (self.fw_caps & proto.CAP_GIMBAL) else proto.ANGLE_INVALID,
            gimbal_pitch_deg=int(round(self._pitch_cur)) if (self.fw_caps & proto.CAP_GIMBAL) else proto.ANGLE_INVALID,
            uptime_ms16=self._sim_ms & 0xFFFF,
            odom_delta=odom_i16,
        )
        self._emit_pkt_locked(
            {
                "type": proto.TYPE_EVT,
                "dev": proto.DEV_SYSTEM,
                "cmd": proto.CMD_EVT_TELEMETRY,
                "seq": 0,
                "payload": payload,
            }
        )

    def send_agent_cmd(self, cmd: Dict[str, Any]) -> Dict[str, Any]:
        with self._lock:
            if not self._connected or not self.with_vision or self._agent_state is None:
                raise RuntimeError("未启用 UDP 视觉仿真")
            op = str(cmd.get("op") or "").strip().lower()
            req_id = int(cmd.get("req_id", 0) or 0)
            if op == relay.OP_SET_VISION:
                vmode = str(cmd.get("vision_mode") or "").strip().lower()
                tmode = str(cmd.get("track_mode") or "").strip().lower()
                if tmode in ("gimbal", "cascade", "chassis"):
                    self._agent_state["track_mode"] = tmode
                for k in ("yaw_kp", "yaw_kd", "pitch_kp", "pitch_kd"):
                    if k in cmd and cmd[k] is not None:
                        self._agent_state[k] = float(cmd[k])
                if vmode in (relay.VISION_STREAM, relay.VISION_DETECT, relay.VISION_TRACK):
                    was_track = self._agent_state.get("vision_mode") == relay.VISION_TRACK
                    self._agent_state["vision_mode"] = vmode
                    if vmode == relay.VISION_TRACK:
                        self._agent_state["owner"] = relay.OWNER_VISION
                        self._mode = proto.MODE_OFFBOARD
                        self._armed = True
                        self._failsafe = False
                        self._failsafe_reason = proto.FAILSAFE_NONE
                        self._last_link_ms = self._sim_ms
                    elif was_track or self._agent_state.get("owner") == relay.OWNER_VISION:
                        self._agent_state["owner"] = relay.OWNER_PC
                        self._zero_drive_locked(disarm=True, mode=proto.MODE_RC)
            elif op == relay.OP_SET_OWNER:
                owner = str(cmd.get("owner") or "").strip().lower()
                if owner in (relay.OWNER_PC, relay.OWNER_VISION):
                    self._agent_state["owner"] = owner
                    if owner == relay.OWNER_PC and self._agent_state.get("vision_mode") == relay.VISION_TRACK:
                        self._agent_state["vision_mode"] = relay.VISION_DETECT
                        self._zero_drive_locked(disarm=True, mode=proto.MODE_RC)
            elif op == relay.OP_RESET_TRACKER:
                self._pitch_tgt = float(self._default_pitch)
                self._yaw_tgt = float(GIMBAL_YAW_CENTER)
            rsp = dict(self._agent_state)
            rsp["req_id"] = req_id
            rsp["ok"] = True
            self._emit_telemetry_locked()
            ag_cb = self._on_agent
        self._flush_inbox()
        if ag_cb is not None:
            ag_cb(rsp)
        return rsp

    def send(self, dev: int, cmd: int, payload: bytes = b"", *, seq: Optional[int] = None) -> int:
        with self._lock:
            if not self._connected:
                raise RuntimeError("SimCar 未连接")
            if seq is None:
                self._seq = (self._seq + 1) & 0xFF
                use_seq = self._seq
            else:
                use_seq = seq & 0xFF
            proto.encode_request(dev, cmd, use_seq, payload)
            rsp_payload = self._handle_cmd_locked(dev, cmd, payload)
            self._emit_pkt_locked(
                {
                    "type": proto.TYPE_RSP,
                    "dev": dev,
                    "cmd": cmd,
                    "seq": use_seq,
                    "payload": rsp_payload,
                }
            )
            ag = dict(self._agent_state) if self._agent_state is not None else None
            ag_cb = self._on_agent
        self._flush_inbox()
        if ag is not None and ag_cb is not None and (dev, cmd) in (
            (proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP),
            (proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP),
            (proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY),
        ):
            ag_cb(ag)
        return use_seq

    def _handle_cmd_locked(self, dev: int, cmd: int, payload: bytes) -> bytes:
        # 1. 最高优先级急停
        if (dev, cmd) in ((proto.DEV_CHASSIS, proto.CMD_CHASSIS_STOP), (proto.DEV_SYSTEM, proto.CMD_SYSTEM_STOP)):
            self._zero_drive_locked(disarm=True, relinquish_vision=True, failsafe_reason=proto.FAILSAFE_DISARMED)
            self._pitch_tgt, self._yaw_tgt = float(self._default_pitch), float(GIMBAL_YAW_CENTER)
            self._emit_telemetry_locked()
            return bytes([proto.RESULT_OK])

        # 2. SetReady(0) 安全撤防（含退出视觉追踪，不锁存 Failsafe）
        if (dev, cmd) == (proto.DEV_SYSTEM, proto.CMD_SYSTEM_SET_READY) and payload == b"\x00":
            self._zero_drive_locked(disarm=True, relinquish_vision=True)
            self._emit_telemetry_locked()
            return bytes([proto.RESULT_OK])

        # 3. 只读命令（OwnerVision 下放行；在途机动期间 PING/STATUS 刷新 Offboard 心跳，与 firmware/comm/system.go 一致）
        if (dev, cmd) == (proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING):
            if self._mode == proto.MODE_OFFBOARD and self._maneuver_state == proto.MANEUVER_RUNNING:
                self._last_link_ms = self._sim_ms
            return bytes([proto.RESULT_OK])
        if (dev, cmd) == (proto.DEV_SYSTEM, proto.CMD_SYSTEM_STATUS):
            if self._mode == proto.MODE_OFFBOARD and self._maneuver_state == proto.MANEUVER_RUNNING:
                self._last_link_ms = self._sim_ms
            flags = (
                (proto.FLAG_IMU_OK if self._imu_ok else 0)
                | (proto.FLAG_ARMED if self._armed else 0)
                | (proto.FLAG_CLOSED_LOOP if self._closed_loop else 0)
                | (proto.FLAG_FAILSAFE if self._failsafe else 0)
            )
            return struct.pack(
                ">BBBBBH",
                proto.RESULT_OK,
                self._mode,
                1 if self._armed else 0,
                self._level,
                flags,
                self.fw_caps,
            )

        # 4. OwnerVision 仲裁：拦截其余写命令
        if self._is_vision_owned_locked():
            return bytes([proto.RESULT_BUSY])

        # 5. 系统命令
        if dev == proto.DEV_SYSTEM:
            if cmd == proto.CMD_SYSTEM_SET_MODE and len(payload) == 1:
                if payload[0] > 3:
                    return bytes([proto.RESULT_BAD_PARAM])
                self._zero_drive_locked(disarm=True, mode=payload[0])
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_SYSTEM_SET_READY and len(payload) == 1:
                if self._mode != proto.MODE_OFFBOARD:
                    return bytes([proto.RESULT_NOT_ARMED])
                self._armed = True
                self._failsafe = False
                self._failsafe_reason = proto.FAILSAFE_NONE
                self._last_link_ms = self._sim_ms
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_SYSTEM_SET_TELEMETRY and len(payload) == 1:
                self._telemetry_enabled = bool(payload[0])
                return bytes([proto.RESULT_OK])
            return bytes([proto.RESULT_UNKNOWN_CMD])

        # 6. 底盘命令
        if dev == proto.DEV_CHASSIS:
            if cmd == proto.CMD_CHASSIS_DRIVE and len(payload) == 2:
                if self._mode != proto.MODE_OFFBOARD or not self._armed:
                    return bytes([proto.RESULT_NOT_ARMED])
                thr, trn = struct.unpack(">bb", payload)
                self._abort_maneuver_locked(status=proto.MANEUVER_IDLE)
                self._cmd_mode = "drive"
                self._cmd_throttle = _clamp(thr, -100, 100)
                self._cmd_turn = _clamp(trn, -100, 100)
                self._last_link_ms = self._sim_ms
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_WHEEL and len(payload) == 2:
                if self._mode != proto.MODE_OFFBOARD or not self._armed:
                    return bytes([proto.RESULT_NOT_ARMED])
                wl, wr = struct.unpack(">bb", payload)
                self._abort_maneuver_locked(status=proto.MANEUVER_IDLE)
                self._cmd_mode = "wheel"
                self._cmd_wheel_l = _clamp(wl, -100, 100)
                self._cmd_wheel_r = _clamp(wr, -100, 100)
                self._last_link_ms = self._sim_ms
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_TURN_ANGLE and len(payload) == 5:
                delta_cdeg, max_spd, timeout_ms = struct.unpack(">hBH", payload)
                if max_spd == 0 or max_spd > 100 or timeout_ms == 0:
                    return bytes([proto.RESULT_BAD_PARAM])
                self._last_link_ms = self._sim_ms
                if not (self.fw_caps & proto.CAP_IMU) or self._mode != proto.MODE_OFFBOARD:
                    return bytes([proto.RESULT_UNSUPPORTED])
                if not self._armed:
                    return bytes([proto.RESULT_NOT_ARMED])
                if not self._imu_ok:
                    return bytes([proto.RESULT_BUSY])
                if self._maneuver_saved_steer is None and self._steer_ak:
                    self._maneuver_saved_steer = True
                if self._steer_ak:
                    self._steer_ak = False
                    if self.fw_caps & proto.CAP_STEER_SERVO:
                        self._steer_deg = 90
                self._maneuver_state = proto.MANEUVER_RUNNING
                self._maneuver_kind = "turn"
                self._maneuver_start_ms = self._sim_ms
                self._maneuver_timeout_ms = _clamp(timeout_ms, 200, 15000)
                self._maneuver_max_speed = min(max_spd, 90)
                self._maneuver_settle_ms = 0
                self._turn_start_yaw = self._imu_yaw_unwrapped_deg
                self._turn_target_deg = delta_cdeg / 100.0
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_DRIVE_DIST and len(payload) == 8:
                dist_pulses, max_spd, dflags, timeout_ms = struct.unpack(">iBBH", payload)
                if max_spd == 0 or max_spd > 100 or timeout_ms == 0:
                    return bytes([proto.RESULT_BAD_PARAM])
                self._last_link_ms = self._sim_ms
                if not (self.fw_caps & proto.CAP_ENCODERS) or self._mode != proto.MODE_OFFBOARD:
                    return bytes([proto.RESULT_UNSUPPORTED])
                if not self._armed:
                    return bytes([proto.RESULT_NOT_ARMED])
                self._restore_maneuver_steer_locked()
                self._maneuver_state = proto.MANEUVER_RUNNING
                self._maneuver_kind = "dist"
                self._maneuver_start_ms = self._sim_ms
                self._maneuver_timeout_ms = _clamp(timeout_ms, 200, 15000)
                self._maneuver_max_speed = min(max_spd, 90)
                self._maneuver_settle_ms = 0
                self._dist_target_pulses = float(dist_pulses)
                self._dist_traveled_pulses = 0.0
                self._dist_hold_heading = bool(dflags & proto.DRIVE_DIST_HOLD_HEADING) and bool(self.fw_caps & proto.CAP_IMU)
                self._dist_start_yaw = self._imu_yaw_deg
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_SET_LEVEL and len(payload) == 1:
                self._level = _clamp(payload[0], 0, 90)
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_SET_CLOSED_LOOP and len(payload) == 1:
                self._closed_loop = bool(payload[0])
                self._corr_l = self._corr_r = 0.0
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_SET_MAX_PULSES and len(payload) == 4:
                ml, mr = struct.unpack(">HH", payload)
                if ml == 0 or mr == 0:
                    return bytes([proto.RESULT_BAD_PARAM])
                self._max_pulses_l, self._max_pulses_r = ml, mr
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_SET_SPEED_PID and len(payload) == 6:
                kp, ki, kd = struct.unpack(">hhh", payload)
                self._speed_kp, self._speed_ki, self._speed_kd = kp, ki, kd
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_CHASSIS_SET_STEER_STRATEGY and len(payload) == 1:
                if not (self.fw_caps & proto.CAP_STEER_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                moving = (
                    self._maneuver_state == proto.MANEUVER_RUNNING
                    or abs(self._speed_l_50ms) > 1.0
                    or abs(self._speed_r_50ms) > 1.0
                    or self._cmd_throttle != 0
                    or self._cmd_turn != 0
                    or self._cmd_wheel_l != 0
                    or self._cmd_wheel_r != 0
                )
                if self._armed and moving:
                    return bytes([proto.RESULT_BUSY])
                self._steer_ak = bool(payload[0])
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd in (proto.CMD_CHASSIS_SET_LINE_PID, proto.CMD_CHASSIS_SET_HEADING_PID) and len(payload) == 6:
                return bytes([proto.RESULT_OK])
            return bytes([proto.RESULT_UNKNOWN_CMD])

        # 7. 转向与云台
        if dev == proto.DEV_STEERING:
            if cmd == proto.CMD_STEERING_SET_GIMBAL and len(payload) == 2:
                if not (self.fw_caps & proto.CAP_GIMBAL):
                    return bytes([proto.RESULT_UNSUPPORTED])
                self._pitch_tgt = float(_clamp(payload[0], GIMBAL_PITCH_MIN, GIMBAL_PITCH_MAX))
                self._yaw_tgt = float(_clamp(payload[1], GIMBAL_YAW_MIN, GIMBAL_YAW_MAX))
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_STEERING_CENTER:
                if self.fw_caps & proto.CAP_STEER_SERVO:
                    self._steer_deg = 90
                if self.fw_caps & proto.CAP_GIMBAL:
                    self._pitch_tgt = float(self._default_pitch)
                    self._yaw_tgt = float(GIMBAL_YAW_CENTER)
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_STEERING_SET_ANGLE and len(payload) == 1:
                if not (self.fw_caps & proto.CAP_STEER_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                self._steer_deg = _clamp(payload[0], 0, 180)
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_STEERING_SET_PULSE and len(payload) == 2:
                if not (self.fw_caps & proto.CAP_STEER_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                (us,) = struct.unpack(">H", payload)
                self._steer_deg = _clamp(int(round((us - 500) * 180.0 / 2000.0)), 0, 180)
                return bytes([proto.RESULT_OK])
            return bytes([proto.RESULT_UNKNOWN_CMD])

        # 8. 声呐舵机 & IMU
        if dev == proto.DEV_SONAR:
            if cmd == proto.CMD_SONAR_SET_SERVO and len(payload) == 1:
                if not (self.fw_caps & proto.CAP_SONAR_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                self._sonar_deg = _clamp(payload[0], 0, 180)
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])
            if cmd == proto.CMD_SONAR_SET_PULSE and len(payload) == 2:
                if not (self.fw_caps & proto.CAP_SONAR_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                (us,) = struct.unpack(">H", payload)
                self._sonar_deg = _clamp(int(round((us - 500) * 180.0 / 2000.0)), 0, 180)
                return bytes([proto.RESULT_OK])
            return bytes([proto.RESULT_UNKNOWN_CMD])

        if dev == proto.DEV_IMU and cmd == proto.CMD_IMU_RESET_YAW:
            if not (self.fw_caps & proto.CAP_IMU):
                return bytes([proto.RESULT_UNSUPPORTED])
            self._imu_yaw_deg = 0.0
            self._imu_yaw_unwrapped_deg = 0.0
            self._emit_telemetry_locked()
            return bytes([proto.RESULT_OK])

        return bytes([proto.RESULT_UNKNOWN_CMD])

    def _mix_drive_locked(self, throttle: int, turn: int) -> Tuple[int, int]:
        """对齐 firmware/control/kinematics.go：阿克曼几何内轮比 inner = t*(1 - 0.45*|u|) 与差速混控。"""
        if self._steer_ak and (self.fw_caps & proto.CAP_STEER_SERVO):
            # 前轮舵机：turn > 0 右转 -> 舵机角减小，turn < 0 左转 -> 舵机角增大
            self._steer_deg = _clamp(int(round(90.0 - turn * 0.30)), 60, 120)
            if throttle == 0:
                return 0, 0
            u = abs(turn) / 100.0
            inner = int(round(throttle * (1.0 - 0.45 * u)))
            if turn > 0:
                return throttle, inner
            if turn < 0:
                return inner, throttle
            return throttle, throttle
        return _clamp(throttle + turn, -100, 100), _clamp(throttle - turn, -100, 100)

    def _step_maneuver_10ms_locked(self) -> Tuple[int, int, bool]:
        """100Hz 本地闭环机动原语推进（返回 target_l, target_r, brake）。"""
        if self._maneuver_state != proto.MANEUVER_RUNNING:
            return 0, 0, False

        if self._sim_ms - self._maneuver_start_ms >= self._maneuver_timeout_ms:
            self._abort_maneuver_locked(status=proto.MANEUVER_ABORTED)
            return 0, 0, True

        if self._maneuver_kind == "turn":
            if not self._imu_ok:
                self._abort_maneuver_locked(status=proto.MANEUVER_ABORTED)
                return 0, 0, True
            # 累计相对偏航（连续积分角，CCW 为正，±180° 边界零跳变，对齐 firmware/control/maneuver.go）
            cur_ccw = self._imu_yaw_unwrapped_deg - self._turn_start_yaw
            rem = self._turn_target_deg - cur_ccw
            if abs(rem) <= 1.5:
                self._maneuver_settle_ms += 10
                if self._maneuver_settle_ms >= 100:
                    self._restore_maneuver_steer_locked()
                    self._maneuver_kind = ""
                    self._maneuver_state = proto.MANEUVER_DONE
                    self._last_link_ms = self._sim_ms
                return 0, 0, True
            self._maneuver_settle_ms = 0
            min_spd = min(18, self._maneuver_max_speed)
            if abs(rem) >= 30.0:
                mag = self._maneuver_max_speed
            else:
                mag = int(round(min_spd + (self._maneuver_max_speed - min_spd) * (abs(rem) / 30.0)))
            # CCW rem > 0 左转 -> turn < 0 (left < 0, right > 0)
            turn_cmd = -mag if rem > 0 else mag
            self._eff_throttle = 0
            self._eff_turn = turn_cmd
            return _clamp(turn_cmd, -100, 100), _clamp(-turn_cmd, -100, 100), False

        if self._maneuver_kind == "dist":
            obstacle = (0 < self._distance_mm < SONAR_STOP_MM) or bool(self._ir_mask)
            if self._dist_target_pulses > 0 and obstacle:
                self._abort_maneuver_locked(status=proto.MANEUVER_ABORTED)
                return 0, 0, True
            rem = self._dist_target_pulses - self._dist_traveled_pulses
            tol = max(15.0, 0.05 * (self._max_pulses_l + self._max_pulses_r) * 0.5)
            reached = (self._dist_target_pulses > 0 and rem <= tol) or (self._dist_target_pulses < 0 and rem >= -tol)
            if reached:
                self._maneuver_settle_ms += 10
                if self._maneuver_settle_ms >= 100:
                    self._maneuver_kind = ""
                    self._maneuver_state = proto.MANEUVER_DONE
                    self._last_link_ms = self._sim_ms
                return 0, 0, True
            self._maneuver_settle_ms = 0
            decel = max(200.0, float(self._max_pulses_l + self._max_pulses_r))
            min_spd = min(16, self._maneuver_max_speed)
            mag = self._maneuver_max_speed if abs(rem) >= decel else int(round(min_spd + (self._maneuver_max_speed - min_spd) * abs(rem) / decel))
            thr = mag if self._dist_target_pulses > 0 else -mag
            trn = 0
            if self._dist_hold_heading and self._imu_ok:
                err_deg = wrap180(self._imu_yaw_deg - self._dist_start_yaw)
                if abs(err_deg) > 1.5:
                    trn = _clamp(int(round(err_deg * 1.2)), -15, 15)
            self._eff_throttle = thr
            self._eff_turn = trn
            tl, tr = self._mix_drive_locked(thr, trn)
            return tl, tr, False

        return 0, 0, False

    def _step_speed_50ms_locked(self, tgt_l: int, tgt_r: int, brake: bool) -> None:
        """50ms 速度环（归一化 ‰ 误差前馈+PI+SlewLimit）+ 一阶直流电机响应。"""
        dt = 0.05
        alpha = math.exp(-dt / self._plant_tau_s)

        if brake or not self._armed or self._failsafe:
            self._pwm_l = self._pwm_r = 0.0
            self._corr_l = self._corr_r = 0.0
            self._prev_err_l = self._prev_err_r = 0.0
            # 短路制动衰减更快
            decay = 0.35 if brake else alpha
            self._speed_l_50ms *= decay
            self._speed_r_50ms *= decay
            if abs(self._speed_l_50ms) < 0.5:
                self._speed_l_50ms = 0.0
            if abs(self._speed_r_50ms) < 0.5:
                self._speed_r_50ms = 0.0
            return

        def _update_wheel(target: int, prev_pwm: float, actual: float, max_p: int, corr: float, prev_e: float) -> Tuple[float, float, float]:
            if self._closed_loop:
                sp = target * max_p / 100.0
                # 千分比 ‰ 归一化误差（与 firmware/control/speed.go 一致）
                err_permille = (sp - actual) * 1000.0 / max(1, max_p)
                d_err = err_permille - prev_e
                p_term = (self._speed_kp * err_permille) / 10000.0
                i_inc = (self._speed_ki * err_permille) / 10000.0
                d_term = (self._speed_kd * d_err) / 10000.0
                max_a = min(100.0, prev_pwm + self._slew_limit)
                min_a = max(-100.0, prev_pwm - self._slew_limit)
                tentative = target + corr + p_term + i_inc + d_term
                if (tentative > max_a and i_inc > 0) or (tentative < min_a and i_inc < 0):
                    i_inc = 0.0
                corr = max(-100.0 - target, min(100.0 - target, corr + i_inc))
                out = max(-100.0, min(100.0, target + p_term + corr + d_term))
                prev_e = err_permille
            else:
                out = float(_clamp(target, -100, 100))
                corr = 0.0
                prev_e = 0.0

            # 50ms SlewLimit 斜坡限幅
            if out > prev_pwm + self._slew_limit:
                out = prev_pwm + self._slew_limit
            elif out < prev_pwm - self._slew_limit:
                out = prev_pwm - self._slew_limit
            if 0.0 < out < 5.0:
                out = 5.0
            elif -5.0 < out < 0.0:
                out = -5.0
            return out, corr, prev_e

        self._pwm_l, self._corr_l, self._prev_err_l = _update_wheel(
            tgt_l, self._pwm_l, self._speed_l_50ms, self._max_pulses_l, self._corr_l, self._prev_err_l
        )
        self._pwm_r, self._corr_r, self._prev_err_r = _update_wheel(
            tgt_r, self._pwm_r, self._speed_r_50ms, self._max_pulses_r, self._corr_r, self._prev_err_r
        )
        u_l = 0.0 if abs(self._pwm_l) < 4.0 else self._pwm_l
        u_r = 0.0 if abs(self._pwm_r) < 4.0 else self._pwm_r
        self._speed_l_50ms = alpha * self._speed_l_50ms + (1.0 - alpha) * (u_l / 100.0) * self._plant_max_l
        self._speed_r_50ms = alpha * self._speed_r_50ms + (1.0 - alpha) * (u_r / 100.0) * self._plant_max_r

    def step(self, dt_ms: int = 10, *, emit_telemetry: Optional[bool] = None) -> None:
        """推进物理仿真（默认 10ms = 100Hz STM32 主循环拍；可由单元测试直接同步推进）。"""
        steps = max(1, int(round(dt_ms / 10.0)))
        with self._lock:
            if not self._connected:
                return
            for _ in range(steps):
                self._sim_ms += 10
                self._tick_count += 1

                # 500ms Offboard 链路看门狗（仅常规驾驶态；本地闭环机动与视觉追踪有内部看门狗）
                if (
                    self._mode == proto.MODE_OFFBOARD
                    and self._armed
                    and not self._is_vision_owned_locked()
                    and self._maneuver_state != proto.MANEUVER_RUNNING
                    and self._last_link_ms > 0
                    and (self._sim_ms - self._last_link_ms) > 500
                ):
                    self._zero_drive_locked(disarm=True, mode=proto.MODE_RC, failsafe_reason=proto.FAILSAFE_LINK_LOST)

                # 云台 200°/s 斜坡（2°/10ms）
                for attr_cur, attr_tgt in (("_pitch_cur", "_pitch_tgt"), ("_yaw_cur", "_yaw_tgt")):
                    cur = getattr(self, attr_cur)
                    tgt = getattr(self, attr_tgt)
                    diff = tgt - cur
                    if abs(diff) <= 2.0:
                        setattr(self, attr_cur, tgt)
                    else:
                        setattr(self, attr_cur, cur + (2.0 if diff > 0 else -2.0))

                # 100Hz 目标轮速解算
                brake = False
                tgt_l = tgt_r = 0
                if self._armed and not self._failsafe and self._mode == proto.MODE_OFFBOARD:
                    if self._maneuver_state == proto.MANEUVER_RUNNING:
                        tgt_l, tgt_r, brake = self._step_maneuver_10ms_locked()
                    elif self._cmd_mode == "wheel":
                        wl, wr = self._cmd_wheel_l, self._cmd_wheel_r
                        obstacle = (0 < self._distance_mm < SONAR_STOP_MM) or bool(self._ir_mask)
                        if obstacle and (wl + wr) > 0:
                            wl = wr = 0
                        tgt_l, tgt_r = wl, wr
                        self._eff_throttle = _clamp((wl + wr) // 2, -100, 100)
                        self._eff_turn = _clamp((wl - wr) // 2, -100, 100)
                    else:
                        thr, trn = self._cmd_throttle, self._cmd_turn
                        obstacle = (0 < self._distance_mm < SONAR_STOP_MM) or bool(self._ir_mask)
                        if obstacle and thr > 0:
                            thr = 0
                        self._eff_throttle, self._eff_turn = thr, trn
                        tgt_l, tgt_r = self._mix_drive_locked(thr, trn)
                else:
                    self._eff_throttle = self._eff_turn = 0

                # 每 50ms（5 拍）执行速度环与编码器物理更新
                if self._tick_count % 5 == 0:
                    self._step_speed_50ms_locked(tgt_l, tgt_r, brake)

                # 10ms 里程与偏航角积分（统一右手系：CCW 左转为正，即 speed_r > speed_l -> yaw 递增）
                dp_l = self._speed_l_50ms * 0.2
                dp_r = self._speed_r_50ms * 0.2
                dp_avg = 0.5 * (dp_l + dp_r)
                self._odom_accum += dp_avg
                if self._maneuver_state == proto.MANEUVER_RUNNING and self._maneuver_kind == "dist":
                    self._dist_traveled_pulses += dp_avg

                # 差速角速度：满差速 (R=+max, L=-max) 约 180°/s -> CCW 为正
                diff_norm = (self._speed_r_50ms / max(1.0, self._plant_max_r)) - (self._speed_l_50ms / max(1.0, self._plant_max_l))
                dyaw = diff_norm * 90.0 * 0.01
                self._imu_yaw_unwrapped_deg += dyaw
                self._imu_yaw_deg = wrap180(self._imu_yaw_deg + dyaw)

                should_emit = self._telemetry_enabled and (
                    (self._tick_count % 10 == 0) if emit_telemetry is None else bool(emit_telemetry)
                )
                if should_emit:
                    self._emit_telemetry_locked()
        self._flush_inbox()

    def _sim_loop(self, stop_evt: threading.Event) -> None:
        while not stop_evt.is_set():
            self.step(10)
            if self._sleep is not None:
                self._sleep(self._tick_s)
            else:
                stop_evt.wait(self._tick_s)
