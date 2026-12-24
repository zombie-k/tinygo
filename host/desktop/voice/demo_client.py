"""host/desktop/voice/demo_client.py — 隔离的 --demo 离线仿真客户端（零侵入 GroundStation）。

实现与 SerialClient 完全一致的鸭子类型接口，供 voice_cli.py --demo、dashboard_qt.py --demo 与离线单测使用：
  - 10Hz 合法 24B EVT_TELEMETRY 遥测帧
  - 7B System.GetStatus（支持 akeman 0x01FF / arcade 0x01FE 两种能力掩码）
  - 500ms Offboard 链路看门狗、200°/s 云台斜坡、350mm 前向防撞门控
  - 可选 UDP 树莓派视觉三态（stream / detect / track）与 OwnerVision 仲裁
"""

from __future__ import annotations

import queue
import struct
import threading
import time
from typing import Dict, Optional, Tuple

try:
    import protocol as proto
    from client import FrameEvent
except ImportError:
    from .. import protocol as proto
    from ..client import FrameEvent

from .schema import (
    GIMBAL_PITCH_CENTER_AKEMAN,
    GIMBAL_PITCH_CENTER_ARCADE,
    GIMBAL_PITCH_MAX,
    GIMBAL_PITCH_MIN,
    GIMBAL_YAW_CENTER,
    GIMBAL_YAW_MAX,
    GIMBAL_YAW_MIN,
)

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


def _clamp(v: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(v)))


def _wrap180(deg: float) -> float:
    d = (float(deg) + 180.0) % 360.0 - 180.0
    return 180.0 if d <= -180.0 else d


class DemoCarClient:
    """轻量离线小车仿真器：替代 GroundStation.client，不向 ground_station.py 注入任何仿真分支。"""

    def __init__(self, *, car: str = "akeman", with_vision: bool = True, yaw_left_sign: int = -1) -> None:
        car_norm = str(car or "akeman").strip().lower()
        if car_norm not in ("akeman", "arcade"):
            car_norm = "akeman"
        self.car = car_norm
        self.with_vision = bool(with_vision)
        self.yaw_left_sign = 1 if int(yaw_left_sign) >= 0 else -1
        self.fw_caps = AKEMAN_CAPS if car_norm == "akeman" else ARCADE_CAPS
        self._default_pitch = GIMBAL_PITCH_CENTER_AKEMAN if car_norm == "akeman" else GIMBAL_PITCH_CENTER_ARCADE

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._connected = False
        self._seq = 0
        self.port = f"demo://{car_norm}"
        self.baud = 115200
        self.tx_count = 0
        self.rx_count = 0
        self.error_count = 0
        self.events: "queue.Queue[FrameEvent]" = queue.Queue(maxsize=1024)

        # 仿真物理状态
        self._mode = proto.MODE_RC
        self._armed = False
        self._failsafe = False
        self._failsafe_reason = proto.FAILSAFE_NONE
        self._throttle = 0
        self._turn = 0
        self._pwm_l = 0
        self._pwm_r = 0
        self._speed_l = 0
        self._speed_r = 0
        self._level = 40
        self._closed_loop = True
        self._steer_ak = car_norm == "akeman"
        self._steer_angle = 90
        self._pitch_cur = float(self._default_pitch)
        self._pitch_tgt = float(self._default_pitch)
        self._yaw_cur = float(GIMBAL_YAW_CENTER)
        self._yaw_tgt = float(GIMBAL_YAW_CENTER)
        self._sonar_angle = 90
        self._distance_mm = 1200
        self._imu_ok = True
        self._imu_yaw_deg = 0.0
        self._telemetry_enabled = True
        self._last_link_mono = 0.0

        self._agent_state: Optional[Dict] = (
            {
                "ok": True,
                "owner": "pc",
                "has_vision": True,
                "has_detector": True,
                "vision_mode": "detect",
                "track_mode": "cascade",
                "yaw_kp": 60.0,
                "yaw_kd": 10.0,
                "pitch_kp": 40.0,
                "pitch_kd": 8.0,
            }
            if self.with_vision
            else None
        )

    # ------------------------------------------------------------------ 外部测试辅助
    def set_obstacle_distance(self, mm: int) -> None:
        """注入超声波障碍距离（<350mm 触发 Offboard 前向防撞门控与 obstacle 标志）。"""
        with self._lock:
            self._distance_mm = _clamp(mm, 20, 0xFFFF)

    def set_imu_state(self, *, ok: Optional[bool] = None, yaw_deg: Optional[float] = None) -> None:
        """测试辅助：设置仿真 IMU 健康标志或偏航初始角（自动规约到 ±180°）。"""
        with self._lock:
            if ok is not None:
                self._imu_ok = bool(ok)
            if yaw_deg is not None:
                self._imu_yaw_deg = _wrap180(yaw_deg)
            if self._connected:
                self._emit_telemetry_locked()

    # ------------------------------------------------------------------ SerialClient 鸭子接口
    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def is_udp(self) -> bool:
        with self._lock:
            return self._connected and self.with_vision

    def latest_media(self) -> Tuple[int, Optional[Dict], bytes]:
        return 0, None, b""

    def latest_agent_state(self) -> Optional[Dict]:
        with self._lock:
            return dict(self._agent_state) if (self._connected and self._agent_state is not None) else None

    def stats(self) -> Tuple[int, int, int]:
        with self._lock:
            return self.tx_count, self.rx_count, self.error_count

    def _put_event(self, ev: FrameEvent) -> None:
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

    def _emit_rsp(self, dev: int, cmd: int, seq: int, payload: bytes) -> None:
        with self._lock:
            self.rx_count += 1
        pkt = {"type": proto.TYPE_RSP, "dev": dev, "cmd": cmd, "seq": seq, "payload": payload}
        self._put_event(FrameEvent("rx", pkt, time.time()))

    def _emit_telemetry_locked(self) -> None:
        obstacle = self._distance_mm < 350
        flags = proto.FLAG_IMU_OK if self._imu_ok else 0
        if self._armed:
            flags |= proto.FLAG_ARMED
        if obstacle:
            flags |= proto.FLAG_OBSTACLE
        if self._mode == proto.MODE_OFFBOARD and self._armed:
            flags |= proto.FLAG_LINK
        if self._failsafe:
            flags |= proto.FLAG_FAILSAFE

        flags2 = proto.FLAG2_HAS_GIMBAL_YAW
        if self._closed_loop:
            flags2 |= proto.FLAG2_CLOSED_LOOP
        if self._steer_ak:
            flags2 |= proto.FLAG2_STEER_ACKERMANN

        payload = proto.encode_telemetry_payload(
            self._mode,
            flags,
            _clamp(self._throttle, -100, 100),
            _clamp(self._turn, -100, 100),
            self._distance_mm,
            0,
            0,
            int(round(_wrap180(self._imu_yaw_deg) * 100.0)),
            self._speed_l,
            self._speed_r,
            failsafe_reason=self._failsafe_reason,
            level=self._level,
            flags2=flags2,
            pwm_l=self._pwm_l,
            pwm_r=self._pwm_r,
            pitch_deg=int(round(self._pitch_cur)),
            yaw_deg=int(round(self._yaw_cur)),
            sonar_deg=self._sonar_angle,
        )
        self.rx_count += 1
        pkt = {
            "type": proto.TYPE_EVT,
            "dev": proto.DEV_SYSTEM,
            "cmd": proto.EVT_TELEMETRY,
            "seq": 0,
            "payload": payload,
        }
        self._put_event(FrameEvent("rx", pkt, time.time()))

    def connect(self, port: str = "", baud: int = 115200) -> None:
        self.disconnect()
        with self._lock:
            self._connected = True
            self.port = port or f"demo://{self.car}"
            self.baud = baud
            self._stop = threading.Event()
            stop_evt = self._stop
            self._emit_telemetry_locked()
            t = threading.Thread(target=self._sim_loop, args=(stop_evt,), daemon=True, name="demo-car-sim")
            self._thread = t
        t.start()

    def disconnect(self) -> None:
        with self._lock:
            self._connected = False
            stop_evt = self._stop
            stop_evt.set()
            t, self._thread = self._thread, None
        if t is not None and t is not threading.current_thread():
            t.join(timeout=0.5)

    def drain(self, max_events: int = 200) -> list[FrameEvent]:
        out: list[FrameEvent] = []
        for _ in range(max_events):
            try:
                out.append(self.events.get_nowait())
            except queue.Empty:
                break
        return out

    def _is_vision_owned_locked(self) -> bool:
        return bool(self._agent_state and self._agent_state.get("owner") == "vision")

    def send_agent_cmd(self, cmd: Dict) -> None:
        with self._lock:
            if not self._connected or not self.with_vision or self._agent_state is None:
                raise RuntimeError("未启用 UDP 视觉仿真")
            op = str(cmd.get("op") or "").strip().lower()
            if op == "set_vision":
                vmode = str(cmd.get("vision_mode") or "").strip().lower()
                tmode = str(cmd.get("track_mode") or "").strip().lower()
                if tmode in ("gimbal", "cascade", "chassis"):
                    self._agent_state["track_mode"] = tmode
                for k in ("yaw_kp", "yaw_kd", "pitch_kp", "pitch_kd"):
                    if k in cmd:
                        self._agent_state[k] = float(cmd[k])
                if vmode in ("stream", "detect", "track"):
                    was_track = self._agent_state.get("vision_mode") == "track"
                    self._agent_state["vision_mode"] = vmode
                    if vmode == "track":
                        self._agent_state["owner"] = "vision"
                        self._mode = proto.MODE_OFFBOARD
                        self._armed = True
                        self._failsafe = False
                        self._failsafe_reason = proto.FAILSAFE_NONE
                        self._last_link_mono = time.monotonic()
                    elif was_track or self._agent_state.get("owner") == "vision":
                        # 对齐 edge/agent/hub.go 退权三帧：Drive(0,0) -> Arm(0) -> Mode(RC)
                        self._agent_state["owner"] = "pc"
                        self._throttle = 0
                        self._turn = 0
                        self._pwm_l = 0
                        self._pwm_r = 0
                        self._armed = False
                        self._mode = proto.MODE_RC
            elif op == "set_owner":
                owner = str(cmd.get("owner") or "").strip().lower()
                if owner in ("pc", "vision"):
                    self._agent_state["owner"] = owner
                    if owner == "pc" and self._agent_state.get("vision_mode") == "track":
                        self._agent_state["vision_mode"] = "detect"
                        self._throttle = 0
                        self._turn = 0
                        self._pwm_l = 0
                        self._pwm_r = 0
                        self._armed = False
                        self._mode = proto.MODE_RC
            elif op == "reset_tracker":
                self._pitch_tgt = float(self._default_pitch)
                self._yaw_tgt = float(GIMBAL_YAW_CENTER)
            self._emit_telemetry_locked()

    def send(self, dev: int, cmd: int, payload: bytes = b"") -> int:
        with self._lock:
            if not self._connected:
                raise RuntimeError("DemoCarClient 未连接")
            self._seq = (self._seq + 1) & 0xFF
            seq = self._seq
            self.tx_count += 1
            frame = proto.encode_request(dev, cmd, seq, payload)
        self._put_event(
            FrameEvent("tx", {"type": proto.TYPE_REQ, "dev": dev, "cmd": cmd, "seq": seq, "payload": bytes(payload)}, time.time(), frame)
        )
        rsp_payload = self._handle_cmd(dev, cmd, payload)
        self._emit_rsp(dev, cmd, seq, rsp_payload)
        return seq

    def _handle_cmd(self, dev: int, cmd: int, payload: bytes) -> bytes:
        with self._lock:
            # 1. 最高优先级：急停（任何状态含 OwnerVision 立即生效并锁存 Failsafe）
            if (dev == proto.DEV_CHASSIS and cmd == proto.CMD_CHASSIS_STOP) or (
                dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_STOP
            ):
                if self._agent_state is not None:
                    self._agent_state["owner"] = "pc"
                    if self._agent_state.get("vision_mode") == "track":
                        self._agent_state["vision_mode"] = "detect"
                self._throttle = 0
                self._turn = 0
                self._pwm_l = 0
                self._pwm_r = 0
                self._armed = False
                self._failsafe = True
                self._failsafe_reason = proto.FAILSAFE_DISARMED
                self._pitch_tgt = float(self._default_pitch)
                self._yaw_tgt = float(GIMBAL_YAW_CENTER)
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            # 2. 次高优先级：SetReady(0) 撤防（含 OwnerVision 原子退权且不锁存 Failsafe）
            if dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_SET_READY and len(payload) == 1 and payload[0] == 0:
                if self._agent_state is not None:
                    self._agent_state["owner"] = "pc"
                    if self._agent_state.get("vision_mode") == "track":
                        self._agent_state["vision_mode"] = "detect"
                self._throttle = 0
                self._turn = 0
                self._pwm_l = 0
                self._pwm_r = 0
                self._armed = False
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            # 3. 只读命令（OwnerVision 下放行）
            if dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_PING:
                return bytes([proto.RESULT_OK])
            if dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_STATUS:
                flags = (proto.FLAG_IMU_OK if self._imu_ok else 0) | (proto.FLAG_ARMED if self._armed else 0) | (proto.FLAG_FAILSAFE if self._failsafe else 0)
                return bytes([
                    proto.RESULT_OK,
                    self._mode,
                    1 if self._armed else 0,
                    self._level,
                    flags,
                    (self.fw_caps >> 8) & 0xFF,
                    self.fw_caps & 0xFF,
                ])

            # 4. OwnerVision 仲裁：拦截所有其他写命令并返回 RESULT_BUSY
            if self._is_vision_owned_locked():
                return bytes([proto.RESULT_BUSY])

            # 5. 普通控制与外设命令
            if dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_SET_MODE and len(payload) == 1:
                m = payload[0]
                if m > 3:
                    return bytes([proto.RESULT_BAD_PARAM])
                self._mode = m
                self._armed = False
                self._throttle = 0
                self._turn = 0
                self._pwm_l = 0
                self._pwm_r = 0
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_SET_READY and len(payload) == 1:
                if self._mode != proto.MODE_OFFBOARD:
                    return bytes([proto.RESULT_NOT_ARMED])
                self._armed = True
                self._failsafe = False
                self._failsafe_reason = proto.FAILSAFE_NONE
                self._last_link_mono = time.monotonic()
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_SYSTEM and cmd == proto.CMD_SYSTEM_SET_TELEMETRY and len(payload) == 1:
                self._telemetry_enabled = bool(payload[0])
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_CHASSIS and cmd == proto.CMD_CHASSIS_DRIVE and len(payload) == 2:
                if self._mode != proto.MODE_OFFBOARD or not self._armed:
                    return bytes([proto.RESULT_NOT_ARMED])
                thr, trn = struct.unpack(">bb", payload)
                # 对齐固件 OffboardObstacleGate：350mm 内禁前进，倒车/原地转放行
                if self._distance_mm < 350 and thr > 0:
                    thr = 0
                self._throttle = _clamp(thr, -100, 100)
                self._turn = _clamp(trn, -100, 100)
                self._pwm_l = _clamp(self._throttle + self._turn, -100, 100)
                self._pwm_r = _clamp(self._throttle - self._turn, -100, 100)
                self._last_link_mono = time.monotonic()
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_CHASSIS and cmd == proto.CMD_CHASSIS_WHEEL and len(payload) == 2:
                if self._mode != proto.MODE_OFFBOARD or not self._armed:
                    return bytes([proto.RESULT_NOT_ARMED])
                wl, wr = struct.unpack(">bb", payload)
                if self._distance_mm < 350 and (wl + wr) > 0:
                    wl, wr = 0, 0
                self._pwm_l = _clamp(wl, -100, 100)
                self._pwm_r = _clamp(wr, -100, 100)
                self._throttle = _clamp((self._pwm_l + self._pwm_r) // 2, -100, 100)
                self._turn = _clamp((self._pwm_l - self._pwm_r) // 2, -100, 100)
                self._last_link_mono = time.monotonic()
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_CHASSIS and cmd == proto.CMD_CHASSIS_SET_LEVEL and len(payload) == 1:
                self._level = _clamp(payload[0], 0, 90)
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_CHASSIS and cmd == proto.CMD_CHASSIS_SET_STEER and len(payload) == 1:
                if not (self.fw_caps & proto.CAP_STEER_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                if self._armed and (self._pwm_l != 0 or self._pwm_r != 0 or self._throttle != 0 or self._turn != 0):
                    return bytes([proto.RESULT_BUSY])
                self._steer_ak = bool(payload[0])
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_STEERING and cmd == proto.CMD_STEERING_GIMBAL and len(payload) == 2:
                self._pitch_tgt = float(_clamp(payload[0], GIMBAL_PITCH_MIN, GIMBAL_PITCH_MAX))
                self._yaw_tgt = float(_clamp(payload[1], GIMBAL_YAW_MIN, GIMBAL_YAW_MAX))
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_STEERING and cmd == proto.CMD_STEERING_CENTER:
                if not (self.fw_caps & proto.CAP_STEER_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                self._steer_angle = 90
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_STEERING and cmd == proto.CMD_STEERING_ANGLE and len(payload) == 1:
                if not (self.fw_caps & proto.CAP_STEER_SERVO):
                    return bytes([proto.RESULT_UNSUPPORTED])
                self._steer_angle = _clamp(payload[0], 0, 180)
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_SONAR and cmd == proto.CMD_SONAR_SET_SERVO and len(payload) == 1:
                self._sonar_angle = _clamp(payload[0], 0, 180)
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            if dev == proto.DEV_IMU and cmd == proto.CMD_IMU_RESET_YAW:
                self._imu_yaw_deg = 0.0
                self._emit_telemetry_locked()
                return bytes([proto.RESULT_OK])

            return bytes([proto.RESULT_OK])

    def _sim_loop(self, stop_evt: threading.Event) -> None:
        dt = 0.05
        tick = 0
        max_step_deg = 200.0 * dt  # 200°/s 云台斜坡
        while not stop_evt.is_set():
            now = time.monotonic()
            with self._lock:
                # 500ms Offboard 链路看门狗（仅 PC 驾驶态生效；视觉追踪由模拟树莓派续期）
                if (
                    self._mode == proto.MODE_OFFBOARD
                    and self._armed
                    and not self._is_vision_owned_locked()
                    and self._last_link_mono > 0
                    and (now - self._last_link_mono) > 0.5
                ):
                    self._armed = False
                    self._mode = proto.MODE_RC
                    self._throttle = 0
                    self._turn = 0
                    self._pwm_l = 0
                    self._pwm_r = 0
                    self._failsafe = True
                    self._failsafe_reason = proto.FAILSAFE_LINK_LOST

                # 云台 200°/s 斜坡追踪
                for attr_cur, attr_tgt in (("_pitch_cur", "_pitch_tgt"), ("_yaw_cur", "_yaw_tgt")):
                    cur = getattr(self, attr_cur)
                    tgt = getattr(self, attr_tgt)
                    diff = tgt - cur
                    if abs(diff) <= max_step_deg:
                        setattr(self, attr_cur, tgt)
                    else:
                        setattr(self, attr_cur, cur + (max_step_deg if diff > 0 else -max_step_deg))

                # 轮速与偏航积分（左转 turn<0 时按 yaw_left_sign 积分，并与固件 WrapYawCenti 对齐 ±180°）
                if self._armed and not self._failsafe:
                    self._speed_l = int(self._pwm_l * 3.5)
                    self._speed_r = int(self._pwm_r * 3.5)
                    self._imu_yaw_deg = _wrap180(
                        self._imu_yaw_deg - self.yaw_left_sign * (self._turn / 100.0) * 90.0 * dt
                    )
                else:
                    self._speed_l = 0
                    self._speed_r = 0

                tick += 1
                if self._telemetry_enabled and (tick % 2 == 0):
                    self._emit_telemetry_locked()
            stop_evt.wait(dt)
