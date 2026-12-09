"""host/desktop/demo_sim.py — 地面站离线 Demo 物理仿真器（从 GroundStation 剥离）。"""

from __future__ import annotations

import math
import time
from typing import Tuple


class DemoSimulator:
    """无串口时驱动地面站示波器与态势图的一阶差速底盘 + 超声/循迹仿真模型。"""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.mode_id: int = 0
        self.armed: bool = False
        self.failsafe: bool = False
        self.yaw: float = 0.0
        self.sl: float = 0.0
        self.sr: float = 0.0
        self.last_drive: float = 0.0

    def set_mode(self, mode: int) -> None:
        self.mode_id = mode
        self.armed = False
        self.last_drive = time.monotonic()

    def set_ready(self, armed: bool) -> None:
        self.armed = bool(armed)
        if self.armed:
            self.failsafe = False
            self.last_drive = time.monotonic()

    def touch_drive(self) -> None:
        self.last_drive = time.monotonic()

    def emergency_stop(self) -> None:
        self.armed = False
        self.failsafe = True

    def reset_yaw(self) -> None:
        self.yaw = 0.0

    def step(
        self,
        now: float,
        t: float,
        dt: float,
        *,
        wheel_mode: bool,
        cmd_throttle: int,
        cmd_turn: int,
        cmd_wheel_l: int,
        cmd_wheel_r: int,
        max_pulses_l: int,
        max_pulses_r: int,
    ) -> Tuple[dict, bool]:
        """推进一步物理仿真；返回 (telemetry_kwargs, link_timed_out)。"""
        timed_out = False
        if self.mode_id == 3 and self.armed and (now - self.last_drive > 0.55):
            self.armed = False
            self.failsafe = True
            self.mode_id = 0
            timed_out = True

        if self.armed and not self.failsafe:
            if wheel_mode:
                tl, tr = float(cmd_wheel_l), float(cmd_wheel_r)
            else:
                l = cmd_throttle + cmd_turn
                r = cmd_throttle - cmd_turn
                pk = max(abs(l), abs(r), 100)
                tl, tr = l * 100.0 / pk, r * 100.0 / pk
        else:
            tl, tr = 0.0, 0.0

        # 一阶电机响应近似 (counts/s)
        max_cps_l = max_pulses_l * 20.0
        max_cps_r = max_pulses_r * 20.0
        alpha = min(1.0, dt / 0.18)
        self.sl += alpha * (tl / 100.0 * max_cps_l - self.sl)
        self.sr += alpha * (tr / 100.0 * max_cps_r - self.sr)
        self.yaw = (self.yaw + (self.sl - self.sr) * 0.008 * dt) % 360.0
        if self.yaw > 180.0:
            self.yaw -= 360.0

        # 模拟超声障碍物距离 & 5 路循迹扫描
        dist_mm = int(max(180, min(2200, 950 + 700 * math.sin(t * 0.45))))
        line_idx = int((math.sin(t * 0.8) + 1.0) * 2.49)
        line_mask = (1 << line_idx) & 0x1F
        ir_mask = 0x01 if dist_mm < 320 else 0

        flags = 0
        if self.armed:
            flags |= 0x01
        flags |= 0x02  # PS2 OK
        if self.mode_id == 2 and dist_mm < 350:
            flags |= 0x04  # Avoiding
        if dist_mm < 350:
            flags |= 0x08  # Obstacle
        flags |= 0x10  # IMU OK
        if line_mask:
            flags |= 0x20
        if self.mode_id == 3:
            flags |= 0x40
        if self.failsafe:
            flags |= 0x80

        return (
            {
                "ts": t,
                "mode": self.mode_id,
                "flags": flags,
                "throttle": cmd_throttle if self.armed else 0,
                "turn": cmd_turn if self.armed else 0,
                "distance_mm": dist_mm,
                "ir_mask": ir_mask,
                "line_mask": line_mask,
                "yaw_deg": self.yaw,
                "speed_l": int(round(self.sl)),
                "speed_r": int(round(self.sr)),
            },
            timed_out,
        )
