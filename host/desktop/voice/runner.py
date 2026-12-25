"""host/desktop/voice/runner.py — 纯宏步骤编排执行器（定角/定距直调 STM32 100Hz 闭环原语）。

线程与依赖约定：
  - 在独立执行线程中按步骤串行调度，支持随时取消、超时保护与代际令牌防过期线程覆盖；零外部依赖。

闭环原语映射：
  - `rotate` 直接下发 Protocol v2 `CMD_CHASSIS_TURN_ANGLE`，严格遵守全栈右手系符号：
      * 左转 CCW：`delta_cdeg = +deg * 100`
      * 右转 CW ：`delta_cdeg = -deg * 100`
      * `deg > 180` 自动拆分为 `<= 180°` 分段（避免超出 int16 ±32767 上限），逐段监听 `ManeuverState` 收口；
  - `drive_dist` 直接下发 `CMD_CHASSIS_DRIVE_DIST` 并监听 `ManeuverState` 收口。
"""
from __future__ import annotations

import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

try:
    import protocol_gen as pgen
    from ui.gating import caps_ui_state, vision_ui_state
except ImportError:
    from .. import protocol_gen as pgen
    from ..ui.gating import caps_ui_state, vision_ui_state

from .policy import (
    CHASSIS_MODE_TO_ID,
    SONAR_CENTER,
    ExecutionResult,
    VoiceLimits,
    default_gimbal_center,
    format_step_reply,
    format_steps_reply,
)


class StepRunner:
    """可中断的多步骤宏执行器（与 CarSession 直接协作）。"""

    def __init__(
        self,
        session: Any,
        *,
        limits: Optional[VoiceLimits] = None,
        slice_s: float = 0.05,
        clock: Callable[[], float] = time.monotonic,
        sleep: Optional[Callable[[float], None]] = None,
    ) -> None:
        self.session = session
        self.limits = limits or VoiceLimits()
        self._slice_s = max(0.01, float(slice_s))
        self._clock = clock
        self._sleep = sleep
        self._lock = threading.Lock()
        self._gen = 0
        self._running = False
        self._cancel_evt = threading.Event()

    @property
    def running(self) -> bool:
        with self._lock:
            return self._running

    def cancel_all(self, *, zero_drive: bool = True) -> None:
        """立即取消在途步骤，必要时归零底盘目标（含中止在途 STM32 机动原语）。"""
        with self._lock:
            self._gen += 1
            self._cancel_evt.set()
        if zero_drive and self.session.connected:
            try:
                snap = self.session.snapshot()
                tel = snap.get("telemetry") or {}
                if not vision_ui_state(snap)["vision_owned"] and tel.get("mode") == pgen.MODE_OFFBOARD and tel.get("armed"):
                    self.session.set_drive_target(0, 0)
            except Exception:
                pass

    def _is_cancelled(self, gen: int, evt: threading.Event) -> bool:
        with self._lock:
            return self._gen != gen or evt.is_set()

    def _wait_slice(self, evt: threading.Event, seconds: float) -> bool:
        sec = max(0.0, float(seconds))
        if self._sleep is not None:
            if evt.is_set():
                return True
            self._sleep(sec)
            return evt.is_set()
        return evt.wait(sec)

    def _safe_zero_drive(self, gen: int) -> None:
        with self._lock:
            if self._gen != gen:
                return
        if not self.session.connected:
            return
        try:
            snap = self.session.snapshot()
            tel = snap.get("telemetry") or {}
            if not vision_ui_state(snap)["vision_owned"] and tel.get("mode") == pgen.MODE_OFFBOARD and tel.get("armed"):
                self.session.set_drive_target(0, 0)
        except Exception:
            pass

    def _ensure_auto_arm(self, gen: int, evt: threading.Event) -> Tuple[bool, str]:
        if not self.session.enter_link_and_arm():
            return False, "自动武装失败（Offboard+Arm 未被固件接受）"
        deadline = self._clock() + 1.2
        while self._clock() < deadline:
            if self._is_cancelled(gen, evt):
                return False, "指令已取消"
            snap = self.session.snapshot()
            tel = snap.get("telemetry") or {}
            if tel.get("mode") == pgen.MODE_OFFBOARD and tel.get("armed") and not tel.get("failsafe"):
                return True, ""
            self._wait_slice(evt, 0.03)
        return False, "等待 Offboard+Armed 状态超时"

    def _check_health(self, *, allow_forward: bool) -> Optional[str]:
        snap = self.session.snapshot()
        if not snap.get("connected"):
            return "连接已断开"
        if vision_ui_state(snap)["vision_owned"]:
            return "视觉追踪已接管控制权"
        tel = snap.get("telemetry") or {}
        if tel.get("failsafe"):
            return f"固件触发故障锁存({tel.get('failsafe_reason_name', 'FAILSAFE')})"
        if tel.get("mode") != pgen.MODE_OFFBOARD or not tel.get("armed"):
            return "已退出 Offboard 武装态"
        if not allow_forward and tel.get("obstacle"):
            return "前方遇障已自动停车"
        return None

    def execute_steps(
        self,
        steps: List[Dict[str, Any]],
        *,
        clamped: bool = False,
        source: str = "llm",
        latency_ms: float = 0.0,
        on_progress: Optional[Callable[[int, int, str], None]] = None,
    ) -> ExecutionResult:
        with self._lock:
            self._gen += 1
            gen = self._gen
            self._cancel_evt = threading.Event()
            evt = self._cancel_evt
            self._running = True

        executed = 0
        total = len(steps)
        try:
            for idx, step in enumerate(steps, start=1):
                if self._is_cancelled(gen, evt):
                    return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                if on_progress is not None:
                    on_progress(idx, total, format_step_reply(step))

                op = step["op"]
                if op == "stop":
                    self.session.emergency_stop()
                    executed += 1
                    continue

                if op == "disarm":
                    self.session.set_ready(False)
                    executed += 1
                    continue

                if op == "wait":
                    deadline = self._clock() + float(step["duration_s"])
                    while self._clock() < deadline:
                        if self._is_cancelled(gen, evt):
                            return ExecutionResult(ok=False, reply="等待已取消", status="cancelled", source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                        self._wait_slice(evt, min(self._slice_s, deadline - self._clock()))
                    executed += 1
                    continue

                if op == "drive":
                    if step.get("auto_arm"):
                        ok_a, err_a = self._ensure_auto_arm(gen, evt)
                        if not ok_a:
                            return ExecutionResult(ok=False, reply=err_a, status="aborted", source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                    ok_d, err_d, st_d = self._run_drive(step, gen, evt)
                    if not ok_d:
                        return ExecutionResult(ok=False, reply=err_d, status=st_d, source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                    executed += 1
                    continue

                if op == "rotate":
                    if step.get("auto_arm"):
                        ok_a, err_a = self._ensure_auto_arm(gen, evt)
                        if not ok_a:
                            return ExecutionResult(ok=False, reply=err_a, status="aborted", source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                    ok_r, err_r, st_r = self._run_turn_angle(step, gen, evt)
                    if not ok_r:
                        return ExecutionResult(ok=False, reply=err_r, status=st_r, source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                    executed += 1
                    continue

                if op == "drive_dist":
                    if step.get("auto_arm"):
                        ok_a, err_a = self._ensure_auto_arm(gen, evt)
                        if not ok_a:
                            return ExecutionResult(ok=False, reply=err_a, status="aborted", source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                    ok_dd, err_dd, st_dd = self._run_drive_dist(step, gen, evt)
                    if not ok_dd:
                        return ExecutionResult(ok=False, reply=err_dd, status=st_dd, source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                    executed += 1
                    continue

                if op == "gimbal":
                    self.session.set_gimbal_angle(int(step["pitch"]), int(step["yaw"]))
                    executed += 1
                    continue

                if op == "sonar":
                    self.session.set_sonar_angle(int(step["angle"]))
                    executed += 1
                    continue

                if op == "center":
                    tgt = step["target"]
                    snap = self.session.snapshot()
                    caps = caps_ui_state(snap)
                    if tgt in ("all", "gimbal") and caps["gimbal"]:
                        p, y = default_gimbal_center(snap.get("fw_caps"))
                        self.session.set_gimbal_angle(p, y)
                    if tgt in ("all", "sonar") and caps["sonar_servo"]:
                        self.session.set_sonar_angle(SONAR_CENTER)
                    if tgt in ("all", "steering") and caps["steer_servo"]:
                        self.session.center_steering()
                    executed += 1
                    continue

                if op == "mode":
                    cm = step["chassis_mode"]
                    if cm == "offboard":
                        ok_a, err_a = self._ensure_auto_arm(gen, evt)
                        if not ok_a:
                            return ExecutionResult(ok=False, reply=err_a, status="aborted", source=source, latency_ms=latency_ms, steps=steps, executed_steps=executed, clamped=clamped)
                    else:
                        self.session.set_mode(CHASSIS_MODE_TO_ID[cm])
                    executed += 1
                    continue

                if op == "vision":
                    if step.get("reset_tracker"):
                        self.session.reset_agent_tracker()
                    if step.get("vision_mode") or step.get("track_mode"):
                        self.session.set_agent_vision(vision_mode=step.get("vision_mode"), track_mode=step.get("track_mode"))
                    executed += 1
                    continue

                if op == "steer":
                    self.session.set_steer_strategy(step["strategy"] == "ak")
                    executed += 1
                    continue

                if op == "level":
                    self.session.set_level(int(step["level"]))
                    executed += 1
                    continue

                if op == "reset_yaw":
                    self.session.reset_yaw()
                    executed += 1
                    continue

            return ExecutionResult(
                ok=True,
                reply=format_steps_reply(steps, clamped=clamped),
                status="done",
                source=source,
                latency_ms=latency_ms,
                steps=steps,
                executed_steps=executed,
                clamped=clamped,
            )
        except Exception as exc:
            return ExecutionResult(
                ok=False,
                reply=f"执行异常: {exc}",
                status="error",
                source=source,
                latency_ms=latency_ms,
                steps=steps,
                executed_steps=executed,
                clamped=clamped,
            )
        finally:
            with self._lock:
                if self._gen == gen:
                    self._running = False

    def _run_drive(self, step: Dict[str, Any], gen: int, evt: threading.Event) -> Tuple[bool, str, str]:
        thr, trn, dur = int(step["throttle"]), int(step["turn"]), float(step["duration_s"])
        stop_gen = self.session.snapshot()["stop_gen"]
        deadline = self._clock() + dur
        try:
            self.session.set_drive_target(thr, trn, stop_gen=stop_gen)
            while self._clock() < deadline:
                if self._is_cancelled(gen, evt):
                    return False, "移动已取消", "cancelled"
                err = self._check_health(allow_forward=(thr <= 0))
                if err:
                    return False, err, "aborted"
                self._wait_slice(evt, min(self._slice_s, deadline - self._clock()))
            return True, "", "done"
        finally:
            self._safe_zero_drive(gen)

    def _wait_maneuver_done(
        self, timeout_s: float, gen: int, evt: threading.Event, label: str, *, start_rx_count: int = 0
    ) -> Tuple[bool, str, str]:
        """监听 Protocol v2 遥测 ManeuverState（IDLE/RUNNING -> DONE/ABORTED），兼顾可取消与超时保护。"""
        deadline = self._clock() + timeout_s
        saw_running = False
        last_ping = self._clock()
        while self._clock() < deadline:
            if self._is_cancelled(gen, evt):
                self._safe_zero_drive(gen)
                return False, f"{label}已取消", "cancelled"
            now = self._clock()
            if now - last_ping >= 0.15:
                try:
                    self.session.ping()
                except Exception:
                    pass
                last_ping = now
            snap = self.session.snapshot()
            if not snap.get("connected"):
                return False, "连接已断开", "aborted"
            tel = snap.get("telemetry") or {}
            if tel.get("failsafe"):
                return False, f"{label}中止：固件故障锁存({tel.get('failsafe_reason_name', 'FAILSAFE')})", "aborted"
            if tel.get("mode") != pgen.MODE_OFFBOARD or not tel.get("armed"):
                return False, f"{label}中止：已退出 Offboard 武装态", "aborted"
            if int(snap.get("telemetry_rx_count", 0)) <= start_rx_count:
                self._wait_slice(evt, self._slice_s)
                continue
            ms = int(tel.get("maneuver_state", pgen.MANEUVER_IDLE))
            if ms == pgen.MANEUVER_RUNNING:
                saw_running = True
            elif ms == pgen.MANEUVER_DONE:
                return True, "", "done"
            elif ms == pgen.MANEUVER_ABORTED:
                return False, f"{label}被固件安全中止（超时/IMU异常/遇障）", "aborted"
            elif saw_running and ms == pgen.MANEUVER_IDLE:
                return True, "", "done"
            self._wait_slice(evt, self._slice_s)
        self._safe_zero_drive(gen)
        return False, f"{label}等待固件完成超时", "aborted"

    def _run_turn_angle(self, step: Dict[str, Any], gen: int, evt: threading.Event) -> Tuple[bool, str, str]:
        """直调 STM32 100Hz CMD_CHASSIS_TURN_ANGLE（CCW 左转为正、CW 右转为负；>180° 自动分段防 int16 溢出）。"""
        is_left = "left_deg" in step
        total_deg = int(step["left_deg"] if is_left else step["right_deg"])
        sign = 1 if is_left else -1  # 统一右手系：CCW 左转 +，CW 右转 -
        max_spd = self.limits.rotate_max_speed_pct

        # int16 范围 -32768..+32767（±327.67°），按 180° 上限分段保证安全不溢出（如 360° -> 180° + 180°）
        segments: List[int] = []
        rem = total_deg
        while rem > 0:
            seg = min(180, rem)
            segments.append(sign * seg * 100)
            rem -= seg

        for delta_cdeg in segments:
            if self._is_cancelled(gen, evt):
                return False, "定角旋转已取消", "cancelled"
            seg_deg = abs(delta_cdeg) / 100.0
            timeout_ms = max(1500, min(12000, int(seg_deg * 45 + 1500)))
            rx_before = int(self.session.snapshot().get("telemetry_rx_count", 0))
            rsp = self.session.turn_angle(delta_cdeg, max_speed_pct=max_spd, timeout_ms=timeout_ms)
            code = rsp["payload"][0] if rsp.get("payload") else -1
            if code != pgen.RESULT_OK:
                rname = pgen.RESULT_NAMES.get(code, str(code))
                return False, f"固件拒绝定角旋转: {rname}", "aborted"
            ok, err, st = self._wait_maneuver_done(
                timeout_ms / 1000.0 + 1.0, gen, evt, "定角旋转", start_rx_count=rx_before
            )
            if not ok:
                return False, err, st
        return True, "", "done"

    def _run_drive_dist(self, step: Dict[str, Any], gen: int, evt: threading.Event) -> Tuple[bool, str, str]:
        """直调 STM32 100Hz CMD_CHASSIS_DRIVE_DIST 并监听 ManeuverState 收口。"""
        pulses = int(step["dist_pulses"])
        max_spd = int(step.get("max_speed_pct", 35))
        hold_h = bool(step.get("hold_heading", True))
        timeout_ms = max(2000, min(15000, int(abs(pulses) * 3 + 2000)))
        rx_before = int(self.session.snapshot().get("telemetry_rx_count", 0))
        rsp = self.session.drive_distance(pulses, max_speed_pct=max_spd, hold_heading=hold_h, timeout_ms=timeout_ms)
        code = rsp["payload"][0] if rsp.get("payload") else -1
        if code != pgen.RESULT_OK:
            rname = pgen.RESULT_NAMES.get(code, str(code))
            return False, f"固件拒绝定距直行: {rname}", "aborted"
        return self._wait_maneuver_done(
            timeout_ms / 1000.0 + 1.0, gen, evt, "定距直行", start_rx_count=rx_before
        )
