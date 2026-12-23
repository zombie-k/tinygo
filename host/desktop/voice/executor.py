"""host/desktop/voice/executor.py — 二次安全校验、极性换算、可打断步骤执行器与统一语音控制器。"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

try:
    import protocol_gen as pgen
    from ui.styles import caps_ui_state, vision_ui_state
except ImportError:
    from .. import protocol_gen as pgen
    from ..ui.styles import caps_ui_state, vision_ui_state

from .asr import LocalASR, PTTRecorder, SAMPLE_RATE
from .fastpath import match_fastpath
from .planner import CommandPlanner
from .schema import (
    CHASSIS_MODE_TO_ID,
    SONAR_CENTER,
    VALID_CENTER_TARGETS,
    VALID_STRATEGIES,
    VALID_TRACK_MODES,
    VALID_VISION_MODES,
    VoiceLimits,
    VoicePlan,
    default_gimbal_center,
    format_steps_reply,
)

# 仅当原始指令中明确表达追踪方式时才允许 LLM 输出 track_mode，避免“云台抬头再开启追踪”误篡改车端当前 track_mode
_TRACK_MODE_PHRASES = (
    "级联", "cascade", "gimbal", "chassis", "track_mode",
    "云台追踪", "云台跟随", "用云台追", "用云台跟", "纯云台",
    "底盘追踪", "底盘跟随", "用底盘追", "用底盘跟", "纯底盘",
    "切到云台", "切到底盘", "换云台", "换底盘",
)


def _as_int(val: Any) -> Optional[int]:
    if isinstance(val, bool):
        return None
    if isinstance(val, int):
        return val
    if isinstance(val, float) and math.isfinite(val):
        return int(round(val))
    return None


def _as_float(val: Any) -> Optional[float]:
    if isinstance(val, bool):
        return None
    if isinstance(val, (int, float)) and math.isfinite(float(val)):
        return float(val)
    return None


def _clamp_int(val: int, lo: int, hi: int) -> Tuple[int, bool]:
    c = max(lo, min(hi, val))
    return c, (c != val)


def _clamp_float(val: float, lo: float, hi: float) -> Tuple[float, bool]:
    c = max(lo, min(hi, val))
    return c, (abs(c - val) > 1e-9)


def _current_gimbal_angles(snap: Dict[str, Any]) -> Tuple[int, int]:
    """从遥测读取当前 (pitch, yaw)；若为 0xFF 无效值则回退至按车型标定的默认前视角。"""
    def_p, def_y = default_gimbal_center(snap.get("fw_caps"))
    tel = snap.get("telemetry") or {}
    if tel.get("has_ext") and tel.get("has_gimbal_yaw"):
        raw_p = int(tel.get("pitch_deg", pgen.ANGLE_INVALID))
        raw_y = int(tel.get("gimbal_yaw_deg", pgen.ANGLE_INVALID))
        p = raw_p if 0 <= raw_p <= 180 else def_p
        y = raw_y if 0 <= raw_y <= 180 else def_y
        return p, y
    return def_p, def_y


@dataclass
class ExecutionResult:
    """单次语音/文本指令的完整执行结果。"""

    ok: bool
    reply: str
    status: str = "done"      # "done" | "rejected" | "aborted" | "cancelled" | "error"
    source: str = "llm"       # "fastpath" | "llm" | "local"
    latency_ms: float = 0.0
    steps: List[Dict[str, Any]] = field(default_factory=list)
    executed_steps: int = 0
    clamped: bool = False


class SafetyValidator:
    """本地确定性二次校验、室内硬钳位、云台/声呐极性换算与 fw_caps / OwnerVision 防呆。"""

    def __init__(self, limits: Optional[VoiceLimits] = None) -> None:
        self.limits = limits or VoiceLimits()

    def validate(
        self,
        plan: VoicePlan,
        snap: Dict[str, Any],
        *,
        raw_text: str = "",
        auto_arm: bool = False,
    ) -> Tuple[bool, List[Dict[str, Any]], str, bool]:
        if not snap.get("connected"):
            return False, [], "尚未连接小车，无法执行指令", False
        if not plan.ok:
            return False, [], plan.reason or "不支持或无法理解该指令", False
        if not plan.steps:
            return False, [], plan.reason or "未解析出可执行步骤", False
        if len(plan.steps) > self.limits.max_steps:
            return False, [], f"指令步骤过多（最多 {self.limits.max_steps} 步）", False

        caps = caps_ui_state(snap)
        vis = vision_ui_state(snap)
        tel = snap.get("telemetry") or {}

        eff_vision_owned = bool(vis["vision_owned"])
        eff_mode = int(tel.get("mode", 0))
        eff_armed = bool(tel.get("armed", False))
        eff_failsafe = bool(tel.get("failsafe", False))
        eff_uart_drive = bool(snap.get("uart_drive", False))
        eff_stationary = bool(caps["stationary"])
        virt_p, virt_y = _current_gimbal_angles(snap)

        out: List[Dict[str, Any]] = []
        total_drive_s = 0.0
        clamped = False
        raw_lower = str(raw_text or "").lower()
        explicit_track_kw = (not raw_lower) or any(k in raw_lower for k in _TRACK_MODE_PHRASES)

        for raw_step in plan.steps:
            if not isinstance(raw_step, dict):
                return False, [], "步骤格式非法", False
            op = str(raw_step.get("op") or "").strip().lower()

            if op == "stop":
                out.append({"op": "stop"})
                eff_vision_owned = False
                eff_armed = False
                eff_failsafe = True
                eff_uart_drive = False
                eff_stationary = True
                virt_p, virt_y = default_gimbal_center(snap.get("fw_caps"))
                continue

            if op == "disarm":
                out.append({"op": "disarm"})
                eff_vision_owned = False
                eff_armed = False
                eff_uart_drive = False
                eff_stationary = True
                continue

            if op == "wait":
                dur_raw = _as_float(raw_step.get("duration_s"))
                if dur_raw is None:
                    dur_raw = 0.5
                dur, c = _clamp_float(dur_raw, self.limits.min_wait_s, self.limits.max_wait_s)
                clamped = clamped or c
                out.append({"op": "wait", "duration_s": round(dur, 2)})
                continue

            if op == "vision":
                if not (vis["is_udp"] and vis["has_vision"]):
                    return False, [], "仅 UDP 连接树莓派且启用视觉插件时支持视觉指令", False
                vmode = str(raw_step.get("vision_mode") or "").strip().lower()
                if vmode and vmode not in VALID_VISION_MODES:
                    return False, [], f"非法视觉模式: {vmode}", False
                tmode = str(raw_step.get("track_mode") or "").strip().lower()
                if tmode and tmode not in VALID_TRACK_MODES:
                    return False, [], f"非法追踪方式: {tmode}", False
                # 防坑：用户未明确提及云台/级联/底盘追踪方式时，剥离 LLM 多余输出的 track_mode
                if tmode and not explicit_track_kw:
                    tmode = ""
                reset_tr = bool(raw_step.get("reset_tracker", False))
                if not (vmode or tmode or reset_tr):
                    return False, [], "未指定有效的视觉模式或操作", False
                if (vmode in ("detect", "track") or tmode or reset_tr) and not vis["has_detector"]:
                    return False, [], "树莓派未加载检测模型，仅支持纯图传", False
                if vmode == "track" and not caps["offboard"]:
                    return False, [], "当前固件未启用 Offboard，无法开启视觉追踪", False

                step: Dict[str, Any] = {"op": "vision"}
                if vmode:
                    step["vision_mode"] = vmode
                if tmode:
                    step["track_mode"] = tmode
                if reset_tr:
                    step["reset_tracker"] = True
                out.append(step)

                if vmode == "track":
                    eff_vision_owned = True
                    eff_uart_drive = False
                elif vmode in ("stream", "detect"):
                    eff_vision_owned = False
                    eff_armed = False
                    eff_uart_drive = False
                    eff_stationary = True
                if reset_tr:
                    virt_p, virt_y = default_gimbal_center(snap.get("fw_caps"))
                continue

            # 以下全部为底盘/外设直控写命令：OwnerVision 追踪接管时默认拒绝（选项 A）
            if eff_vision_owned:
                return False, [], "视觉追踪中，请先说“别跟了”再直控小车", False

            if op == "drive":
                if not caps["offboard"]:
                    return False, [], "当前固件未启用 Offboard 能力 (CAP_OFFBOARD=0)", False
                if eff_failsafe:
                    return False, [], "当前处于故障锁存(Failsafe)，请确认安全后重新武装", False
                need_auto_arm = not (eff_mode == pgen.MODE_OFFBOARD and eff_armed and eff_uart_drive)
                if need_auto_arm:
                    if not auto_arm:
                        return False, [], "当前未武装或非 Offboard 保活态，请先点击 Offboard+Arm 或开启自动武装", False
                    eff_mode = pgen.MODE_OFFBOARD
                    eff_armed = True
                    eff_uart_drive = True

                thr_raw = _as_int(raw_step.get("throttle"))
                trn_raw = _as_int(raw_step.get("turn"))
                if thr_raw is None:
                    thr_raw = 0
                if trn_raw is None:
                    trn_raw = 0
                thr, c1 = _clamp_int(thr_raw, -self.limits.max_reverse_throttle, self.limits.max_forward_throttle)
                trn, c2 = _clamp_int(trn_raw, -self.limits.max_turn, self.limits.max_turn)

                dur_raw = _as_float(raw_step.get("duration_s"))
                if dur_raw is None:
                    dur_raw = 1.0
                max_dur = self.limits.max_reverse_duration_s if thr < 0 else self.limits.max_duration_s
                dur, c3 = _clamp_float(dur_raw, self.limits.min_duration_s, max_dur)
                clamped = clamped or c1 or c2 or c3

                total_drive_s += dur
                if total_drive_s > self.limits.max_total_drive_s + 1e-9:
                    return False, [], f"累计移动时长超过上限({self.limits.max_total_drive_s:g}s)", False

                step = {
                    "op": "drive",
                    "throttle": thr,
                    "turn": trn,
                    "duration_s": round(dur, 2),
                }
                if need_auto_arm:
                    step["auto_arm"] = True
                out.append(step)
                eff_stationary = True  # drive 步结束会自动归零停车
                continue

            if op == "gimbal":
                if not caps["gimbal"]:
                    return False, [], "当前固件未装配二维云台 (CAP_GIMBAL=0)", False
                has_any = any(raw_step.get(k) is not None for k in ("up", "down", "left", "right", "yaw", "pitch"))
                if not has_any:
                    return False, [], "云台指令缺少方向或角度参数", False

                target_p, target_y = virt_p, virt_y
                if raw_step.get("pitch") is not None:
                    pv = _as_int(raw_step.get("pitch"))
                    if pv is None:
                        return False, [], "云台俯仰角参数非法", False
                    target_p = pv
                if raw_step.get("yaw") is not None:
                    yv = _as_int(raw_step.get("yaw"))
                    if yv is None:
                        return False, [], "云台水平角参数非法", False
                    target_y = yv

                # 硬件反极性确定性换算：Pitch- 抬头 / Pitch+ 低头；Yaw- 左转 / Yaw+ 右转
                up = max(0, _as_int(raw_step.get("up")) or 0)
                down = max(0, _as_int(raw_step.get("down")) or 0)
                left = max(0, _as_int(raw_step.get("left")) or 0)
                right = max(0, _as_int(raw_step.get("right")) or 0)
                target_p = target_p - up + down
                target_y = target_y - left + right

                target_p, cp = _clamp_int(target_p, self.limits.pitch_min, self.limits.pitch_max)
                target_y, cy = _clamp_int(target_y, self.limits.yaw_min, self.limits.yaw_max)
                clamped = clamped or cp or cy
                virt_p, virt_y = target_p, target_y
                out.append({"op": "gimbal", "pitch": target_p, "yaw": target_y})
                continue

            if op == "sonar":
                if not caps["sonar_servo"]:
                    return False, [], "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)", False
                ang_raw = _as_int(raw_step.get("angle"))
                if ang_raw is None:
                    return False, [], "声呐指令缺少角度参数", False
                ang, ca = _clamp_int(ang_raw, self.limits.sonar_min, self.limits.sonar_max)
                clamped = clamped or ca
                out.append({"op": "sonar", "angle": ang})
                continue

            if op == "center":
                target = str(raw_step.get("target") or "all").strip().lower()
                if target not in VALID_CENTER_TARGETS:
                    return False, [], f"非法回中目标: {target}", False
                if target == "gimbal" and not caps["gimbal"]:
                    return False, [], "当前固件未装配二维云台 (CAP_GIMBAL=0)", False
                if target == "sonar" and not caps["sonar_servo"]:
                    return False, [], "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)", False
                if target == "steering" and not caps["steer_servo"]:
                    return False, [], "当前车型无前轮转向舵机 (CAP_STEER_SERVO=0)", False
                if target == "all" and not (caps["gimbal"] or caps["sonar_servo"] or caps["steer_servo"]):
                    return False, [], "当前固件无可回中外设", False
                if target in ("all", "gimbal"):
                    virt_p, virt_y = default_gimbal_center(snap.get("fw_caps"))
                out.append({"op": "center", "target": target})
                continue

            if op == "mode":
                cm = str(raw_step.get("chassis_mode") or "").strip().lower()
                if cm not in CHASSIS_MODE_TO_ID:
                    return False, [], f"非法底盘模式: {cm}", False
                mid = CHASSIS_MODE_TO_ID[cm]
                if not caps["mode_enabled"].get(mid, False):
                    return False, [], f"当前固件不支持模式: {cm}", False
                out.append({"op": "mode", "chassis_mode": cm})
                if cm == "offboard":
                    eff_mode = pgen.MODE_OFFBOARD
                    eff_armed = True
                    eff_failsafe = False
                    eff_uart_drive = True
                else:
                    eff_mode = mid
                    eff_armed = False
                    eff_uart_drive = False
                    eff_stationary = True
                continue

            if op == "steer":
                if not caps["steer_servo"]:
                    return False, [], "当前车型无前轮转向舵机 (CAP_STEER_SERVO=0)，固定差速", False
                strategy = str(raw_step.get("strategy") or "").strip().lower()
                if strategy not in VALID_STRATEGIES:
                    return False, [], f"非法转向策略: {strategy}", False
                if eff_armed and not eff_stationary:
                    return False, [], "武装行进中禁止切换转向策略，请先停车静止", False
                out.append({"op": "steer", "strategy": strategy})
                continue

            if op == "level":
                lv_raw = _as_int(raw_step.get("level"))
                if lv_raw is None:
                    return False, [], "速度档指令缺少数值", False
                lv, cl = _clamp_int(lv_raw, self.limits.level_min, self.limits.level_max)
                clamped = clamped or cl
                out.append({"op": "level", "level": lv})
                continue

            return False, [], f"不支持的操作类型: {op}", False

        return True, out, "", clamped


class StepExecutor:
    """单工可打断步骤执行器：建立在 GroundStation 150ms 保活之上，支持 50ms 切片监控与障碍中止。"""

    def __init__(self, gs: Any, *, slice_s: float = 0.05) -> None:
        self.gs = gs
        self.slice_s = max(0.01, float(slice_s))
        self._lock = threading.Lock()
        self._exec_gen = 0
        self._cancel_evt = threading.Event()
        self._running = False

    @property
    def running(self) -> bool:
        with self._lock:
            return self._running

    def cancel_all(self, *, zero_drive: bool = True) -> int:
        """立即取消当前执行队列并递增代次令牌；必要时同步归零驱动目标。"""
        with self._lock:
            self._exec_gen += 1
            gen = self._exec_gen
            self._cancel_evt.set()
            was_running = self._running
        if zero_drive and was_running:
            self._safe_zero_drive()
        return gen

    def _safe_zero_drive(self) -> None:
        try:
            snap = self.gs.snapshot()
            if snap.get("connected") and snap.get("uart_drive") and not vision_ui_state(snap)["vision_owned"]:
                self.gs.set_drive_target(0, 0)
        except Exception:
            pass

    def _is_cancelled(self, gen: int, evt: threading.Event) -> bool:
        if evt.is_set():
            return True
        with self._lock:
            return self._exec_gen != gen

    def _wait_for_offboard_armed(self, gen: int, evt: threading.Event, timeout_s: float = 1.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._is_cancelled(gen, evt):
                return False
            snap = self.gs.snapshot()
            tel = snap.get("telemetry") or {}
            if (
                snap.get("connected")
                and snap.get("uart_drive")
                and tel.get("mode") == pgen.MODE_OFFBOARD
                and tel.get("armed")
                and not tel.get("failsafe")
                and not vision_ui_state(snap)["vision_owned"]
            ):
                return True
            evt.wait(0.02)
        return False

    def _wait_for_pc_owner(self, gen: int, evt: threading.Event, timeout_s: float = 0.5) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._is_cancelled(gen, evt):
                return False
            if not vision_ui_state(self.gs.snapshot())["vision_owned"]:
                return True
            evt.wait(0.02)
        return not vision_ui_state(self.gs.snapshot())["vision_owned"]

    def execute_steps(
        self,
        steps: List[Dict[str, Any]],
        *,
        clamped: bool = False,
        source: str = "llm",
        latency_ms: float = 0.0,
    ) -> ExecutionResult:
        with self._lock:
            self._exec_gen += 1
            gen = self._exec_gen
            self._cancel_evt.set()
            evt = threading.Event()
            self._cancel_evt = evt
            self._running = True

        executed = 0
        relinquished_vision = False
        try:
            for step in steps:
                if self._is_cancelled(gen, evt):
                    return ExecutionResult(
                        ok=False, reply="指令已取消", status="cancelled",
                        source=source, latency_ms=latency_ms, steps=steps,
                        executed_steps=executed, clamped=clamped,
                    )
                op = step["op"]

                if op == "stop":
                    self.gs.emergency_stop()
                    executed += 1
                    relinquished_vision = True
                    continue

                if op == "disarm":
                    self.gs.set_ready(False)
                    executed += 1
                    relinquished_vision = True
                    continue

                if op == "wait":
                    deadline = time.monotonic() + float(step["duration_s"])
                    while True:
                        if self._is_cancelled(gen, evt):
                            return ExecutionResult(
                                ok=False, reply="指令已取消", status="cancelled",
                                source=source, latency_ms=latency_ms, steps=steps,
                                executed_steps=executed, clamped=clamped,
                            )
                        rem = deadline - time.monotonic()
                        if rem <= 0:
                            break
                        evt.wait(min(self.slice_s, rem))
                    executed += 1
                    continue

                if op == "vision":
                    vmode = step.get("vision_mode", "")
                    tmode = step.get("track_mode", "")
                    if vmode == "track":
                        self._safe_zero_drive()
                    if vmode or tmode:
                        self.gs.set_agent_vision(vision_mode=vmode, track_mode=tmode)
                    if step.get("reset_tracker"):
                        self.gs.reset_agent_tracker()
                    if vmode in ("stream", "detect"):
                        relinquished_vision = True
                    executed += 1
                    continue

                # 若前一步刚刚退出视觉追踪，等待短暂退权收敛后再发直控命令
                if relinquished_vision:
                    self._wait_for_pc_owner(gen, evt, timeout_s=0.5)
                    relinquished_vision = False

                snap_now = self.gs.snapshot()
                if vision_ui_state(snap_now)["vision_owned"]:
                    return ExecutionResult(
                        ok=False, reply="视觉追踪接管中，已中止后续动作", status="aborted",
                        source=source, latency_ms=latency_ms, steps=steps,
                        executed_steps=executed, clamped=clamped,
                    )

                if op == "drive":
                    if step.get("auto_arm"):
                        if not self.gs.enter_link_and_arm():
                            return ExecutionResult(
                                ok=False, reply="自动进入 Offboard+Arm 失败", status="aborted",
                                source=source, latency_ms=latency_ms, steps=steps,
                                executed_steps=executed, clamped=clamped,
                            )
                        if not self._wait_for_offboard_armed(gen, evt, timeout_s=1.0):
                            return ExecutionResult(
                                ok=False, reply="等待 Offboard+Arm 遥测确认超时", status="aborted",
                                source=source, latency_ms=latency_ms, steps=steps,
                                executed_steps=executed, clamped=clamped,
                            )

                    thr = int(step["throttle"])
                    trn = int(step["turn"])
                    dur = float(step["duration_s"])
                    abort_reason = self._run_drive_step(gen, evt, thr, trn, dur)
                    if abort_reason is not None:
                        st = "cancelled" if abort_reason == "指令已取消" else "aborted"
                        return ExecutionResult(
                            ok=False, reply=abort_reason, status=st,
                            source=source, latency_ms=latency_ms, steps=steps,
                            executed_steps=executed, clamped=clamped,
                        )
                    executed += 1
                    continue

                if op == "gimbal":
                    self.gs.set_gimbal_angle(int(step["pitch"]), int(step["yaw"]))
                    executed += 1
                    continue

                if op == "sonar":
                    self.gs.set_sonar_angle(int(step["angle"]))
                    executed += 1
                    continue

                if op == "center":
                    caps = caps_ui_state(snap_now)
                    target = step["target"]
                    p, y = default_gimbal_center(snap_now.get("fw_caps"))
                    if target in ("all", "gimbal") and caps["gimbal"]:
                        self.gs.set_gimbal_angle(p, y)
                    if target in ("all", "sonar") and caps["sonar_servo"]:
                        self.gs.set_sonar_angle(SONAR_CENTER)
                    if target in ("all", "steering") and caps["steer_servo"]:
                        self.gs.center_steering()
                    executed += 1
                    continue

                if op == "mode":
                    cm = step["chassis_mode"]
                    if cm == "offboard":
                        if not self.gs.enter_link_and_arm():
                            return ExecutionResult(
                                ok=False, reply="进入 Offboard+Arm 失败", status="aborted",
                                source=source, latency_ms=latency_ms, steps=steps,
                                executed_steps=executed, clamped=clamped,
                            )
                        self._wait_for_offboard_armed(gen, evt, timeout_s=1.0)
                    else:
                        self.gs.set_mode(CHASSIS_MODE_TO_ID[cm])
                    executed += 1
                    continue

                if op == "steer":
                    self.gs.set_steer_strategy(step["strategy"] == "ak")
                    executed += 1
                    continue

                if op == "level":
                    self.gs.set_level(int(step["level"]))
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
        except Exception as exc:  # noqa: BLE001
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
                if self._exec_gen == gen:
                    self._running = False

    def _run_drive_step(
        self, gen: int, evt: threading.Event, throttle: int, turn: int, duration_s: float
    ) -> Optional[str]:
        """执行单个 drive 步骤，50ms 切片监控取消/Failsafe/离态/前向遇障，结束必归零停车。"""
        snap = self.gs.snapshot()
        tel = snap.get("telemetry") or {}
        if tel.get("failsafe") or tel.get("mode") != pgen.MODE_OFFBOARD or not tel.get("armed") or not snap.get("uart_drive"):
            return "未处于 Offboard+Armed 保活态，已中止移动"
        if throttle > 0 and tel.get("obstacle"):
            return "前方遇障已停车"

        deadline = time.monotonic() + duration_s
        try:
            self.gs.set_drive_target(throttle, turn)
            while True:
                if self._is_cancelled(gen, evt):
                    return "指令已取消"
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return None
                evt.wait(min(self.slice_s, rem))
                if self._is_cancelled(gen, evt):
                    return "指令已取消"
                snap = self.gs.snapshot()
                tel = snap.get("telemetry") or {}
                if not snap.get("connected"):
                    return "连接已断开，已中止移动"
                if vision_ui_state(snap)["vision_owned"]:
                    return "视觉已接管控制权，已中止移动"
                if tel.get("failsafe"):
                    return f"触发故障保护({tel.get('failsafe_reason_name', 'FAILSAFE')})，已中止移动"
                if tel.get("mode") != pgen.MODE_OFFBOARD or not tel.get("armed") or not snap.get("uart_drive"):
                    return "已退出 Offboard/Armed 状态，已中止移动"
                if throttle > 0 and tel.get("obstacle"):
                    return "前方遇障已停车"
        finally:
            self._safe_zero_drive()


class VoiceController:
    """语音/文本控车统一门面：FastPath(0ms) -> Planner -> SafetyValidator -> StepExecutor。

    所有外部输入（CLI、Qt 输入框、未来 Phase 3 ASR）均只需调用 execute_text() 或 submit_text()。
    """

    def __init__(
        self,
        gs: Any,
        planner: CommandPlanner,
        *,
        limits: Optional[VoiceLimits] = None,
        auto_arm: bool = False,
        dry_run: bool = False,
        slice_s: float = 0.05,
        asr: Optional[Any] = None,
        recorder: Optional[Any] = None,
        asr_model_dir: Optional[str] = None,
        on_result: Optional[Callable[[ExecutionResult], None]] = None,
    ) -> None:
        self.gs = gs
        self.planner = planner
        self.validator = SafetyValidator(limits=limits)
        self.executor = StepExecutor(gs, slice_s=slice_s)
        self.auto_arm = bool(auto_arm)
        self.dry_run = bool(dry_run)
        self._asr = asr
        self._recorder = recorder
        self._asr_model_dir = asr_model_dir
        self._on_result = on_result

        self._lock = threading.Lock()
        self._submit_gen = 0
        self._seq = 0
        self._state = "idle"
        self._recording = False
        self._last_text = ""
        self._last_reply = (
            "预演模式就绪（仅解析与校验，不下发控制帧）"
            if self.dry_run
            else "就绪（输入中文控车指令，回车发送；急停词 0ms 本地拦截）"
        )
        self._last_source = ""
        self._last_latency_ms = 0.0
        self._warmup_done = False

    def _set_status(
        self,
        state: str,
        reply: str,
        *,
        text: Optional[str] = None,
        source: str = "",
        latency_ms: float = 0.0,
    ) -> None:
        with self._lock:
            self._seq += 1
            self._state = state
            self._last_reply = reply
            if text is not None:
                self._last_text = text
            self._last_source = source
            self._last_latency_ms = latency_ms

    def status_snapshot(self) -> Dict[str, Any]:
        """线程安全状态快照（供 Qt 60ms 刷新定时器只读消费，后台线程绝不触碰 Qt 控件）。"""
        with self._lock:
            return {
                "seq": self._seq,
                "state": self._state,
                "text": self._last_text,
                "reply": self._last_reply,
                "source": self._last_source,
                "latency_ms": self._last_latency_ms,
                "auto_arm": self.auto_arm,
                "dry_run": self.dry_run,
                "recording": self._recording,
                "running": (
                    self._recording
                    or self._state in ("recording", "transcribing", "planning", "running")
                    or self.executor.running
                ),
                "warmup_done": self._warmup_done,
            }

    def _get_recorder(self) -> Any:
        with self._lock:
            if self._recorder is None:
                self._recorder = PTTRecorder()
            return self._recorder

    def _get_asr(self) -> Any:
        with self._lock:
            if self._asr is None:
                self._asr = LocalASR(model_dir=self._asr_model_dir)
            return self._asr

    def set_auto_arm(self, enabled: bool) -> None:
        with self._lock:
            self.auto_arm = bool(enabled)
            self._seq += 1

    def abort_ptt(self) -> bool:
        """中止在途 PTT 录音并丢弃缓存。"""
        with self._lock:
            was_rec = self._recording
            self._recording = False
            rec = self._recorder
        if rec is not None:
            try:
                rec.abort()
            except Exception:  # noqa: BLE001
                pass
        return was_rec

    def start_ptt(self) -> bool:
        """开始按住说话（PTT）录音；缺后端或麦克风异常时以线程安全状态提示，不抛崩溃。"""
        rec = self._get_recorder()
        with self._lock:
            if self._recording:
                return True
            self._submit_gen += 1
            sgen = self._submit_gen

        try:
            backend = rec.start()
        except Exception as exc:  # noqa: BLE001
            self._set_status("error", str(exc), source="asr")
            self.gs.log("WARN", f"[VOICE/asr] {exc}")
            return False

        with self._lock:
            if self._submit_gen != sgen:
                aborted = True
            else:
                self._recording = True
                aborted = False
        if aborted:
            try:
                rec.abort()
            except Exception:  # noqa: BLE001
                pass
            return False

        max_s = getattr(rec, "max_duration_s", 10.0)
        self._set_status("recording", f"录音中({backend}，松开识别，最长 {max_s:g}s)…", source="asr")
        return True

    def stop_ptt_and_submit(self, *, auto_arm: Optional[bool] = None) -> bool:
        """松开 PTT：停止录音并在后台线程转写后提交至控车闭环（不阻塞 Qt 主线程）。"""
        with self._lock:
            if not self._recording:
                return False
            self._recording = False
            sgen = self._submit_gen
            rec = self._recorder
            use_auto_arm = self.auto_arm if auto_arm is None else bool(auto_arm)

        if rec is None:
            return False
        try:
            pcm = rec.stop()
        except Exception as exc:  # noqa: BLE001
            if not self._is_stale(sgen):
                self._set_status("error", str(exc), source="asr")
                self.gs.log("WARN", f"[VOICE/asr] {exc}")
            return False

        if self._is_stale(sgen):
            return False
        if not pcm:
            self._set_status("rejected", "未录到有效语音", source="asr")
            return False

        sample_rate = int(getattr(rec, "sample_rate", SAMPLE_RATE))
        self._set_status("transcribing", "语音识别中(CPU)…", source="asr")
        threading.Thread(
            target=self._run_asr_and_submit,
            args=(pcm, sample_rate, sgen, use_auto_arm),
            daemon=True,
            name="voice-asr",
        ).start()
        return True

    def _run_asr_and_submit(self, pcm: bytes, sample_rate: int, sgen: int, use_auto_arm: bool) -> None:
        t0 = time.monotonic()
        try:
            asr = self._get_asr()
            text = str(asr.transcribe_pcm16(pcm, sample_rate=sample_rate) or "").strip()
        except Exception as exc:  # noqa: BLE001
            if self._is_stale(sgen):
                return
            asr_ms = (time.monotonic() - t0) * 1000.0
            self._finish(
                ExecutionResult(ok=False, reply=str(exc), status="error", source="asr", latency_ms=asr_ms),
                "",
            )
            return

        if self._is_stale(sgen):
            return
        asr_ms = (time.monotonic() - t0) * 1000.0
        if not text:
            self._set_status("rejected", "未识别到有效语音", source="asr", latency_ms=asr_ms)
            return
        self.gs.log("SYS", f"[VOICE/asr {asr_ms:.0f}ms] {text!r}")
        self._run_pipeline(text, sgen, use_auto_arm)

    def cancel_all(self, *, zero_drive: bool = True, reason: str = "已取消语音队列") -> None:
        """打断在途 PTT 录音、ASR 转写、LLM 解析与步骤执行。"""
        with self._lock:
            self._submit_gen += 1
            was_rec = self._recording
            self._recording = False
            rec = self._recorder
            was_busy = (
                was_rec
                or self._state in ("recording", "transcribing", "planning", "running")
                or self.executor.running
            )
        if rec is not None:
            try:
                rec.abort()
            except Exception:  # noqa: BLE001
                pass
        self.executor.cancel_all(zero_drive=zero_drive and not self.dry_run)
        if was_busy:
            self._set_status("cancelled", reason, source="local")

    def start_warmup(self) -> None:
        """在后台守护线程静默预热 Ollama KV 缓存，失败不抛异常。"""
        warmup_fn = getattr(self.planner, "warmup", None)
        if not callable(warmup_fn):
            return

        def _run() -> None:
            try:
                ms = float(warmup_fn())
                with self._lock:
                    self._warmup_done = True
                self.gs.log("SYS", f"Ollama KV 缓存预热完成 ({ms:.0f}ms)")
            except Exception as exc:  # noqa: BLE001
                self.gs.log("WARN", f"Ollama 预热跳过: {exc}")

        threading.Thread(target=_run, daemon=True, name="voice-warmup").start()

    def execute_text(self, text: str, *, auto_arm: Optional[bool] = None) -> ExecutionResult:
        """同步执行单条文本指令（供 CLI 与单元测试直接调用）。"""
        self.abort_ptt()
        with self._lock:
            self._submit_gen += 1
            sgen = self._submit_gen
            use_auto_arm = self.auto_arm if auto_arm is None else bool(auto_arm)
        return self._run_pipeline(text, sgen, use_auto_arm)

    def submit_text(self, text: str, *, auto_arm: Optional[bool] = None) -> None:
        """异步提交单条文本指令（供 Qt GUI 调用；新指令自动打断旧队列）。"""
        raw = str(text or "").strip()
        if not raw:
            return
        self.abort_ptt()
        with self._lock:
            self._submit_gen += 1
            sgen = self._submit_gen
            use_auto_arm = self.auto_arm if auto_arm is None else bool(auto_arm)

        # 急停/撤防在调用线程即刻取消旧执行队列，真正做到 0ms 响应
        fp = match_fastpath(raw)
        if fp is not None:
            self.executor.cancel_all(zero_drive=False)

        threading.Thread(
            target=self._run_pipeline,
            args=(raw, sgen, use_auto_arm, fp),
            daemon=True,
            name="voice-exec",
        ).start()

    def _is_stale(self, sgen: int) -> bool:
        with self._lock:
            return self._submit_gen != sgen

    def _finish(self, res: ExecutionResult, text: str) -> ExecutionResult:
        self._set_status(res.status, res.reply, text=text, source=res.source, latency_ms=res.latency_ms)
        tag = "SYS" if res.ok else ("WARN" if res.status in ("rejected", "aborted", "cancelled") else "ERR")
        self.gs.log(tag, f"[VOICE/{res.source} {res.latency_ms:.0f}ms] {text!r} -> {res.reply}")
        if self._on_result is not None:
            try:
                self._on_result(res)
            except Exception:
                pass
        return res

    def _run_pipeline(
        self,
        text: str,
        sgen: int,
        use_auto_arm: bool,
        prefast: Optional[VoicePlan] = None,
    ) -> ExecutionResult:
        raw = str(text or "").strip()
        if not raw:
            return ExecutionResult(ok=False, reply="空指令", status="rejected", source="local")

        # 1. 0ms Fast-Path 安全拦截（急停 / 撤防）
        plan = prefast if prefast is not None else match_fastpath(raw)
        if plan is not None:
            self.executor.cancel_all(zero_drive=False)
        else:
            # 普通新指令先取消旧动作并归零（dry_run 模式严禁向串口/UDP 发帧）
            self.executor.cancel_all(zero_drive=not self.dry_run)
            if self._is_stale(sgen):
                return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source="local")
            self._set_status("planning", f"解析中：{raw}", text=raw, source="llm")
            try:
                plan = self.planner.plan(raw)
            except Exception as exc:  # noqa: BLE001
                if self._is_stale(sgen):
                    return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source="local")
                return self._finish(
                    ExecutionResult(ok=False, reply=str(exc), status="error", source="llm"),
                    raw,
                )

        if self._is_stale(sgen):
            return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=plan.source)

        # 2. 本地二次校验、室内限幅与能力防呆
        snap = self.gs.snapshot()
        if self.dry_run and not snap.get("connected"):
            # 未连车预演试麦时使用兼容离线快照，跑通全链路限幅与极性换算
            snap = {
                **snap,
                "connected": True,
                "uart_drive": True,
                "telemetry": {
                    **(snap.get("telemetry") or {}),
                    "mode": pgen.MODE_OFFBOARD,
                    "armed": True,
                    "failsafe": False,
                },
            }
        ok, steps, err, clamped = self.validator.validate(plan, snap, raw_text=raw, auto_arm=use_auto_arm)
        if not ok:
            return self._finish(
                ExecutionResult(
                    ok=False,
                    reply=err,
                    status="rejected",
                    source=plan.source,
                    latency_ms=plan.latency_ms,
                ),
                raw,
            )

        if self._is_stale(sgen):
            return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=plan.source)

        # 3. 预演模式直接返回计划（零控制帧下发）；实控模式执行已校验步骤
        preview = format_steps_reply(steps, clamped=clamped)
        if self.dry_run:
            return self._finish(
                ExecutionResult(
                    ok=True,
                    reply=f"[预演] {preview}",
                    status="done",
                    source=plan.source,
                    latency_ms=plan.latency_ms,
                    steps=steps,
                    executed_steps=0,
                    clamped=clamped,
                ),
                raw,
            )

        self._set_status("running", f"执行中：{preview}", text=raw, source=plan.source, latency_ms=plan.latency_ms)
        res = self.executor.execute_steps(
            steps,
            clamped=clamped,
            source=plan.source,
            latency_ms=plan.latency_ms,
        )
        return self._finish(res, raw)
