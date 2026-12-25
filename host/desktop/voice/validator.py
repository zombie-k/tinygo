"""host/desktop/voice/validator.py — 统一前置门控 + 双向主体守卫 + 虚拟状态安全校验器。

线程与依赖约定：
  - 纯函数 / 无共享可变状态校验器，零外部依赖，可在任意线程并发调用。

安全校验职责（共用 policy.py 唯一关键词真相源）：
  - check_pre_llm_gate(): 0ms 状态/能力/权限前置拦截，阻止不可执行指令浪费 LLM 推理；
  - SafetyValidator.validate(): 静态参数校验 + 双向主体/方向守卫（含云台上下左右防反向）+ 虚拟状态推演 + 硬限幅。
"""
from __future__ import annotations

import math
import re
from typing import Any, Dict, List, Optional, Tuple

try:
    import protocol_gen as pgen
    from ui.gating import caps_ui_state, vision_ui_state
except ImportError:
    from .. import protocol_gen as pgen
    from ..ui.gating import caps_ui_state, vision_ui_state

from .nlu import NormalizedText, classify_clauses, normalize_text
from .policy import (
    CHASSIS_MODE_KWS,
    CHASSIS_MODE_TO_ID,
    CHASSIS_MOTION_HINT_KWS,
    CHASSIS_SUBJECT_KWS,
    FAILSAFE_REJECT_MSG,
    GIMBAL_SUBJECT_KWS,
    NEG_CHASSIS_RE,
    PERIPHERAL_SUBJECT_KWS,
    ROTATE_DEG_MAX,
    ROTATE_DEG_MIN,
    SONAR_CENTER,
    SONAR_SUBJECT_KWS,
    TRACK_MODE_PHRASES,
    VALID_CENTER_TARGETS,
    VALID_OPS,
    VALID_QUERY_TOPICS,
    VALID_STRATEGIES,
    VALID_TRACK_MODES,
    VALID_VISION_MODES,
    VISION_ONLY_KWS,
    VISION_SUBJECT_KWS,
    VoiceLimits,
    VoicePlan,
    default_gimbal_center,
    is_failsafe_unlock_phrase,
)

_RELINQUISH_KWS = (
    "别跟了", "不要跟了", "撤防", "解除武装", "disarm",
    "停止追踪", "退出追踪", "取消追踪", "停止跟踪", "退出跟踪", "取消跟踪",
    "停止跟随", "退出跟随", "取消跟随", "纯图传", "仅图传", "只图传", "仅检测", "只检测", "视觉检测",
)
_FORWARD_KWS = ("前进", "往前", "向前", "前行", "直行", "直走", "开走", "往前挪", "向前挪", "往前开")
_REV_OR_TURN_KWS = (
    "后退", "往后", "向后", "倒车", "退后", "倒退", "左转", "右转", "左旋", "右旋",
    "左偏", "右偏", "转弯", "拐弯", "往左", "往右", "向左", "向右", "转圈", "调头", "转身", "原地",
)
_STEER_GATE_KWS = ("阿克曼", "差速", "转向策略", "转向模式", "前轮")
_DIRECT_EXTRA_KWS = ("回中", "归中", "居中", "复位", "速度档", "档位", "限速")
_IMU_KWS = ("偏航", "陀螺仪", "yaw", "imu")
_RESET_VERBS = ("重置", "归零", "清零", "复位", "校准")
_AUTO_MODE_KWS = ("循迹", "巡线", "寻迹", "避障", "自动避障", "auto_line", "auto_avoid")
_VISION_TRACK_KWS = ("追踪", "跟踪", "跟随", "track")
_ROTATE_HINT_RE = re.compile(r"\d+度|调头|转圈|转身|向后转")
_DUR_HINT_RE = re.compile(r"\d+(?:\.\d+)?秒|半秒")
_ANGLE_OR_ROT_RE = re.compile(r"\d+(?:度|°)|调头|掉头|转圈|转一圈|转身|向后转|半圈|一圈")

_LEFT_KWS = ("左转", "左旋", "左偏", "向左", "往左", "朝左", "偏左", "左拐", "左移", "左侧", "左边", "左方", "左前方", "左后方")
_RIGHT_KWS = ("右转", "右旋", "右偏", "向右", "往右", "朝右", "偏右", "右拐", "右移", "右侧", "右边", "右方", "右前方", "右后方")
_GIMBAL_UP_KWS = ("抬头", "抬高", "上抬", "上移", "上偏", "上扬", "往上", "向上", "朝上", "偏上", "上方", "右上", "左上", "看上", "仰", "再高", "高一点", "抬起", "抬一点")
_GIMBAL_DOWN_KWS = ("低头", "压低", "下压", "下移", "下偏", "下倾", "往下", "向下", "朝下", "偏下", "下方", "右下", "左下", "看下", "俯视", "俯角", "再低", "低一点")
_GIMBAL_LEFT_KWS = ("左转", "左偏", "左移", "左旋", "向左", "往左", "朝左", "偏左", "左边", "左侧", "左方", "左上", "左下", "看左", "再左", "左一点", "左看")
_GIMBAL_RIGHT_KWS = ("右转", "右偏", "右移", "右旋", "向右", "往右", "朝右", "偏右", "右边", "右侧", "右方", "右上", "右下", "看右", "再右", "右一点", "右看")


def _as_int(v: Any) -> Optional[int]:
    if isinstance(v, bool):
        return None
    if isinstance(v, int):
        return v
    if isinstance(v, float) and math.isfinite(v):
        return int(round(v))
    return None


def _as_float(v: Any) -> Optional[float]:
    if isinstance(v, bool):
        return None
    return float(v) if isinstance(v, (int, float)) and math.isfinite(float(v)) else None


def _clamp_int(v: int, lo: int, hi: int) -> Tuple[int, bool]:
    c = max(lo, min(hi, v))
    return c, c != v


def _clamp_float(v: float, lo: float, hi: float) -> Tuple[float, bool]:
    c = max(lo, min(hi, v))
    return c, abs(c - v) > 1e-9


def is_pure_query_steps(steps: List[Dict[str, Any]]) -> bool:
    return bool(steps) and all(isinstance(s, dict) and str(s.get("op") or "").strip().lower() == "query" for s in steps)


def is_immediate_safety_plan(plan: Optional[VoicePlan]) -> bool:
    return bool(plan is not None and plan.ok and len(plan.steps) == 1 and plan.steps[0].get("op") in ("stop", "disarm"))


def _chassis_clauses(norm: str) -> List[str]:
    return [
        c for c, eff in classify_clauses(norm)
        if eff not in ("gimbal", "sonar")
        and not NEG_CHASSIS_RE.search(c)
        and not any(k in c for k in PERIPHERAL_SUBJECT_KWS)
        and any(k in c for k in (*CHASSIS_SUBJECT_KWS, *CHASSIS_MOTION_HINT_KWS))
    ]


def _allows_chassis_motion(norm: str) -> bool:
    if not norm or not any(k in norm for k in PERIPHERAL_SUBJECT_KWS):
        return True
    return any(any(k in c for k in CHASSIS_SUBJECT_KWS) for c in _chassis_clauses(norm))


def _dir_hint(clause: str) -> Optional[str]:
    hl, hr = any(k in clause for k in _LEFT_KWS), any(k in clause for k in _RIGHT_KWS)
    return "left" if (hl and not hr) else ("right" if (hr and not hl) else None)


def _gimbal_dir_hints(clause: str) -> Tuple[Optional[str], Optional[str]]:
    hu, hd = any(k in clause for k in _GIMBAL_UP_KWS), any(k in clause for k in _GIMBAL_DOWN_KWS)
    hl, hr = any(k in clause for k in _GIMBAL_LEFT_KWS), any(k in clause for k in _GIMBAL_RIGHT_KWS)
    return ("up" if (hu and not hd) else ("down" if (hd and not hu) else None)), (
        "left" if (hl and not hr) else ("right" if (hr and not hl) else None)
    )


def _current_gimbal(snap: Dict[str, Any]) -> Tuple[int, int]:
    def_p, def_y = default_gimbal_center(snap.get("fw_caps"))
    tel = snap.get("telemetry") or {}
    rp = _as_int(tel.get("gimbal_pitch_deg", pgen.ANGLE_INVALID))
    ry = _as_int(tel.get("gimbal_yaw_deg", pgen.ANGLE_INVALID))
    return (rp if (rp is not None and 0 <= rp <= 180) else def_p), (ry if (ry is not None and 0 <= ry <= 180) else def_y)


def check_pre_llm_gate(
    norm_text: str,
    snap: Dict[str, Any],
    *,
    auto_arm: bool = False,
    normalized: Optional[NormalizedText] = None,
) -> Optional[str]:
    """进入 LLM 前的 0ms 状态/能力/权限拦截门控（返回拒答文案或 None）。"""
    if not snap.get("connected"):
        return "尚未连接小车，无法执行指令"
    norm = (normalized.norm if normalized is not None else normalize_text(norm_text).norm).strip().lower()
    if not norm:
        return None

    caps, vis, tel = caps_ui_state(snap), vision_ui_state(snap), (snap.get("telemetry") or {})
    is_unlock = is_failsafe_unlock_phrase(norm)
    has_relinquish = any(k in norm for k in _RELINQUISH_KWS)
    has_vision = any(k in norm for k in VISION_SUBJECT_KWS)
    has_gimbal = any(k in norm for k in GIMBAL_SUBJECT_KWS)
    has_sonar = any(k in norm for k in SONAR_SUBJECT_KWS)
    has_steer = any(k in norm for k in _STEER_GATE_KWS)
    has_mode = any(k in norm for k in CHASSIS_MODE_KWS)
    has_offboard = any(k in norm for k in ("offboard", "外部控制", "板外"))
    has_reset_yaw = any(k in norm for k in _IMU_KWS) and any(v in norm for v in _RESET_VERBS)
    has_extra = any(k in norm for k in _DIRECT_EXTRA_KWS) and ("跟踪器" not in norm and "追踪器" not in norm)

    ch_clauses = _chassis_clauses(norm)
    has_motion = bool(ch_clauses)
    has_auto = any(k in norm for k in _AUTO_MODE_KWS)
    has_vis_track = any(k in norm for k in _VISION_TRACK_KWS) and not has_relinquish and "跟踪器" not in norm and "追踪器" not in norm
    has_rot = any(_ROTATE_HINT_RE.search(c) and not _DUR_HINT_RE.search(c) for c in ch_clauses)
    has_direct = has_motion or has_gimbal or has_sonar or has_steer or has_mode or has_extra or has_reset_yaw or is_unlock

    if vis["vision_owned"] and not has_relinquish and has_direct:
        return "视觉追踪中，请先说“别跟了”再直控小车"
    if tel.get("failsafe") and not is_unlock and (has_motion or has_offboard or has_auto or has_vis_track):
        return FAILSAFE_REJECT_MSG
    if has_vision and not has_direct and not has_relinquish and not (vis["is_udp"] and vis["has_vision"]):
        return "仅 UDP 连接树莓派且启用视觉插件时支持视觉指令"

    for cond, cap_ok, msg in (
        (has_motion or has_offboard or is_unlock, caps["offboard"], "当前固件未启用 Offboard 能力 (CAP_OFFBOARD=0)"),
        (has_gimbal, caps["gimbal"], "当前固件未装配二维云台 (CAP_GIMBAL=0)"),
        (has_sonar, caps["sonar_servo"], "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)"),
        (has_steer, caps["steer_servo"], "当前车型无前轮转向舵机 (CAP_STEER_SERVO=0)，固定差速"),
        (has_rot, caps["imu"], "当前固件未装配 IMU (CAP_IMU=0)，无法执行定角旋转"),
        (has_rot, bool(tel.get("imu_ok", False)), "IMU 未就绪或故障 (imu_ok=False)，无法执行定角旋转"),
        (has_reset_yaw, caps["imu"], "当前固件未装配 IMU (CAP_IMU=0)，无法重置偏航角"),
        (has_reset_yaw, bool(tel.get("imu_ok", False)), "IMU 未就绪或故障 (imu_ok=False)，无法重置偏航角"),
    ):
        if cond and not cap_ok:
            return msg

    if has_motion and not auto_arm and not has_offboard and not is_unlock:
        if not (tel.get("mode") == pgen.MODE_OFFBOARD and tel.get("armed") and snap.get("uart_drive")):
            return "当前未武装或非 Offboard 保活态，请先点击 Offboard+Arm 或开启自动武装"
    if tel.get("obstacle") and has_motion:
        if all(any(k in c for k in _FORWARD_KWS) and not any(k in c for k in _REV_OR_TURN_KWS) for c in ch_clauses):
            return "前方遇障已拦截前进，请倒车或原地转向脱困"
    return None


class SafetyValidator:
    """统一静态校验 + 双向主体/方向守卫 + 虚拟状态推演 + 室内硬限幅。"""

    def __init__(self, limits: Optional[VoiceLimits] = None) -> None:
        self.limits = limits or VoiceLimits()

    def validate(
        self,
        plan: VoicePlan,
        snap: Dict[str, Any],
        *,
        raw_text: str = "",
        auto_arm: bool = False,
        normalized: Optional[NormalizedText] = None,
    ) -> Tuple[bool, List[Dict[str, Any]], str, bool]:
        def _rej(msg: str) -> Tuple[bool, List[Dict[str, Any]], str, bool]:
            return False, [], msg, False

        pure_query = bool(plan.ok and is_pure_query_steps(plan.steps))
        if not pure_query and not snap.get("connected"):
            return _rej("尚未连接小车，无法执行指令")
        if not plan.ok:
            return _rej(plan.reason or "不支持或无法理解该指令")
        if not plan.steps:
            return _rej(plan.reason or "未解析出可执行步骤")
        if len(plan.steps) > self.limits.max_steps:
            return _rej(f"指令步骤过多（最多 {self.limits.max_steps} 步）")

        caps, vis, tel = caps_ui_state(snap), vision_ui_state(snap), (snap.get("telemetry") or {})
        eff_vis_owned = bool(vis["vision_owned"])
        eff_mode = int(tel.get("mode", 0))
        eff_armed = bool(tel.get("armed", False))
        eff_fs = bool(tel.get("failsafe", False))
        eff_obs = bool(tel.get("obstacle", False))
        eff_uart = bool(snap.get("uart_drive", False))
        eff_stat = bool(caps["stationary"])
        virt_p, virt_y = _current_gimbal(snap)
        raw_sonar = _as_int(tel.get("sonar_deg"))
        virt_sonar = raw_sonar if (raw_sonar is not None and 0 <= raw_sonar <= 180) else SONAR_CENTER
        virt_level = _as_int(snap.get("level", tel.get("level", 40)))
        virt_level = 40 if virt_level is None else virt_level

        def _check_arm() -> Tuple[Optional[bool], str]:
            nonlocal eff_mode, eff_armed, eff_uart
            need = not (eff_mode == pgen.MODE_OFFBOARD and eff_armed and eff_uart)
            if need:
                if not auto_arm:
                    return None, "当前未武装或非 Offboard 保活态，请先点击 Offboard+Arm 或开启自动武装"
                eff_mode, eff_armed, eff_uart = pgen.MODE_OFFBOARD, True, True
            return need, ""

        check_text = (normalized.norm if normalized is not None else (normalize_text(raw_text).norm if raw_text else "")) or str(raw_text or "").lower()
        ch_clauses = _chassis_clauses(check_text) if check_text else []
        turn_clauses = [c for c in ch_clauses if _dir_hint(c) is not None]
        gm_clauses = [c for c, eff in classify_clauses(check_text) if eff == "gimbal"] if check_text else []
        gm_dir_clauses = [c for c in gm_clauses if _gimbal_dir_hints(c) != (None, None)]
        gm_rel_total = sum(
            1 for s in plan.steps
            if isinstance(s, dict) and str(s.get("op") or "").strip().lower() == "gimbal"
            and any((_as_int(s.get(k)) or 0) > 0 for k in ("up", "down", "left", "right"))
        )
        ch_idx = trn_idx = gm_rel_idx = 0

        ctx_subj = plan.context_subject if plan.source == "fastpath" else ""
        exp_track = (not check_text) or any(k in check_text for k in TRACK_MODE_PHRASES)
        exp_gimbal = (not check_text) or (ctx_subj == "gimbal") or any(k in check_text for k in GIMBAL_SUBJECT_KWS)
        exp_sonar = (not check_text) or (ctx_subj == "sonar") or any(k in check_text for k in SONAR_SUBJECT_KWS)
        exp_vision = (not check_text) or any(k in check_text for k in VISION_SUBJECT_KWS)
        vis_only_text = bool(check_text) and any(k in check_text for k in VISION_ONLY_KWS) and not any(k in check_text for k in CHASSIS_MODE_KWS)
        has_vis_step = any(isinstance(s, dict) and str(s.get("op") or "").strip().lower() == "vision" for s in plan.steps)

        out: List[Dict[str, Any]] = []
        total_drive_s = 0.0
        clamped = False

        for raw_step in plan.steps:
            if not isinstance(raw_step, dict):
                return _rej("步骤格式非法")
            op = str(raw_step.get("op") or "").strip().lower()
            if op not in VALID_OPS:
                return _rej(f"不支持的操作类型: {op}")

            if op == "mode" and vis_only_text:
                if has_vis_step:
                    continue
                return _rej("仅请求切换视觉模式，已拦截误改底盘模式")

            if op == "query":
                topic = str(raw_step.get("topic") or "overview").strip().lower()
                if topic not in VALID_QUERY_TOPICS:
                    return _rej(f"不支持的查询主题: {topic}")
                out.append({"op": "query", "topic": topic})
                continue

            if op in ("stop", "disarm"):
                out.append({"op": op})
                eff_vis_owned = eff_armed = eff_uart = False
                eff_stat = True
                if op == "stop":
                    eff_fs = True
                    virt_p, virt_y = default_gimbal_center(snap.get("fw_caps"))
                continue

            if op == "wait":
                dur_raw = _as_float(raw_step.get("duration_s"))
                dur, c = _clamp_float(0.5 if dur_raw is None else dur_raw, self.limits.min_wait_s, self.limits.max_wait_s)
                clamped = clamped or c
                out.append({"op": "wait", "duration_s": round(dur, 2)})
                continue

            if op == "vision":
                if not exp_vision:
                    return _rej("未指定视觉相关指令，已拦截误触视觉模式")
                if not (vis["is_udp"] and vis["has_vision"]):
                    return _rej("仅 UDP 连接树莓派且启用视觉插件时支持视觉指令")
                vmode = str(raw_step.get("vision_mode") or "").strip().lower()
                tmode = str(raw_step.get("track_mode") or "").strip().lower()
                if vmode and vmode not in VALID_VISION_MODES:
                    return _rej(f"非法视觉模式: {vmode}")
                if tmode and tmode not in VALID_TRACK_MODES:
                    return _rej(f"非法追踪方式: {tmode}")
                if tmode and not exp_track:
                    tmode = ""
                reset_tr = bool(raw_step.get("reset_tracker", False))
                if not (vmode or tmode or reset_tr):
                    return _rej("未指定有效的视觉模式或操作")
                if (vmode in ("detect", "track") or tmode or reset_tr) and not vis["has_detector"]:
                    return _rej("树莓派未加载检测模型，仅支持纯图传")
                if vmode == "track" and not caps["offboard"]:
                    return _rej("当前固件未启用 Offboard，无法开启视觉追踪")
                if vmode == "track" and eff_fs:
                    return _rej(FAILSAFE_REJECT_MSG)
                step: Dict[str, Any] = {"op": "vision"}
                if vmode:
                    step["vision_mode"] = vmode
                if tmode:
                    step["track_mode"] = tmode
                if reset_tr:
                    step["reset_tracker"] = True
                out.append(step)
                if vmode == "track":
                    eff_vis_owned, eff_uart = True, False
                elif vmode in ("stream", "detect"):
                    eff_vis_owned = eff_armed = eff_uart = False
                    eff_stat = True
                if reset_tr:
                    virt_p, virt_y = default_gimbal_center(snap.get("fw_caps"))
                continue

            if eff_vis_owned:
                return _rej("视觉追踪中，请先说“别跟了”再直控小车")

            if op == "drive":
                if not _allows_chassis_motion(check_text):
                    return _rej("原句包含云台/声呐词，已拦截误触底盘移动")
                if not caps["offboard"]:
                    return _rej("当前固件未启用 Offboard 能力 (CAP_OFFBOARD=0)")
                if eff_fs:
                    return _rej(FAILSAFE_REJECT_MSG)
                need_arm, arm_err = _check_arm()
                if arm_err:
                    return _rej(arm_err)
                thr, c1 = _clamp_int(_as_int(raw_step.get("throttle")) or 0, -self.limits.max_reverse_throttle, self.limits.max_forward_throttle)
                trn, c2 = _clamp_int(_as_int(raw_step.get("turn")) or 0, -self.limits.max_turn, self.limits.max_turn)
                if thr > 0 and eff_obs:
                    return _rej("前方遇障已拦截前进，请倒车或原地转向脱困")
                if trn != 0 and turn_clauses:
                    cd = _dir_hint(turn_clauses[min(trn_idx, len(turn_clauses) - 1)])
                    trn_idx += 1
                    if (cd == "left" and trn > 0) or (cd == "right" and trn < 0):
                        return _rej(f"原句方向为{'左转' if cd == 'left' else '右转'}，已拦截反向转向")
                ch_idx += 1
                dur_raw = _as_float(raw_step.get("duration_s"))
                max_dur = self.limits.max_reverse_duration_s if thr < 0 else self.limits.max_duration_s
                dur, c3 = _clamp_float(1.0 if dur_raw is None else dur_raw, self.limits.min_duration_s, max_dur)
                clamped = clamped or c1 or c2 or c3
                total_drive_s += dur
                if total_drive_s > self.limits.max_total_drive_s + 1e-9:
                    return _rej(f"累计移动时长超过上限({self.limits.max_total_drive_s:g}s)")
                step = {"op": "drive", "throttle": thr, "turn": trn, "duration_s": round(dur, 2)}
                if need_arm:
                    step["auto_arm"] = True
                out.append(step)
                if thr < 0 or (thr == 0 and trn != 0):
                    eff_obs = False
                eff_stat = True
                continue

            if op == "rotate":
                if not _allows_chassis_motion(check_text):
                    return _rej("原句包含云台/声呐词，已拦截误触底盘旋转")
                if check_text:
                    rel_c = ch_clauses[min(ch_idx, len(ch_clauses) - 1)] if ch_clauses else check_text
                    if _DUR_HINT_RE.search(rel_c) and not _ANGLE_OR_ROT_RE.search(rel_c):
                        return _rej("原句指定的是持续时长(秒)而非角度，已拦截误用定角旋转")
                if not caps["offboard"]:
                    return _rej("当前固件未启用 Offboard 能力 (CAP_OFFBOARD=0)")
                if not caps["imu"]:
                    return _rej("当前固件未装配 IMU (CAP_IMU=0)，无法执行定角旋转")
                if not tel.get("imu_ok", False):
                    return _rej("IMU 未就绪或故障 (imu_ok=False)，无法执行定角旋转")
                if eff_fs:
                    return _rej(FAILSAFE_REJECT_MSG)
                need_arm, arm_err = _check_arm()
                if arm_err:
                    return _rej(arm_err)
                lv = 0 if raw_step.get("left_deg") is None else _as_int(raw_step.get("left_deg"))
                rv = 0 if raw_step.get("right_deg") is None else _as_int(raw_step.get("right_deg"))
                if lv is None or rv is None or lv < 0 or rv < 0 or (lv > 0 and rv > 0) or (lv <= 0 and rv <= 0):
                    return _rej("旋转角度参数非法，需指定左转或右转 1..360 正整数")
                if turn_clauses:
                    cd = _dir_hint(turn_clauses[min(trn_idx, len(turn_clauses) - 1)])
                    trn_idx += 1
                    if (cd == "left" and rv > 0) or (cd == "right" and lv > 0):
                        return _rej(f"原句方向为{'左转' if cd == 'left' else '右转'}，已拦截反向转向")
                ch_idx += 1
                deg, c = _clamp_int(lv if lv > 0 else rv, ROTATE_DEG_MIN, ROTATE_DEG_MAX)
                clamped = clamped or c
                total_drive_s += max(self.limits.min_duration_s, deg * (4.0 / 360.0))
                if total_drive_s > self.limits.max_total_drive_s + 1e-9:
                    return _rej(f"累计移动/旋转时长超过上限({self.limits.max_total_drive_s:g}s)")
                step = {"op": "rotate", ("left_deg" if lv > 0 else "right_deg"): deg}
                if need_arm:
                    step["auto_arm"] = True
                out.append(step)
                eff_obs, eff_stat = False, True
                continue

            if op == "drive_dist":
                if not caps["offboard"] or not caps["encoders"]:
                    return _rej("当前固件未启用 Offboard 或编码器，无法执行定距直行")
                if eff_fs:
                    return _rej(FAILSAFE_REJECT_MSG)
                need_arm, arm_err = _check_arm()
                if arm_err:
                    return _rej(arm_err)
                pulses = _as_int(raw_step.get("dist_pulses"))
                if pulses is None or pulses == 0:
                    return _rej("定距脉冲数非法")
                if pulses > 0 and eff_obs:
                    return _rej("前方遇障已拦截前进，请倒车或原地转向脱困")
                step = {
                    "op": "drive_dist",
                    "dist_pulses": max(-100000, min(100000, pulses)),
                    "max_speed_pct": min(self.limits.max_forward_throttle, max(16, _as_int(raw_step.get("max_speed_pct")) or 35)),
                    "hold_heading": bool(raw_step.get("hold_heading", True)) and caps["imu"],
                }
                if need_arm:
                    step["auto_arm"] = True
                out.append(step)
                continue

            if op == "gimbal":
                if not exp_gimbal:
                    return _rej("未指定云台，已拦截误动云台")
                if not caps["gimbal"]:
                    return _rej("当前固件未装配二维云台 (CAP_GIMBAL=0)")
                level_h = bool(raw_step.get("level_horizon", False))
                if not (level_h or any(raw_step.get(k) is not None for k in ("up", "down", "left", "right", "yaw", "pitch"))):
                    return _rej("云台指令缺少方向或角度参数")
                u, d, l, r = (_as_int(raw_step.get(k)) or 0 for k in ("up", "down", "left", "right"))
                if min(u, d, l, r) < 0:
                    return _rej("云台相对微调角度必须为非负整数")
                if (raw_step.get("pitch") is not None or level_h) and (u > 0 or d > 0):
                    return _rej("云台俯仰角不能同时指定绝对值与相对微调")
                if raw_step.get("yaw") is not None and (l > 0 or r > 0):
                    return _rej("云台水平角不能同时指定绝对值与相对微调")
                if any(v > 0 for v in (u, d, l, r)) and check_text:
                    if len(gm_dir_clauses) == gm_rel_total and gm_dir_clauses:
                        gc = gm_dir_clauses[gm_rel_idx]
                    elif gm_rel_total == 1 and gm_dir_clauses:
                        gc = "".join(gm_dir_clauses)
                    elif gm_dir_clauses:
                        gc = gm_dir_clauses[min(gm_rel_idx, len(gm_dir_clauses) - 1)]
                    else:
                        gc = check_text
                    vh, hh = _gimbal_dir_hints(gc)
                    for bad, msg in (
                        (vh == "down" and u > 0, "原句云台方向为向下，已拦截反向抬头"),
                        (vh == "up" and d > 0, "原句云台方向为向上，已拦截反向低头"),
                        (hh == "right" and l > 0, "原句云台方向为向右，已拦截反向左转"),
                        (hh == "left" and r > 0, "原句云台方向为向左，已拦截反向右转"),
                    ):
                        if bad:
                            return _rej(msg)
                    gm_rel_idx += 1

                tp, ty = virt_p, virt_y
                if level_h:
                    tp = default_gimbal_center(snap.get("fw_caps"))[0]
                if raw_step.get("pitch") is not None:
                    pv = _as_int(raw_step.get("pitch"))
                    if pv is None:
                        return _rej("云台俯仰角参数非法")
                    tp = pv
                if raw_step.get("yaw") is not None:
                    yv = _as_int(raw_step.get("yaw"))
                    if yv is None:
                        return _rej("云台水平角参数非法")
                    ty = yv
                # Pitch- 抬头 / Pitch+ 低头；Yaw- 左转 / Yaw+ 右转
                tp, cp = _clamp_int(tp - u + d, self.limits.pitch_min, self.limits.pitch_max)
                ty, cy = _clamp_int(ty - l + r, self.limits.yaw_min, self.limits.yaw_max)
                clamped = clamped or cp or cy
                virt_p, virt_y = tp, ty
                out.append({"op": "gimbal", "pitch": tp, "yaw": ty})
                continue

            if op == "sonar":
                if not exp_sonar:
                    return _rej("未指定声呐，已拦截误动声呐")
                if not caps["sonar_servo"]:
                    return _rej("当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)")
                delta_r, ang_r = _as_int(raw_step.get("delta")), _as_int(raw_step.get("angle"))
                if delta_r is not None and ang_r is None:
                    ang_r = virt_sonar + delta_r
                if ang_r is None:
                    return _rej("声呐指令缺少角度参数")
                ang, ca = _clamp_int(ang_r, self.limits.sonar_min, self.limits.sonar_max)
                clamped = clamped or ca
                virt_sonar = ang
                out.append({"op": "sonar", "angle": ang})
                continue

            if op == "center":
                target = str(raw_step.get("target") or "all").strip().lower()
                if target not in VALID_CENTER_TARGETS:
                    return _rej(f"非法回中目标: {target}")
                for bad, msg in (
                    (target == "gimbal" and not exp_gimbal, "未指定云台，已拦截误动云台回中"),
                    (target == "sonar" and not exp_sonar, "未指定声呐，已拦截误动声呐回中"),
                    (target == "gimbal" and not caps["gimbal"], "当前固件未装配二维云台 (CAP_GIMBAL=0)"),
                    (target == "sonar" and not caps["sonar_servo"], "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)"),
                    (target == "steering" and not caps["steer_servo"], "当前车型无前轮转向舵机 (CAP_STEER_SERVO=0)"),
                    (target == "all" and not (caps["gimbal"] or caps["sonar_servo"] or caps["steer_servo"]), "当前固件无可回中外设"),
                ):
                    if bad:
                        return _rej(msg)
                if target in ("all", "gimbal"):
                    virt_p, virt_y = default_gimbal_center(snap.get("fw_caps"))
                if target in ("all", "sonar"):
                    virt_sonar = SONAR_CENTER
                out.append({"op": "center", "target": target})
                continue

            if op == "mode":
                cm = str(raw_step.get("chassis_mode") or "").strip().lower()
                if cm not in CHASSIS_MODE_TO_ID:
                    return _rej(f"非法底盘模式: {cm}")
                mid = CHASSIS_MODE_TO_ID[cm]
                if not caps["mode_enabled"].get(mid, False):
                    return _rej(f"当前固件不支持模式: {cm}")
                clear_fs = bool(raw_step.get("clear_failsafe", False))
                if eff_fs and cm in ("auto_line", "auto_avoid"):
                    return _rej(FAILSAFE_REJECT_MSG)
                if cm == "offboard" and eff_fs:
                    if not (clear_fs and plan.source == "fastpath" and bool(check_text) and is_failsafe_unlock_phrase(check_text)):
                        return _rej(FAILSAFE_REJECT_MSG)
                step = {"op": "mode", "chassis_mode": cm}
                if cm == "offboard" and clear_fs and plan.source == "fastpath":
                    step["clear_failsafe"] = True
                out.append(step)
                if cm == "offboard":
                    eff_mode, eff_armed, eff_fs, eff_uart = pgen.MODE_OFFBOARD, True, False, True
                else:
                    eff_mode, eff_armed, eff_uart, eff_stat = mid, False, False, True
                continue

            if op == "steer":
                if not caps["steer_servo"]:
                    return _rej("当前车型无前轮转向舵机 (CAP_STEER_SERVO=0)，固定差速")
                strategy = str(raw_step.get("strategy") or "").strip().lower()
                if strategy not in VALID_STRATEGIES:
                    return _rej(f"非法转向策略: {strategy}")
                if eff_armed and not eff_stat:
                    return _rej("武装行进中禁止切换转向策略，请先停车静止")
                out.append({"op": "steer", "strategy": strategy})
                continue

            if op == "level":
                delta_r, lv_r = _as_int(raw_step.get("delta")), _as_int(raw_step.get("level"))
                if delta_r is not None and lv_r is None:
                    lv_r = virt_level + delta_r
                if lv_r is None:
                    return _rej("速度档指令缺少数值")
                lv, cl = _clamp_int(lv_r, self.limits.level_min, self.limits.level_max)
                clamped = clamped or cl
                virt_level = lv
                out.append({"op": "level", "level": lv})
                continue

            if op == "reset_yaw":
                if not caps["imu"]:
                    return _rej("当前固件未装配 IMU (CAP_IMU=0)，无法重置偏航角")
                if not tel.get("imu_ok", False):
                    return _rej("IMU 未就绪或故障 (imu_ok=False)，无法重置偏航角")
                out.append({"op": "reset_yaw"})
                continue

        if not out:
            return _rej("未解析出可执行步骤")
        return True, out, "", clamped
