"""host/desktop/voice/executor.py — 二次安全校验、极性换算、可打断步骤执行器与统一语音控制器。"""

from __future__ import annotations

import math
import re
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
from .context import DEFAULT_CONTEXT_TTL_S, ShortTermContext
from .normalizer import normalize_text
from .planner import CommandPlanner
from .rule_nlu import detect_clause_subject, parse_rule_nlu, split_clauses
from .schema import (
    CHASSIS_MODE_KWS,
    CHASSIS_MODE_TO_ID,
    CHASSIS_SUBJECT_KWS,
    FAILSAFE_REJECT_MSG,
    GIMBAL_SUBJECT_KWS,
    OP_DOMAIN,
    PERIPHERAL_SUBJECT_KWS,
    ROTATE_DEG_MAX,
    ROTATE_DEG_MIN,
    SONAR_CENTER,
    SONAR_SUBJECT_KWS,
    SUBJECT_REGISTRY,
    TRACK_MODE_PHRASES,
    VALID_CENTER_TARGETS,
    VALID_QUERY_TOPICS,
    VALID_STRATEGIES,
    VALID_TRACK_MODES,
    VALID_VISION_MODES,
    VISION_ONLY_KWS,
    VoiceLimits,
    VoicePlan,
    default_gimbal_center,
    format_step_reply,
    format_steps_reply,
    is_failsafe_unlock_phrase,
)
from .state_gate import check_pre_llm_gate

_MOTION_HINT_KWS = (
    "前进", "往前", "向前", "前行", "直行", "直走", "走两步", "开走",
    "后退", "往后", "向后", "倒车", "退后", "倒退",
    "左转", "右转", "左旋", "右旋", "左偏", "右偏", "转弯", "拐弯", "往左", "往右", "向左", "向右",
    "转圈", "调头", "掉头", "转身", "旋转", "移动",
)

_LEFT_DIR_KWS = ("左转", "左旋", "左偏", "向左", "往左", "左拐", "左前方", "左后方")
_RIGHT_DIR_KWS = ("右转", "右旋", "右偏", "向右", "往右", "右拐", "右前方", "右后方")
_DURATION_TOKEN_RE = re.compile(r"\d+(?:\.\d+)?秒|半秒")
_ANGLE_OR_ROTATE_TOKEN_RE = re.compile(r"\d+(?:度|°)|调头|掉头|转圈|转一圈|转身|向后转|半圈|一圈")


def wrap180(angle_deg: float) -> float:
    """将角度差规约到 (-180.0, 180.0]，兼容 ±180° 与 0~360° 跨界跳变。"""
    d = (float(angle_deg) + 180.0) % 360.0 - 180.0
    return 180.0 if d <= -180.0 else d


def _extract_chassis_clauses(norm_text: str) -> List[str]:
    """基于统一 SUBJECT_REGISTRY 与主体继承，提取属于底盘运动的分句列表。"""
    clauses = split_clauses(norm_text)
    if not clauses:
        return []
    out: List[str] = []
    inherited: Optional[str] = None
    for c in clauses:
        subj = detect_clause_subject(c)
        eff = subj if subj is not None else (inherited if inherited in ("gimbal", "sonar") else None)
        if eff not in ("gimbal", "sonar") and not any(k in c for k in PERIPHERAL_SUBJECT_KWS):
            if any(k in c for k in (*CHASSIS_SUBJECT_KWS, *_MOTION_HINT_KWS)):
                out.append(c)
        inherited = eff if eff is not None else subj
    return out


def _allows_chassis_motion_text(norm_text: str) -> bool:
    """统一底盘运动双向防串台守卫（同时覆盖 drive 与 rotate）：
    原句含云台/声呐词时，仅当存在独立非外设且显式属于底盘运动的分句时放行。
    """
    if not norm_text or not any(k in norm_text for k in PERIPHERAL_SUBJECT_KWS):
        return True
    for c in _extract_chassis_clauses(norm_text):
        if any(k in c for k in CHASSIS_SUBJECT_KWS):
            return True
    return False


def _clause_direction_hint(clause: str) -> Optional[str]:
    has_l = any(k in clause for k in _LEFT_DIR_KWS)
    has_r = any(k in clause for k in _RIGHT_DIR_KWS)
    if has_l and not has_r:
        return "left"
    if has_r and not has_l:
        return "right"
    return None


def _clause_is_duration_only(clause: str) -> bool:
    """判断分句是否明确给出时长(秒)且不含角度/调头/转圈，用于拦截 rotate 幻觉。"""
    return bool(_DURATION_TOKEN_RE.search(clause) and not _ANGLE_OR_ROTATE_TOKEN_RE.search(clause))


def _is_immediate_safety_plan(plan: Optional[VoicePlan]) -> bool:
    return bool(
        plan is not None
        and plan.ok
        and len(plan.steps) == 1
        and plan.steps[0].get("op") in ("stop", "disarm")
    )


def _is_pure_query_steps(steps: List[Dict[str, Any]]) -> bool:
    return bool(steps) and all(
        isinstance(s, dict) and str(s.get("op") or "").strip().lower() == "query"
        for s in steps
    )


_MODE_ID_NAMES = {
    pgen.MODE_RC: "RC",
    pgen.MODE_AUTO_LINE: "AUTO_LINE",
    pgen.MODE_AUTO_AVOID: "AUTO_AVOID",
    pgen.MODE_OFFBOARD: "OFFBOARD",
}
_VISION_MODE_CN = {"track": "视觉追踪", "detect": "仅检测", "stream": "纯图传"}


class QueryResponder:
    """0ms 本地只读状态查询格式化器：直接读取 GroundStation.snapshot()，全程零写动作。"""

    BATTERY_UNSUPPORTED_MSG = "当前固件遥测未接入电池电压检测，无法查询电量"

    @staticmethod
    def _sonar_dir_label(ang: int) -> str:
        if ang >= 160:
            return "正左"
        if ang >= 115:
            return "左前"
        if ang >= 65:
            return "正前"
        if ang >= 25:
            return "右前"
        return "正右"

    @classmethod
    def format(cls, topic: str, snap: Dict[str, Any]) -> str:
        t = str(topic or "overview").strip().lower()
        if t == "battery":
            return cls.BATTERY_UNSUPPORTED_MSG

        connected = bool(snap.get("connected"))
        tel = snap.get("telemetry") or {}
        caps = caps_ui_state(snap)
        vis = vision_ui_state(snap)

        if t == "link":
            if not connected:
                return "当前未连接小车"
            port = snap.get("port") or ("UDP" if snap.get("is_udp") else "串口")
            age = snap.get("telemetry_age_s")
            age_txt = f"遥测正常({float(age):.2f}s前)" if age is not None else "尚未收到遥测"
            ps2_txt = "PS2已连" if tel.get("ps2_ok") else "PS2未连"
            return f"已连接 {port}，{age_txt}，{ps2_txt}"

        if not connected:
            return "当前未连接小车，无法查询实时遥测状态"

        mode_name = str(tel.get("mode_name") or _MODE_ID_NAMES.get(tel.get("mode"), f"M{tel.get('mode', '?')}"))
        armed_txt = "已武装" if tel.get("armed") else "未武装"
        fs_txt = f"，故障锁存({tel.get('failsafe_reason_name', 'FAILSAFE')})" if tel.get("failsafe") else ""
        owner_txt = "视觉" if vis["vision_owned"] else "PC"
        vmode_txt = _VISION_MODE_CN.get(vis["vision_mode"], vis["vision_mode"] or "未启用")

        if t == "mode":
            vis_part = f"，视觉{vmode_txt}" if (vis["is_udp"] and vis["has_vision"]) else ""
            return f"当前底盘模式 {mode_name}（{armed_txt}{fs_txt}），控制权 {owner_txt}{vis_part}"

        if t == "distance":
            raw_dist = tel.get("distance_mm", 0xFFFF)
            dist_val = _as_int(raw_dist)
            if dist_val is None or dist_val >= 0xFFFF or dist_val < 0:
                dist_txt = "前方超声无有效回波（无效读数）"
            else:
                dist_txt = f"前方超声距离 {dist_val}mm（{dist_val / 10.0:.1f}cm）"
            obs_txt = "前方遇障" if tel.get("obstacle") else "无近距障碍"
            ir_mask = int(tel.get("ir_mask", tel.get("ir", 0)) or 0)
            ir_l = bool(ir_mask & 0x01)
            ir_r = bool(ir_mask & 0x02)
            if ir_l and ir_r:
                ir_txt = "左右红外均触发"
            elif ir_l:
                ir_txt = "左红外触发"
            elif ir_r:
                ir_txt = "右红外触发"
            else:
                ir_txt = "左右红外均空闲"
            return f"{dist_txt}，{obs_txt}，{ir_txt}"

        if t == "gimbal":
            if not caps["gimbal"]:
                return "当前固件未装配二维云台 (CAP_GIMBAL=0)"
            if not tel.get("has_ext"):
                return "当前遥测未上报云台角度（无效读数）"
            raw_p = _as_int(tel.get("pitch_deg", pgen.ANGLE_INVALID))
            raw_y = _as_int(tel.get("gimbal_yaw_deg", pgen.ANGLE_INVALID))
            p_ok = raw_p is not None and 0 <= raw_p <= 180
            y_ok = bool(tel.get("has_gimbal_yaw")) and raw_y is not None and 0 <= raw_y <= 180
            if p_ok and y_ok:
                return f"云台当前俯仰 {raw_p}°、水平 {raw_y}°"
            if p_ok:
                return f"云台当前俯仰 {raw_p}°，水平角为无效读数"
            if y_ok:
                return f"云台俯仰角为无效读数，当前水平 {raw_y}°"
            return "云台当前俯仰与水平角均为无效读数"

        if t == "sonar":
            if not caps["sonar_servo"]:
                return "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)"
            raw_s = tel.get("sonar_deg") if tel.get("has_ext") else snap.get("sonar_angle")
            s_val = _as_int(raw_s)
            if s_val is None or not (0 <= s_val <= 180):
                return "声呐舵机当前角度为无效读数"
            return f"声呐舵机当前 {s_val}°（{cls._sonar_dir_label(s_val)}）"

        if t == "imu":
            if not caps["imu"]:
                return "当前固件未装配 IMU (CAP_IMU=0)"
            if not tel.get("imu_ok", False):
                return "IMU 未就绪或故障 (imu_ok=False)，偏航角为无效读数"
            yaw = _as_float(tel.get("yaw_deg"))
            if yaw is None:
                return "IMU 偏航角为无效读数"
            return f"IMU 正常，当前偏航角 {yaw:+.1f}°"

        if t == "speed":
            lvl = snap.get("level", tel.get("level", 0))
            st_flag = caps["steer_strategy"]
            steer_txt = "阿克曼(AK)" if st_flag is True else ("差速(AR)" if st_flag is False else "未知")
            cl = bool(tel.get("closed_loop", snap.get("closed_loop", False)))
            sl = int(tel.get("speed_l", 0) or 0)
            sr = int(tel.get("speed_r", 0) or 0)
            return f"速度档 {lvl}，转向策略 {steer_txt}，速度闭环{'开' if cl else '关'}，当前轮速 {sl}/{sr}"

        # overview（汇总状态）
        raw_dist = _as_int(tel.get("distance_mm", 0xFFFF))
        if raw_dist is None or raw_dist >= 0xFFFF or raw_dist < 0:
            dist_brief = "障碍无有效回波"
        else:
            dist_brief = f"障碍{raw_dist}mm"
        raw_p = _as_int(tel.get("pitch_deg", pgen.ANGLE_INVALID))
        raw_y = _as_int(tel.get("gimbal_yaw_deg", pgen.ANGLE_INVALID))
        if tel.get("has_ext") and raw_p is not None and 0 <= raw_p <= 180:
            y_part = f"/Y{raw_y}°" if (tel.get("has_gimbal_yaw") and raw_y is not None and 0 <= raw_y <= 180) else "/Y无效"
            gm_brief = f"云台P{raw_p}°{y_part}"
        else:
            gm_brief = "云台无效读数"
        parts = [f"{mode_name}({armed_txt}{fs_txt})", dist_brief, gm_brief]
        if vis["is_udp"] and vis["has_vision"]:
            parts.append(f"视觉{vmode_txt}({owner_txt})")
        return " · ".join(parts)

    @classmethod
    def format_steps(cls, steps: List[Dict[str, Any]], snap: Dict[str, Any]) -> str:
        return "；".join(cls.format(str(s.get("topic") or "overview"), snap) for s in steps)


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
        pure_query = bool(plan.ok and _is_pure_query_steps(plan.steps))
        if not pure_query and not snap.get("connected"):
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
        eff_obstacle = bool(tel.get("obstacle", False))
        eff_uart_drive = bool(snap.get("uart_drive", False))
        eff_stationary = bool(caps["stationary"])
        virt_p, virt_y = _current_gimbal_angles(snap)
        raw_sonar = tel.get("sonar_deg", snap.get("sonar_angle", SONAR_CENTER))
        virt_sonar = int(raw_sonar) if isinstance(raw_sonar, (int, float)) and 0 <= int(raw_sonar) <= 180 else SONAR_CENTER
        raw_level = snap.get("level", 40)
        virt_level = int(raw_level) if isinstance(raw_level, (int, float)) else 40

        out: List[Dict[str, Any]] = []
        total_drive_s = 0.0
        clamped = False
        raw_lower = str(raw_text or "").lower()
        norm_text = normalize_text(raw_text).norm if raw_text else ""
        check_text = norm_text or raw_lower
        chassis_clauses = _extract_chassis_clauses(check_text) if check_text else []
        turning_clauses = [c for c in chassis_clauses if _clause_direction_hint(c) is not None]
        chassis_clause_idx = 0
        turning_clause_idx = 0

        gimbal_kws = SUBJECT_REGISTRY["gimbal"]["keywords"]
        sonar_kws = SUBJECT_REGISTRY["sonar"]["keywords"]
        vision_kws = SUBJECT_REGISTRY["vision"]["keywords"]
        # 仅规则/本地短程上下文可授予外设隐式指代权限，LLM 永远受外设显式关键词硬守卫约束
        ctx_subj = plan.context_subject if plan.source == "fastpath" else ""
        explicit_track_kw = (not check_text) or any(k in check_text for k in TRACK_MODE_PHRASES)
        explicit_gimbal_kw = (not check_text) or (ctx_subj == "gimbal") or any(k in check_text for k in gimbal_kws)
        explicit_sonar_kw = (not check_text) or (ctx_subj == "sonar") or any(k in check_text for k in sonar_kws)
        explicit_vision_kw = (not check_text) or any(k in check_text for k in vision_kws)
        is_vision_only_text = (
            bool(check_text)
            and any(k in check_text for k in VISION_ONLY_KWS)
            and not any(k in check_text for k in CHASSIS_MODE_KWS)
        )
        has_vision_step = any(
            isinstance(s, dict) and str(s.get("op") or "").strip().lower() == "vision"
            for s in plan.steps
        )

        for raw_step in plan.steps:
            if not isinstance(raw_step, dict):
                return False, [], "步骤格式非法", False
            op = str(raw_step.get("op") or "").strip().lower()
            if op not in OP_DOMAIN:
                return False, [], f"不支持的操作类型: {op}", False

            # 不变量 5：原句仅切换视觉模式时，隔离/剥离 LLM 误夹带的底盘 mode（置前于 OwnerVision 判据）
            if op == "mode" and is_vision_only_text:
                if has_vision_step:
                    continue
                return False, [], "仅请求切换视觉模式，已拦截误改底盘模式", False

            if op == "query":
                topic = str(raw_step.get("topic") or "overview").strip().lower()
                if topic not in VALID_QUERY_TOPICS:
                    return False, [], f"不支持的查询主题: {topic}", False
                out.append({"op": "query", "topic": topic})
                continue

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
                if not explicit_vision_kw:
                    return False, [], "未指定视觉相关指令，已拦截误触视觉模式", False
                if not (vis["is_udp"] and vis["has_vision"]):
                    return False, [], "仅 UDP 连接树莓派且启用视觉插件时支持视觉指令", False
                vmode = str(raw_step.get("vision_mode") or "").strip().lower()
                if vmode and vmode not in VALID_VISION_MODES:
                    return False, [], f"非法视觉模式: {vmode}", False
                tmode = str(raw_step.get("track_mode") or "").strip().lower()
                if tmode and tmode not in VALID_TRACK_MODES:
                    return False, [], f"非法追踪方式: {tmode}", False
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
                # 不变量 2：补齐 drive 外设主体守卫（“云台左转两秒”禁动底盘）
                if not _allows_chassis_motion_text(check_text):
                    return False, [], "原句包含云台/声呐词，已拦截误触底盘移动", False
                if not caps["offboard"]:
                    return False, [], "当前固件未启用 Offboard 能力 (CAP_OFFBOARD=0)", False
                if eff_failsafe:
                    return False, [], FAILSAFE_REJECT_MSG, False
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

                # 前方遇障拦截纯前进（若前序已有倒车/旋转脱困步骤则放行）
                if thr > 0 and eff_obstacle:
                    return False, [], "前方遇障已拦截前进，请倒车或原地转向脱困", False

                # 不变量 6：分句级方向一致校验（含复合句中的转向 drive）
                if trn != 0 and turning_clauses:
                    c_dir = _clause_direction_hint(
                        turning_clauses[min(turning_clause_idx, len(turning_clauses) - 1)]
                    )
                    turning_clause_idx += 1
                    if c_dir == "left" and trn > 0:
                        return False, [], "原句方向为左转，已拦截反向右转", False
                    if c_dir == "right" and trn < 0:
                        return False, [], "原句方向为右转，已拦截反向左转", False
                chassis_clause_idx += 1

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
                if thr < 0 or (thr == 0 and trn != 0):
                    eff_obstacle = False
                eff_stationary = True
                continue

            if op == "rotate":
                # 不变量 2：底盘动作双向防串台
                if not _allows_chassis_motion_text(check_text):
                    return False, [], "原句包含云台/声呐词，已拦截误触底盘旋转", False
                # 不变量 3：时长 vs 角度一致性守卫（“向左拐弯两秒”禁出 rotate）
                if check_text:
                    rel_clause = (
                        chassis_clauses[min(chassis_clause_idx, len(chassis_clauses) - 1)]
                        if chassis_clauses else check_text
                    )
                    if _clause_is_duration_only(rel_clause):
                        return False, [], "原句指定的是持续时长(秒)而非角度，已拦截误用定角旋转", False
                if not caps["offboard"]:
                    return False, [], "当前固件未启用 Offboard 能力 (CAP_OFFBOARD=0)", False
                if not caps["imu"]:
                    return False, [], "当前固件未装配 IMU (CAP_IMU=0)，无法执行定角旋转", False
                if not tel.get("imu_ok", False):
                    return False, [], "IMU 未就绪或故障 (imu_ok=False)，无法执行定角旋转", False
                if eff_failsafe:
                    return False, [], FAILSAFE_REJECT_MSG, False
                need_auto_arm = not (eff_mode == pgen.MODE_OFFBOARD and eff_armed and eff_uart_drive)
                if need_auto_arm:
                    if not auto_arm:
                        return False, [], "当前未武装或非 Offboard 保活态，请先点击 Offboard+Arm 或开启自动武装", False
                    eff_mode = pgen.MODE_OFFBOARD
                    eff_armed = True
                    eff_uart_drive = True

                raw_l = raw_step.get("left_deg")
                raw_r = raw_step.get("right_deg")
                lv = 0
                rv = 0
                if raw_l is not None:
                    parsed_l = _as_int(raw_l)
                    if parsed_l is None or parsed_l < 0:
                        return False, [], "旋转角度参数非法，需为 1..360 正整数", False
                    lv = parsed_l
                if raw_r is not None:
                    parsed_r = _as_int(raw_r)
                    if parsed_r is None or parsed_r < 0:
                        return False, [], "旋转角度参数非法，需为 1..360 正整数", False
                    rv = parsed_r
                if lv > 0 and rv > 0:
                    return False, [], "旋转步骤不能同时指定左转和右转角度", False
                if lv <= 0 and rv <= 0:
                    return False, [], "旋转角度必须为 1..360 正整数", False

                # 不变量 6：分句级方向一致校验（同时覆盖单句与复合句）
                if turning_clauses:
                    c_dir = _clause_direction_hint(
                        turning_clauses[min(turning_clause_idx, len(turning_clauses) - 1)]
                    )
                    turning_clause_idx += 1
                    if c_dir == "left" and rv > 0:
                        return False, [], "原句方向为左转，已拦截反向右转", False
                    if c_dir == "right" and lv > 0:
                        return False, [], "原句方向为右转，已拦截反向左转", False
                chassis_clause_idx += 1

                if lv > 0:
                    deg, c = _clamp_int(lv, ROTATE_DEG_MIN, ROTATE_DEG_MAX)
                    step = {"op": "rotate", "left_deg": deg}
                else:
                    deg, c = _clamp_int(rv, ROTATE_DEG_MIN, ROTATE_DEG_MAX)
                    step = {"op": "rotate", "right_deg": deg}
                clamped = clamped or c
                if need_auto_arm:
                    step["auto_arm"] = True
                out.append(step)
                eff_obstacle = False
                eff_stationary = True
                continue

            if op == "gimbal":
                # 不变量 1：外设显式授权守卫
                if not explicit_gimbal_kw:
                    return False, [], "未指定云台，已拦截误动云台", False
                if not caps["gimbal"]:
                    return False, [], "当前固件未装配二维云台 (CAP_GIMBAL=0)", False
                level_horizon = bool(raw_step.get("level_horizon", False))
                has_any = level_horizon or any(
                    raw_step.get(k) is not None for k in ("up", "down", "left", "right", "yaw", "pitch")
                )
                if not has_any:
                    return False, [], "云台指令缺少方向或角度参数", False

                # 不变量 4：云台绝对角与相对微调互斥校验
                up_raw = _as_int(raw_step.get("up")) or 0
                down_raw = _as_int(raw_step.get("down")) or 0
                left_raw = _as_int(raw_step.get("left")) or 0
                right_raw = _as_int(raw_step.get("right")) or 0
                if (raw_step.get("pitch") is not None or level_horizon) and (up_raw > 0 or down_raw > 0):
                    return False, [], "云台俯仰角不能同时指定绝对值与相对微调", False
                if raw_step.get("yaw") is not None and (left_raw > 0 or right_raw > 0):
                    return False, [], "云台水平角不能同时指定绝对值与相对微调", False

                target_p, target_y = virt_p, virt_y
                if level_horizon:
                    target_p = default_gimbal_center(snap.get("fw_caps"))[0]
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
                up = max(0, up_raw)
                down = max(0, down_raw)
                left = max(0, left_raw)
                right = max(0, right_raw)
                target_p = target_p - up + down
                target_y = target_y - left + right

                target_p, cp = _clamp_int(target_p, self.limits.pitch_min, self.limits.pitch_max)
                target_y, cy = _clamp_int(target_y, self.limits.yaw_min, self.limits.yaw_max)
                clamped = clamped or cp or cy
                virt_p, virt_y = target_p, target_y
                out.append({"op": "gimbal", "pitch": target_p, "yaw": target_y})
                continue

            if op == "sonar":
                # 不变量 1：外设显式授权守卫
                if not explicit_sonar_kw:
                    return False, [], "未指定声呐，已拦截误动声呐", False
                if not caps["sonar_servo"]:
                    return False, [], "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)", False
                delta_raw = _as_int(raw_step.get("delta"))
                ang_raw = _as_int(raw_step.get("angle"))
                if delta_raw is not None and ang_raw is None:
                    ang_raw = virt_sonar + delta_raw
                if ang_raw is None:
                    return False, [], "声呐指令缺少角度参数", False
                ang, ca = _clamp_int(ang_raw, self.limits.sonar_min, self.limits.sonar_max)
                clamped = clamped or ca
                virt_sonar = ang
                out.append({"op": "sonar", "angle": ang})
                continue

            if op == "center":
                target = str(raw_step.get("target") or "all").strip().lower()
                if target not in VALID_CENTER_TARGETS:
                    return False, [], f"非法回中目标: {target}", False
                # 不变量 1：无云台/声呐词禁出 center(gimbal) / center(sonar)
                if target == "gimbal" and not explicit_gimbal_kw:
                    return False, [], "未指定云台，已拦截误动云台回中", False
                if target == "sonar" and not explicit_sonar_kw:
                    return False, [], "未指定声呐，已拦截误动声呐回中", False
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
                if target in ("all", "sonar"):
                    virt_sonar = SONAR_CENTER
                out.append({"op": "center", "target": target})
                continue

            if op == "mode":
                cm = str(raw_step.get("chassis_mode") or "").strip().lower()
                if cm not in CHASSIS_MODE_TO_ID:
                    return False, [], f"非法底盘模式: {cm}", False
                mid = CHASSIS_MODE_TO_ID[cm]
                if not caps["mode_enabled"].get(mid, False):
                    return False, [], f"当前固件不支持模式: {cm}", False
                clear_fs = bool(raw_step.get("clear_failsafe", False))
                # 决策 1-B：Failsafe 锁存期间严禁普通 mode:offboard 或 LLM 输出清锁，仅放行规则层精确匹配的专用清锁口令
                if cm == "offboard" and eff_failsafe:
                    authorized_unlock = (
                        clear_fs
                        and plan.source == "fastpath"
                        and bool(check_text)
                        and is_failsafe_unlock_phrase(check_text)
                    )
                    if not authorized_unlock:
                        return False, [], FAILSAFE_REJECT_MSG, False
                step = {"op": "mode", "chassis_mode": cm}
                if cm == "offboard" and clear_fs and plan.source == "fastpath":
                    step["clear_failsafe"] = True
                out.append(step)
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
                delta_raw = _as_int(raw_step.get("delta"))
                lv_raw = _as_int(raw_step.get("level"))
                if delta_raw is not None and lv_raw is None:
                    lv_raw = virt_level + delta_raw
                if lv_raw is None:
                    return False, [], "速度档指令缺少数值", False
                lv, cl = _clamp_int(lv_raw, self.limits.level_min, self.limits.level_max)
                clamped = clamped or cl
                virt_level = lv
                out.append({"op": "level", "level": lv})
                continue

            if op == "reset_yaw":
                if not caps["imu"]:
                    return False, [], "当前固件未装配 IMU (CAP_IMU=0)，无法重置偏航角", False
                if not tel.get("imu_ok", False):
                    return False, [], "IMU 未就绪或故障 (imu_ok=False)，无法重置偏航角", False
                out.append({"op": "reset_yaw"})
                continue

        if not out:
            return False, [], "未解析出可执行步骤", False

        return True, out, "", clamped


class StepExecutor:
    """单工可打断步骤执行器：建立在 GroundStation 150ms 保活之上，支持 50ms 切片监控与障碍中止。"""

    def __init__(
        self,
        gs: Any,
        *,
        limits: Optional[VoiceLimits] = None,
        slice_s: float = 0.05,
        drive_stale_s: float = 0.8,
        rotate_timeout_s: float = 18.0,
        rotate_no_progress_s: float = 1.2,
        rotate_stale_s: float = 0.6,
        rotate_settle_s: float = 0.16,
        rotate_max_pulses: int = 10,
    ) -> None:
        self.gs = gs
        self.limits = limits or VoiceLimits()
        self.slice_s = max(0.01, float(slice_s))
        self.drive_stale_s = max(0.1, float(drive_stale_s))
        self.rotate_timeout_s = max(0.1, float(rotate_timeout_s))
        self.rotate_no_progress_s = max(0.1, float(rotate_no_progress_s))
        self.rotate_stale_s = max(0.1, float(rotate_stale_s))
        self.rotate_settle_s = max(0.02, float(rotate_settle_s))
        self.rotate_max_pulses = max(1, int(rotate_max_pulses))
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

    @staticmethod
    def _format_abort_reply(step_idx: int, total: int, done_labels: List[str], reason: str) -> str:
        if total <= 1:
            return reason
        if done_labels:
            return f"已完成 {len(done_labels)}/{total} 步（{' → '.join(done_labels)}），第 {step_idx + 1} 步中止：{reason}"
        return f"第 1/{total} 步中止：{reason}"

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
            self._exec_gen += 1
            gen = self._exec_gen
            self._cancel_evt.set()
            evt = threading.Event()
            self._cancel_evt = evt
            self._running = True

        total = len(steps)
        executed = 0
        done_labels: List[str] = []
        relinquished_vision = False

        def _abort(step_idx: int, reason: str, status: str = "aborted") -> ExecutionResult:
            self._safe_zero_drive()
            return ExecutionResult(
                ok=False,
                reply=self._format_abort_reply(step_idx, total, done_labels, reason),
                status=status,
                source=source,
                latency_ms=latency_ms,
                steps=steps,
                executed_steps=executed,
                clamped=clamped,
            )

        try:
            for idx, step in enumerate(steps):
                if self._is_cancelled(gen, evt):
                    return _abort(idx, "指令已取消", status="cancelled")
                op = step["op"]
                step_label = format_step_reply(step)
                if on_progress is not None:
                    try:
                        on_progress(idx + 1, total, step_label)
                    except Exception:
                        pass

                if op == "stop":
                    self.gs.emergency_stop()
                    executed += 1
                    done_labels.append(step_label)
                    relinquished_vision = True
                    continue

                if op == "disarm":
                    self.gs.set_ready(False)
                    executed += 1
                    done_labels.append(step_label)
                    relinquished_vision = True
                    continue

                if op == "wait":
                    deadline = time.monotonic() + float(step["duration_s"])
                    while True:
                        if self._is_cancelled(gen, evt):
                            return _abort(idx, "指令已取消", status="cancelled")
                        rem = deadline - time.monotonic()
                        if rem <= 0:
                            break
                        evt.wait(min(self.slice_s, rem))
                    executed += 1
                    done_labels.append(step_label)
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
                    done_labels.append(step_label)
                    continue

                # 若前一步刚刚退出视觉追踪，等待短暂退权收敛后再发直控命令
                if relinquished_vision:
                    self._wait_for_pc_owner(gen, evt, timeout_s=0.5)
                    relinquished_vision = False

                snap_now = self.gs.snapshot()
                if vision_ui_state(snap_now)["vision_owned"]:
                    return _abort(idx, "视觉追踪接管中，已中止后续动作", status="aborted")

                if op == "drive":
                    if step.get("auto_arm"):
                        if not self.gs.enter_link_and_arm():
                            return _abort(idx, "自动进入 Offboard+Arm 失败", status="aborted")
                        if not self._wait_for_offboard_armed(gen, evt, timeout_s=1.0):
                            return _abort(idx, "等待 Offboard+Arm 遥测确认超时", status="aborted")

                    thr = int(step["throttle"])
                    trn = int(step["turn"])
                    dur = float(step["duration_s"])
                    abort_reason = self._run_drive_step(gen, evt, thr, trn, dur)
                    if abort_reason is not None:
                        st = "cancelled" if abort_reason == "指令已取消" else "aborted"
                        return _abort(idx, abort_reason, status=st)
                    executed += 1
                    done_labels.append(step_label)
                    continue

                if op == "rotate":
                    if step.get("auto_arm"):
                        if not self.gs.enter_link_and_arm():
                            return _abort(idx, "自动进入 Offboard+Arm 失败", status="aborted")
                        if not self._wait_for_offboard_armed(gen, evt, timeout_s=1.0):
                            return _abort(idx, "等待 Offboard+Arm 遥测确认超时", status="aborted")

                    if "left_deg" in step:
                        direction, target_deg = "left", int(step["left_deg"])
                    else:
                        direction, target_deg = "right", int(step["right_deg"])
                    abort_reason = self._run_rotate_step(gen, evt, direction, target_deg)
                    if abort_reason is not None:
                        st = "cancelled" if abort_reason == "指令已取消" else "aborted"
                        return _abort(idx, abort_reason, status=st)
                    executed += 1
                    done_labels.append(step_label)
                    continue

                if op == "gimbal":
                    self.gs.set_gimbal_angle(int(step["pitch"]), int(step["yaw"]))
                    executed += 1
                    done_labels.append(step_label)
                    continue

                if op == "sonar":
                    self.gs.set_sonar_angle(int(step["angle"]))
                    executed += 1
                    done_labels.append(step_label)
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
                    done_labels.append(step_label)
                    continue

                if op == "mode":
                    cm = step["chassis_mode"]
                    if cm == "offboard":
                        if not self.gs.enter_link_and_arm():
                            return _abort(idx, "进入 Offboard+Arm 失败", status="aborted")
                        self._wait_for_offboard_armed(gen, evt, timeout_s=1.0)
                    else:
                        self.gs.set_mode(CHASSIS_MODE_TO_ID[cm])
                    executed += 1
                    done_labels.append(step_label)
                    continue

                if op == "steer":
                    self.gs.set_steer_strategy(step["strategy"] == "ak")
                    executed += 1
                    done_labels.append(step_label)
                    continue

                if op == "level":
                    self.gs.set_level(int(step["level"]))
                    executed += 1
                    done_labels.append(step_label)
                    continue

                if op == "reset_yaw":
                    self.gs.reset_yaw()
                    executed += 1
                    done_labels.append(step_label)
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
            self._safe_zero_drive()
            return ExecutionResult(
                ok=False,
                reply=self._format_abort_reply(executed, total, done_labels, f"执行异常: {exc}"),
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
        """执行单个 drive 步骤，50ms 切片监控取消/Failsafe/离态/遥测断流/前向遇障，结束必归零停车。"""
        snap = self.gs.snapshot()
        tel = snap.get("telemetry") or {}
        if tel.get("failsafe") or tel.get("mode") != pgen.MODE_OFFBOARD or not tel.get("armed") or not snap.get("uart_drive"):
            return "未处于 Offboard+Armed 保活态，已中止移动"
        if throttle > 0 and tel.get("obstacle"):
            return "前方遇障已停车"
        init_age = snap.get("telemetry_age_s")
        if init_age is not None and float(init_age) > self.drive_stale_s:
            return "遥测断流，已中止移动"

        start_mono = time.monotonic()
        deadline = start_mono + duration_s
        last_rx_count = snap.get("telemetry_rx_count")
        last_rx_mono = start_mono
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
                now = time.monotonic()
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
                rx_count = snap.get("telemetry_rx_count")
                if rx_count is not None and rx_count != last_rx_count:
                    last_rx_count = rx_count
                    last_rx_mono = now
                age = snap.get("telemetry_age_s")
                if (age is not None and float(age) > self.drive_stale_s) or (
                    rx_count is not None and (now - last_rx_mono) > self.drive_stale_s
                ):
                    return "遥测断流，已中止移动"
                if throttle > 0 and tel.get("obstacle"):
                    return "前方遇障已停车"
        finally:
            self._safe_zero_drive()

    def _run_rotate_step(
        self, gen: int, evt: threading.Event, direction: str, target_deg: int
    ) -> Optional[str]:
        """基于 IMU yaw_deg 的原地定角闭环旋转（大误差连续慢转 + <=20° 短脉冲微调）。"""
        snap = self.gs.snapshot()
        tel = snap.get("telemetry") or {}
        caps = caps_ui_state(snap)
        if not snap.get("connected"):
            return "连接已断开，已中止旋转"
        if vision_ui_state(snap)["vision_owned"]:
            return "视觉已接管控制权，已中止旋转"
        if tel.get("failsafe"):
            return f"触发故障保护({tel.get('failsafe_reason_name', 'FAILSAFE')})，已中止旋转"
        if tel.get("mode") != pgen.MODE_OFFBOARD or not tel.get("armed") or not snap.get("uart_drive"):
            return "未处于 Offboard+Armed 保活态，已中止旋转"
        if not caps["imu"]:
            return "当前固件未装配 IMU (CAP_IMU=0)，无法执行定角旋转"
        if not tel.get("imu_ok", False):
            return "IMU 未就绪或故障 (imu_ok=False)，无法执行定角旋转"
        init_age = snap.get("telemetry_age_s")
        if init_age is not None and float(init_age) > self.rotate_stale_s:
            return "遥测断流，已中止旋转"

        lim = self.limits
        yaw_left_sign = 1 if int(lim.yaw_left_sign) >= 0 else -1
        tol = max(0.2, float(lim.rotate_tol_deg))
        max_turn = max(1, int(lim.max_turn))
        spot_turn = max(1, min(int(lim.rotate_spot_turn), max_turn))
        pulse_min_turn = max(1, min(int(lim.rotate_pulse_min_turn), max_turn))
        pulse_base_s = max(0.03, float(lim.rotate_pulse_ms) / 1000.0)
        fine_band_deg = 20.0

        # dir_sign=+1 表示左转目标（cmd turn<0），-1 表示右转目标（cmd turn>0）
        dir_sign = 1 if direction == "left" else -1
        cmd_turn_sign = -dir_sign
        expected_yaw_sign = dir_sign * yaw_left_sign

        start_mono = time.monotonic()
        hard_timeout = min(self.rotate_timeout_s, max(4.0, target_deg / 20.0 + 4.0))
        hard_deadline = start_mono + hard_timeout

        prev_yaw = float(tel.get("yaw_deg", 0.0))
        turned_deg = 0.0
        err_deg = float(target_deg)
        best_abs_err = abs(err_deg)
        last_progress_mono = start_mono
        last_rx_count = snap.get("telemetry_rx_count")
        last_rx_mono = start_mono
        reverse_guard_deg = max(8.0, tol * 3.0)

        def _poll() -> Optional[str]:
            nonlocal prev_yaw, turned_deg, err_deg, best_abs_err
            nonlocal last_progress_mono, last_rx_count, last_rx_mono
            if self._is_cancelled(gen, evt):
                return "指令已取消"
            now = time.monotonic()
            s = self.gs.snapshot()
            t = s.get("telemetry") or {}
            if not s.get("connected"):
                return "连接已断开，已中止旋转"
            if vision_ui_state(s)["vision_owned"]:
                return "视觉已接管控制权，已中止旋转"
            if t.get("failsafe"):
                return f"触发故障保护({t.get('failsafe_reason_name', 'FAILSAFE')})，已中止旋转"
            if t.get("mode") != pgen.MODE_OFFBOARD or not t.get("armed") or not s.get("uart_drive"):
                return "已退出 Offboard/Armed 状态，已中止旋转"
            if not t.get("imu_ok", False):
                return "IMU 状态异常 (imu_ok=False)，已中止旋转"

            rx_count = s.get("telemetry_rx_count")
            if rx_count is not None and rx_count != last_rx_count:
                last_rx_count = rx_count
                last_rx_mono = now
            age = s.get("telemetry_age_s")
            if (age is not None and float(age) > self.rotate_stale_s) or (
                rx_count is not None and (now - last_rx_mono) > self.rotate_stale_s
            ):
                return "遥测断流，已中止旋转"

            cur_yaw = float(t.get("yaw_deg", prev_yaw))
            step_delta = wrap180(cur_yaw - prev_yaw)
            prev_yaw = cur_yaw
            turned_deg += step_delta * expected_yaw_sign
            err_deg = float(target_deg) - turned_deg

            if abs(err_deg) <= best_abs_err - 0.8:
                best_abs_err = abs(err_deg)
                last_progress_mono = now

            if now >= hard_deadline:
                return "定角旋转超时，已中止"
            if turned_deg < -reverse_guard_deg:
                return "偏航角变化方向与预期相反（请检查 --yaw-left-sign 极性），已中止旋转"
            if (now - last_progress_mono) >= self.rotate_no_progress_s:
                return "旋转无进展（可能卡轮或最小起步 turn 过小），已中止旋转"
            return None

        def _settle_wait() -> Optional[str]:
            """归零停顿，等待底盘停稳并收到新遥测帧。"""
            rx_mark = last_rx_count
            t_start = time.monotonic()
            t_min = t_start + self.rotate_settle_s
            t_max = t_start + max(self.rotate_settle_s, 0.25)
            while True:
                err_msg = _poll()
                if err_msg is not None:
                    return err_msg
                now = time.monotonic()
                got_fresh = (rx_mark is None) or (last_rx_count != rx_mark)
                if now >= t_min and (got_fresh or now >= t_max):
                    return None
                evt.wait(min(self.slice_s, max(0.01, t_max - now)))

        try:
            # 1. 大误差档（>20°）：连续慢转，临近 20° 边界前自动切入点动微调
            if abs(err_deg) > fine_band_deg:
                slow_turn = max(pulse_min_turn, int(round(spot_turn * 0.85)))
                while abs(err_deg) > fine_band_deg:
                    eff_sign = cmd_turn_sign if err_deg > 0 else -cmd_turn_sign
                    mag = spot_turn if abs(err_deg) > 45.0 else min(spot_turn, slow_turn)
                    self.gs.set_drive_target(0, eff_sign * mag)
                    evt.wait(self.slice_s)
                    err_msg = _poll()
                    if err_msg is not None:
                        return err_msg
                self.gs.set_drive_target(0, 0)
                err_msg = _settle_wait()
                if err_msg is not None:
                    return err_msg

            # 2. 小误差档（<=20°，含 10°）：短脉冲 -> 归零等新遥测稳定 -> 仍超死区再补脉冲（限次数防震荡）
            pulses_used = 0
            while abs(err_deg) > tol:
                if pulses_used >= self.rotate_max_pulses:
                    return f"微调达到最大补脉冲次数({self.rotate_max_pulses})，当前残差{err_deg:+.1f}°，已停止防震荡"
                pulses_used += 1
                eff_sign = cmd_turn_sign if err_deg > 0 else -cmd_turn_sign
                scale = max(0.5, min(1.5, abs(err_deg) / 8.0))
                pulse_dur = max(0.04, pulse_base_s * scale)

                self.gs.set_drive_target(0, eff_sign * pulse_min_turn)
                p_end = time.monotonic() + pulse_dur
                while True:
                    rem = p_end - time.monotonic()
                    if rem <= 0:
                        break
                    evt.wait(min(self.slice_s, rem))
                    err_msg = _poll()
                    if err_msg is not None:
                        return err_msg
                    if abs(err_deg) <= tol:
                        break

                self.gs.set_drive_target(0, 0)
                err_msg = _settle_wait()
                if err_msg is not None:
                    return err_msg
            return None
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
        drive_stale_s: float = 0.8,
        context_ttl_s: float = DEFAULT_CONTEXT_TTL_S,
        context: Optional[ShortTermContext] = None,
        asr: Optional[Any] = None,
        recorder: Optional[Any] = None,
        asr_model_dir: Optional[str] = None,
        on_result: Optional[Callable[[ExecutionResult], None]] = None,
    ) -> None:
        self.gs = gs
        self.planner = planner
        self.validator = SafetyValidator(limits=limits)
        self.executor = StepExecutor(
            gs,
            limits=self.validator.limits,
            slice_s=slice_s,
            drive_stale_s=drive_stale_s,
        )
        self.context = context if context is not None else ShortTermContext(ttl_s=context_ttl_s)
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
        self._step_progress = ""
        self._warmup_done = False

    def _abort_planner_inflight(self) -> None:
        abort_fn = getattr(self.planner, "abort_inflight", None)
        if callable(abort_fn):
            try:
                abort_fn()
            except Exception:  # noqa: BLE001
                pass

    def _set_status(
        self,
        state: str,
        reply: str,
        *,
        text: Optional[str] = None,
        source: str = "",
        latency_ms: float = 0.0,
        step_progress: Optional[str] = None,
    ) -> None:
        with self._lock:
            self._seq += 1
            self._state = state
            self._last_reply = reply
            if text is not None:
                self._last_text = text
            self._last_source = source
            self._last_latency_ms = latency_ms
            if step_progress is not None:
                self._step_progress = step_progress
            elif state != "running":
                self._step_progress = ""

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
                "step_progress": self._step_progress,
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
        """打断在途 PTT 录音、ASR 转写、LLM 解析（主动断连中止 GPU 推理）与步骤执行，并清空短程上下文。"""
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
        self.context.clear()
        self._abort_planner_inflight()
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

        # 急停/撤防在调用线程即刻取消旧执行队列并中止在途 LLM，真正做到 0ms 响应
        fp = parse_rule_nlu(raw, limits=self.validator.limits)
        prefast = fp if _is_immediate_safety_plan(fp) else None
        if prefast is not None:
            self.context.clear()
            self._abort_planner_inflight()
            self.executor.cancel_all(zero_drive=False)

        threading.Thread(
            target=self._run_pipeline,
            args=(raw, sgen, use_auto_arm, prefast),
            daemon=True,
            name="voice-exec",
        ).start()

    def _effective_snapshot(self) -> Dict[str, Any]:
        snap = self.gs.snapshot()
        if self.dry_run and not snap.get("connected"):
            # 未连车预演试麦时使用兼容离线快照（含模拟 UDP/agent），跑通全链路限幅、视觉与极性换算
            return {
                **snap,
                "connected": True,
                "is_udp": True,
                "uart_drive": True,
                "agent": {
                    "ok": True,
                    "owner": "pc",
                    "has_vision": True,
                    "has_detector": True,
                    "vision_mode": "detect",
                    "track_mode": "cascade",
                },
                "telemetry": {
                    **(snap.get("telemetry") or {}),
                    "mode": pgen.MODE_OFFBOARD,
                    "armed": True,
                    "failsafe": False,
                    "obstacle": False,
                    "imu_ok": True,
                },
            }
        return snap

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

        # Stage 2: 文本归一化
        nt = normalize_text(raw)
        snap = self._effective_snapshot()
        self.context.sync_state(snap)

        # Stage 3 & 4 & 5: 0ms 安全急停 -> 短程上下文指代(15s TTL) -> 确定性分句槽位 NLU
        if prefast is not None:
            plan: Optional[VoicePlan] = prefast
        else:
            plan = self.context.resolve(nt.norm, snap=snap, limits=self.validator.limits)
            if plan is None:
                plan = parse_rule_nlu(raw, limits=self.validator.limits, normalized=nt)

        if _is_immediate_safety_plan(plan):
            self.context.clear()
            self._abort_planner_inflight()
            self.executor.cancel_all(zero_drive=False)

        if plan is None:
            if self._is_stale(sgen):
                return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source="local")
            # Stage 6: 状态感知前置门控（在调用 LLM 前 0ms 拦截不可执行状态）
            gate_err = check_pre_llm_gate(nt.norm, snap, auto_arm=use_auto_arm)
            if gate_err is not None:
                return self._finish(
                    ExecutionResult(
                        ok=False,
                        reply=gate_err,
                        status="rejected",
                        source="local",
                        latency_ms=0.0,
                    ),
                    raw,
                )
            # Stage 7: 无状态 LLM 兜底（传归一化文本提升命中率）
            self._set_status("planning", f"解析中：{raw}", text=raw, source="llm")
            try:
                plan = self.planner.plan(nt.norm or raw)
            except Exception as exc:  # noqa: BLE001
                if self._is_stale(sgen):
                    return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source="local")
                return self._finish(
                    ExecutionResult(ok=False, reply=str(exc), status="error", source="llm"),
                    raw,
                )

        if self._is_stale(sgen):
            return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=plan.source)

        # Stage 8: 统一主体守卫 + SafetyValidator V2
        real_snap = self.gs.snapshot()
        is_pure_query = bool(plan.ok and _is_pure_query_steps(plan.steps))
        val_snap = real_snap if is_pure_query else self._effective_snapshot()
        ok, steps, err, clamped = self.validator.validate(plan, val_snap, raw_text=raw, auto_arm=use_auto_arm)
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

        # 只读状态查询：0ms 本地答复，零写动作，不打断在途底盘运动且不覆盖短程上下文
        if _is_pure_query_steps(steps):
            answer = QueryResponder.format_steps(steps, real_snap)
            return self._finish(
                ExecutionResult(
                    ok=True,
                    reply=answer,
                    status="done",
                    source=plan.source,
                    latency_ms=plan.latency_ms,
                    steps=steps,
                    executed_steps=len(steps),
                    clamped=False,
                ),
                raw,
            )

        # 决策 2-B：仅在新有效写指令校验通过后才打断前序执行队列（急停已在前面 0ms 抢占）
        if not _is_immediate_safety_plan(plan):
            self.executor.cancel_all(zero_drive=not self.dry_run)

        # Stage 9: 预演模式返回计划（零控制帧下发）；实控模式执行已校验步骤
        preview = format_steps_reply(steps, clamped=clamped)
        if self.dry_run:
            self.context.record_execution(steps, raw_steps=plan.steps, snap=val_snap)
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

        def _on_progress(step_no: int, step_total: int, label: str) -> None:
            prog = f"{step_no}/{step_total} {label}"
            self._set_status(
                "running",
                f"执行中 [{step_no}/{step_total}] {label}",
                text=raw,
                source=plan.source,
                latency_ms=plan.latency_ms,
                step_progress=prog,
            )

        res = self.executor.execute_steps(
            steps,
            clamped=clamped,
            source=plan.source,
            latency_ms=plan.latency_ms,
            on_progress=_on_progress,
        )
        if res.ok:
            self.context.record_execution(steps, raw_steps=plan.steps, snap=self.gs.snapshot())
        else:
            self.context.clear()
        return self._finish(res, raw)
