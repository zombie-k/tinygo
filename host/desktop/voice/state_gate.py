"""host/desktop/voice/state_gate.py — 调用 LLM 前的 0ms 状态感知前置门控。"""

from __future__ import annotations

import re
from typing import Any, Dict, Optional

try:
    import protocol_gen as pgen
    from ui.styles import caps_ui_state, vision_ui_state
except ImportError:
    from .. import protocol_gen as pgen
    from ..ui.styles import caps_ui_state, vision_ui_state

from .normalizer import normalize_text
from .rule_nlu import detect_clause_subject, split_clauses
from .schema import (
    CHASSIS_MODE_KWS,
    FAILSAFE_REJECT_MSG,
    GIMBAL_SUBJECT_KWS,
    PERIPHERAL_SUBJECT_KWS,
    SONAR_SUBJECT_KWS,
    VISION_SUBJECT_KWS,
    is_failsafe_unlock_phrase,
)

# 显式视觉退权/撤防词：出现时不得因 OwnerVision 误杀复合句（如“别跟了，再往前走两秒”）
_RELINQUISH_VISION_KWS = (
    "别跟了", "不要跟了", "撤防", "解除武装", "disarm",
    "停止追踪", "退出追踪", "取消追踪",
    "停止跟踪", "退出跟踪", "取消跟踪",
    "停止跟随", "退出跟随", "取消跟随",
    "纯图传", "仅图传", "只图传", "仅检测", "只检测", "视觉检测",
)

_MOTION_KWS = (
    "前进", "往前", "向前", "前行", "直行", "直走", "走两步", "开走", "挪",
    "后退", "往后", "向后", "倒车", "退后", "倒退",
    "左转", "右转", "左旋", "右旋", "左偏", "右偏", "转弯", "拐弯", "往左", "往右", "向左", "向右",
    "转圈", "调头", "转身", "向后转", "旋转", "移动", "原地",
)
_FORWARD_KWS = ("前进", "往前", "向前", "前行", "直行", "直走", "开走", "往前挪", "向前挪", "往前开")
_REVERSE_OR_TURN_KWS = (
    "后退", "往后", "向后", "倒车", "退后", "倒退",
    "左转", "右转", "左旋", "右旋", "左偏", "右偏", "转弯", "拐弯",
    "往左", "往右", "向左", "向右", "转圈", "调头", "转身", "原地",
)
_ROTATE_HINT_RE = re.compile(r"\d+度|调头|转圈|转身|向后转")
_DURATION_HINT_RE = re.compile(r"\d+(?:\.\d+)?秒")
_STEER_GATE_KWS = ("阿克曼", "差速", "转向策略", "转向模式", "前轮")
_DIRECT_CTRL_EXTRA_KWS = ("回中", "归中", "居中", "复位", "速度档", "档位", "限速")
_IMU_KWS = ("偏航", "陀螺仪", "yaw", "imu")
_RESET_VERBS = ("重置", "归零", "清零", "复位", "校准")


def check_pre_llm_gate(
    norm_text: str,
    snap: Dict[str, Any],
    *,
    auto_arm: bool = False,
) -> Optional[str]:
    """在进入 Ollama LLM 前做 0ms 状态/权限/硬件能力前置拦截。

    返回拒答文案表示拦截（0 LLM 调用）；返回 None 表示放行进入 LLM。
    """
    if not snap.get("connected"):
        return "尚未连接小车，无法执行指令"

    norm = str(norm_text or "").strip().lower()
    if not norm:
        return None
    # 兼容直接传入未归一化文本的调用方
    if any(w in norm for w in ("声纳", "云太", "阿克门", "差数", "掉头", "奥夫博德", "外部控制")):
        norm = normalize_text(norm).norm

    caps = caps_ui_state(snap)
    vis = vision_ui_state(snap)
    tel = snap.get("telemetry") or {}

    clauses = split_clauses(norm) or [norm]
    is_unlock = is_failsafe_unlock_phrase(norm)
    has_relinquish = any(k in norm for k in _RELINQUISH_VISION_KWS)
    has_vision = any(k in norm for k in VISION_SUBJECT_KWS)
    has_gimbal = any(k in norm for k in GIMBAL_SUBJECT_KWS)
    has_sonar = any(k in norm for k in SONAR_SUBJECT_KWS)
    has_steer = any(k in norm for k in _STEER_GATE_KWS)
    has_mode = any(k in norm for k in CHASSIS_MODE_KWS)
    has_offboard = ("offboard" in norm) or ("外部控制" in norm) or ("板外" in norm)
    has_reset_yaw = any(k in norm for k in _IMU_KWS) and any(v in norm for v in _RESET_VERBS)
    has_extra_direct = any(k in norm for k in _DIRECT_CTRL_EXTRA_KWS) and ("跟踪器" not in norm and "追踪器" not in norm)

    # 逐分句结合主体继承区分底盘运动 vs 外设动作，避免“云台抬头20度再左转30度”误算为底盘运动
    chassis_motion_clauses = []
    inherited_subj: Optional[str] = None
    for c in clauses:
        subj = detect_clause_subject(c)
        eff_subj = subj if subj is not None else (inherited_subj if inherited_subj in ("gimbal", "sonar") else None)
        if eff_subj not in ("gimbal", "sonar") and any(k in c for k in _MOTION_KWS) and not any(k in c for k in PERIPHERAL_SUBJECT_KWS):
            chassis_motion_clauses.append(c)
        inherited_subj = eff_subj if eff_subj is not None else subj
    has_chassis_motion = bool(chassis_motion_clauses)
    has_rotate_intent = any(
        _ROTATE_HINT_RE.search(c) and not _DURATION_HINT_RE.search(c)
        for c in chassis_motion_clauses
    )
    has_direct_ctrl = (
        has_chassis_motion or has_gimbal or has_sonar or has_steer or has_mode or has_extra_direct or has_reset_yaw or is_unlock
    )

    # 1. OwnerVision 仲裁（防误杀：含显式退权词的复合句放行）
    if vis["vision_owned"] and not has_relinquish:
        if has_direct_ctrl:
            return "视觉追踪中，请先说“别跟了”再直控小车"

    # 2. Failsafe 锁存（决策 1-B：拦截移动与普通 offboard，放行专用清锁口令与非移动外设/视觉）
    if tel.get("failsafe") and not is_unlock:
        if has_chassis_motion or has_offboard:
            return FAILSAFE_REJECT_MSG

    # 3. 硬件能力 / 连接链路门控
    if has_vision and not has_direct_ctrl and not has_relinquish:
        if not (vis["is_udp"] and vis["has_vision"]):
            return "仅 UDP 连接树莓派且启用视觉插件时支持视觉指令"
    if (has_chassis_motion or has_offboard or is_unlock) and not caps["offboard"]:
        return "当前固件未启用 Offboard 能力 (CAP_OFFBOARD=0)"
    if has_gimbal and not caps["gimbal"]:
        return "当前固件未装配二维云台 (CAP_GIMBAL=0)"
    if has_sonar and not caps["sonar_servo"]:
        return "当前固件未装配声呐扫描舵机 (CAP_SONAR_SERVO=0)"
    if has_steer and not caps["steer_servo"]:
        return "当前车型无前轮转向舵机 (CAP_STEER_SERVO=0)，固定差速"
    if has_rotate_intent:
        if not caps["imu"]:
            return "当前固件未装配 IMU (CAP_IMU=0)，无法执行定角旋转"
        if not tel.get("imu_ok", False):
            return "IMU 未就绪或故障 (imu_ok=False)，无法执行定角旋转"
    if has_reset_yaw:
        if not caps["imu"]:
            return "当前固件未装配 IMU (CAP_IMU=0)，无法重置偏航角"
        if not tel.get("imu_ok", False):
            return "IMU 未就绪或故障 (imu_ok=False)，无法重置偏航角"

    # 4. 未武装门控（auto_arm=False）
    if has_chassis_motion and not auto_arm and not has_offboard and not is_unlock:
        is_offboard_armed = (
            tel.get("mode") == pgen.MODE_OFFBOARD
            and bool(tel.get("armed", False))
            and bool(snap.get("uart_drive", False))
        )
        if not is_offboard_armed:
            return "当前未武装或非 Offboard 保活态，请先点击 Offboard+Arm 或开启自动武装"

    # 5. 前方遇障门控（防误杀：仅拦截纯前进，含倒车/旋转的复合句放行）
    if tel.get("obstacle") and has_chassis_motion:
        all_fwd_only = all(
            any(k in c for k in _FORWARD_KWS) and not any(k in c for k in _REVERSE_OR_TURN_KWS)
            for c in chassis_motion_clauses
        )
        if all_fwd_only:
            return "前方遇障已拦截前进，请倒车或原地转向脱困"

    return None
