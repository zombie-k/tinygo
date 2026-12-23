"""host/desktop/voice/fastpath.py — 0ms 本地急停 / 撤防快通道拦截器（不经过大模型）。"""

from __future__ import annotations

import re
from typing import Optional

from .schema import VoicePlan

# 一级硬急停词：无论句式长短，命中即 0ms 急停（宁可误停不可漏停）
_HARD_STOP_CN = ("急停", "刹车", "别动", "站住", "快停", "停车", "立即停", "马上停", "紧急停止")
_HARD_STOP_EN = re.compile(r"\b(?:emergency\s*stop|e-?stop|halt|stop)\b", re.IGNORECASE)

# 二级退权/撤防词：非锁存安全退出视觉追踪或撤防（优先级高于泛化“停”字，避免“停止追踪”误锁 Failsafe）
_DISARM_CN = ("别跟了", "不要跟了", "停止追踪", "退出追踪", "取消追踪", "停止跟随", "退出跟随", "撤防", "解除武装")
_DISARM_EN = re.compile(r"\bdisarm\b", re.IGNORECASE)

# 含明确后续动作（非单纯撤防）时交给 LLM 做多步或视觉模式切换（仅限二级词；一级急停永不放过）
_OTHER_VISION_OR_MOTION = (
    "纯图传", "仅检测", "检测", "图传", "云台", "声呐", "舵机", "回中",
    "前进", "往前", "后退", "倒车", "左转", "右转", "阿克曼", "差速", "循迹", "避障",
)

# 泛化停字短词（剔除“停止追踪/停止跟随”后再判断）
_SOFT_STOP_CN = ("停下来", "停下", "停止", "停")

_PUNCT_RE = re.compile(r"[\s，,。\.！!？?、；;：:]+")


def match_fastpath(text: str) -> Optional[VoicePlan]:
    """在调用 Ollama 前做 0ms 关键词拦截。命中返回 VoicePlan，未命中返回 None。"""
    raw = str(text or "").strip()
    if not raw:
        return None
    norm = _PUNCT_RE.sub("", raw)
    if not norm:
        return None

    # 1. 一级硬急停（最高优先级，全句扫描）
    if any(w in norm for w in _HARD_STOP_CN) or _HARD_STOP_EN.search(raw):
        return VoicePlan(ok=True, steps=[{"op": "stop"}], source="fastpath", latency_ms=0.0)

    # 2. 泛化急停词（先剥离“停止追踪/停止跟随”，防止误触发锁存 Failsafe）
    stripped_track_stop = norm.replace("停止追踪", "").replace("停止跟随", "")
    if any(w in stripped_track_stop for w in _SOFT_STOP_CN):
        return VoicePlan(ok=True, steps=[{"op": "stop"}], source="fastpath", latency_ms=0.0)

    # 3. 二级退权/撤防（若同时包含其他控制动作如“别跟了，切纯图传”或“别跟了，云台回中”，交给 LLM 处理）
    if (any(w in norm for w in _DISARM_CN) or _DISARM_EN.search(raw)) and not any(
        w in norm for w in _OTHER_VISION_OR_MOTION
    ):
        return VoicePlan(ok=True, steps=[{"op": "disarm"}], source="fastpath", latency_ms=0.0)

    return None
