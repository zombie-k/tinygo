"""host/desktop/voice/fastpath.py — 向后兼容的 0ms 本地确定性路由入口（委托 rule_nlu.py）。"""

from __future__ import annotations

from typing import Optional

from .rule_nlu import parse_rule_nlu
from .schema import VoiceLimits, VoicePlan


def match_fastpath(text: str, *, limits: Optional[VoiceLimits] = None) -> Optional[VoicePlan]:
    """向后兼容入口：委托 V2 确定性分句槽位解析器 parse_rule_nlu()。"""
    return parse_rule_nlu(text, limits=limits)
