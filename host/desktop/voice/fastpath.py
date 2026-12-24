"""host/desktop/voice/fastpath.py — 向后兼容的 0ms 本地确定性路由入口（委托 rule_nlu.py）。"""
from .rule_nlu import parse_rule_nlu as match_fastpath

__all__ = ["match_fastpath"]
