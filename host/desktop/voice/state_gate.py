"""host/desktop/voice/state_gate.py — 向后兼容前置门控导出（单一实现收口于 voice/executor.py）。"""

from .executor import check_pre_llm_gate

__all__ = ["check_pre_llm_gate"]
