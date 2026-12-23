"""host/desktop/voice — 本地语音/文本 + Ollama 大模型控车核心引擎（零 GUI 依赖）。"""

from .executor import ExecutionResult, SafetyValidator, StepExecutor, VoiceController
from .fastpath import match_fastpath
from .planner import CommandPlanner, OllamaPlanner
from .schema import (
    OLLAMA_JSON_SCHEMA,
    SYSTEM_PROMPT,
    VoiceLimits,
    VoicePlan,
    default_gimbal_center,
    format_steps_reply,
)

__all__ = [
    "CommandPlanner",
    "ExecutionResult",
    "OLLAMA_JSON_SCHEMA",
    "OllamaPlanner",
    "SYSTEM_PROMPT",
    "SafetyValidator",
    "StepExecutor",
    "VoiceController",
    "VoiceLimits",
    "VoicePlan",
    "default_gimbal_center",
    "format_steps_reply",
    "match_fastpath",
]
