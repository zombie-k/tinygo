"""host/desktop/voice — 本地语音/文本 + Ollama 大模型控车核心引擎（零 GUI 依赖）。"""

from .asr import ASRError, DEFAULT_ASR_MODEL_DIR, LocalASR, PTTRecorder, resolve_model_dir
from .executor import ExecutionResult, SafetyValidator, StepExecutor, VoiceController, wrap180
from .fastpath import match_fastpath
from .normalizer import NormalizedText, normalize_text
from .planner import CommandPlanner, OllamaPlanner
from .rule_nlu import parse_rule_nlu, split_clauses
from .schema import (
    FAILSAFE_REJECT_MSG,
    OLLAMA_JSON_SCHEMA,
    OP_DOMAIN,
    SUBJECT_REGISTRY,
    SYSTEM_PROMPT,
    VoiceLimits,
    VoicePlan,
    default_gimbal_center,
    format_steps_reply,
    is_failsafe_unlock_phrase,
    scale_voice_limits,
)
from .state_gate import check_pre_llm_gate

__all__ = [
    "ASRError",
    "CommandPlanner",
    "DEFAULT_ASR_MODEL_DIR",
    "ExecutionResult",
    "FAILSAFE_REJECT_MSG",
    "LocalASR",
    "NormalizedText",
    "OLLAMA_JSON_SCHEMA",
    "OP_DOMAIN",
    "OllamaPlanner",
    "PTTRecorder",
    "SUBJECT_REGISTRY",
    "SYSTEM_PROMPT",
    "SafetyValidator",
    "StepExecutor",
    "VoiceController",
    "VoiceLimits",
    "VoicePlan",
    "check_pre_llm_gate",
    "default_gimbal_center",
    "format_steps_reply",
    "is_failsafe_unlock_phrase",
    "match_fastpath",
    "normalize_text",
    "parse_rule_nlu",
    "resolve_model_dir",
    "scale_voice_limits",
    "split_clauses",
    "wrap180",
]
