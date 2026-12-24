"""host/desktop/voice — 本地语音/文本 + Ollama 大模型控车核心引擎（零 GUI 依赖）。"""

from .asr import ASRError, AudioGate, AudioGateError, DEFAULT_ASR_MODEL_DIR, LocalASR, PTTRecorder, resolve_model_dir
from .context import DEFAULT_CONTEXT_TTL_S, LastIntent, ShortTermContext
from .executor import ExecutionResult, QueryResponder, SafetyValidator, StepExecutor, VoiceController, wrap180
from .fastpath import match_fastpath
from .feedback import AudioFeedback, TONE_NAMES, synthesize_tone_wav
from .normalizer import NormalizedText, normalize_text
from .planner import CommandPlanner, OllamaPlanner
from .rule_nlu import parse_rule_nlu, split_clauses
from .schema import (
    FAILSAFE_REJECT_MSG,
    LLM_ALLOWED_OPS,
    OLLAMA_JSON_SCHEMA,
    OP_DOMAIN,
    SUBJECT_REGISTRY,
    SYSTEM_PROMPT,
    VALID_QUERY_TOPICS,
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
    "AudioFeedback",
    "AudioGate",
    "AudioGateError",
    "CommandPlanner",
    "DEFAULT_ASR_MODEL_DIR",
    "DEFAULT_CONTEXT_TTL_S",
    "ExecutionResult",
    "FAILSAFE_REJECT_MSG",
    "LLM_ALLOWED_OPS",
    "LastIntent",
    "LocalASR",
    "NormalizedText",
    "OLLAMA_JSON_SCHEMA",
    "OP_DOMAIN",
    "OllamaPlanner",
    "PTTRecorder",
    "QueryResponder",
    "SUBJECT_REGISTRY",
    "SYSTEM_PROMPT",
    "SafetyValidator",
    "ShortTermContext",
    "StepExecutor",
    "TONE_NAMES",
    "VALID_QUERY_TOPICS",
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
    "synthesize_tone_wav",
    "wrap180",
]
