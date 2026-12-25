"""host/desktop/voice — 瘦身后的工业级离线语音控制管线（全软依赖）。"""
from .controller import VoiceController, plan_and_validate
from .policy import ExecutionResult, VoiceLimits, VoicePlan, scale_voice_limits

__all__ = [
    "ExecutionResult",
    "VoiceController",
    "VoiceLimits",
    "VoicePlan",
    "plan_and_validate",
    "scale_voice_limits",
]
