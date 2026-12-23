"""host/desktop/voice/schema.py — Ollama 结构化 Schema、固定 System Prompt、安全限幅与确定性回显。"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Any, Dict, List, Optional, Tuple

try:
    import protocol_gen as pgen
except ImportError:
    from .. import protocol_gen as pgen

# 云台 / 声呐 / 速度档硬件边界（与 firmware/control/gimbal.go、actuators.go、akeman/arcade config.go 对齐）
GIMBAL_PITCH_MIN = 15
GIMBAL_PITCH_MAX = 175
GIMBAL_YAW_MIN = 10
GIMBAL_YAW_MAX = 170
GIMBAL_YAW_CENTER = 90
GIMBAL_PITCH_CENTER_AKEMAN = 65
GIMBAL_PITCH_CENTER_ARCADE = 80
SONAR_MIN = 0
SONAR_MAX = 180
SONAR_CENTER = 90
LEVEL_MIN = 0
LEVEL_MAX = 90

VALID_OPS = (
    "stop",
    "disarm",
    "drive",
    "gimbal",
    "sonar",
    "center",
    "mode",
    "vision",
    "steer",
    "level",
    "wait",
)
VALID_CENTER_TARGETS = ("all", "gimbal", "sonar", "steering")
VALID_CHASSIS_MODES = ("rc", "auto_line", "auto_avoid", "offboard")
VALID_VISION_MODES = ("track", "detect", "stream")
VALID_TRACK_MODES = ("gimbal", "cascade", "chassis")
VALID_STRATEGIES = ("ak", "ar")

CHASSIS_MODE_TO_ID = {
    "rc": pgen.MODE_RC,
    "auto_line": pgen.MODE_AUTO_LINE,
    "auto_avoid": pgen.MODE_AUTO_AVOID,
    "offboard": pgen.MODE_OFFBOARD,
}

# 禁止在 JSON Schema 中写整数 minimum/maximum（llama.cpp GBNF 会破坏多位数 BPE 分词）；
# 数值范围全部由 Python SafetyValidator 做确定性硬钳位。
# 成功态省略 reason，由本地执行器根据实际校验/钳位后的 steps 生成中文回显，压缩 P1000 解码延迟。
OLLAMA_JSON_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "required": ["ok", "steps"],
    "additionalProperties": False,
    "properties": {
        "ok": {"type": "boolean"},
        "steps": {
            "type": "array",
            "items": {
                "type": "object",
                "required": ["op"],
                "additionalProperties": False,
                "properties": {
                    "op": {"type": "string", "enum": list(VALID_OPS)},
                    "throttle": {"type": "integer"},
                    "turn": {"type": "integer"},
                    "duration_s": {"type": "number"},
                    "up": {"type": "integer"},
                    "down": {"type": "integer"},
                    "left": {"type": "integer"},
                    "right": {"type": "integer"},
                    "yaw": {"type": "integer"},
                    "pitch": {"type": "integer"},
                    "angle": {"type": "integer"},
                    "target": {"type": "string", "enum": list(VALID_CENTER_TARGETS)},
                    "chassis_mode": {"type": "string", "enum": list(VALID_CHASSIS_MODES)},
                    "vision_mode": {"type": "string", "enum": list(VALID_VISION_MODES)},
                    "track_mode": {"type": "string", "enum": list(VALID_TRACK_MODES)},
                    "reset_tracker": {"type": "boolean"},
                    "strategy": {"type": "string", "enum": list(VALID_STRATEGIES)},
                    "level": {"type": "integer"},
                },
            },
        },
        "reason": {"type": "string"},
    },
}

# System Prompt 必须逐字节固定以 100% 命中 Ollama KV 前缀缓存（严禁拼入动态遥测）
SYSTEM_PROMPT = """你是STM32智能小车语音解析器，只输出紧凑JSON。
规则：成功设ok=true且不输出reason；闲聊/危险/无法理解设ok=false,steps=[]并填简短reason(<=12字)。
op与参数（只填该op需要的字段，最多5步）：
- drive: throttle(-30..45,正前进/负后退/0原地), turn(-80..80,负左转/正右转/0直行), duration_s(0.2..5,后退<=2,默认1)。慢=25,中=35,快=45,后退=-25,转向=45。直行时turn必须为0。
- gimbal: 相对微调填正整数 up(抬头)/down(低头)/left(左转)/right(右转)；绝对角填 yaw(10..170,90前/<90左/>90右) 和/或 pitch(15..175,65前视/<90抬头/>90低头)。
- sonar: 声呐角 angle(0..180；与云台相反：180正左,135左前,90正前,45右前,0正右)。
- center: 回中 target="all"|"gimbal"|"sonar"|"steering"。
- mode: 底盘模式 chassis_mode="rc"|"auto_line"|"auto_avoid"|"offboard"。
- vision: 视觉模式 vision_mode="track"(追踪/跟随)|"detect"(仅检测)|"stream"(纯图传), reset_tracker=true。重要：仅当用户明确指定云台/级联/底盘追踪方式时才填 track_mode="gimbal"|"cascade"|"chassis"，未提及时严禁输出 track_mode。
- steer: 转向策略 strategy="ak"(阿克曼)|"ar"(差速)。
- level: 速度档 level(0..90)。
- stop(急停) / disarm(撤防/退出追踪) / wait(duration_s)。
示例：
"慢慢往前走两秒"->{"ok":true,"steps":[{"op":"drive","throttle":25,"turn":0,"duration_s":2}]}
"后退一秒半"->{"ok":true,"steps":[{"op":"drive","throttle":-25,"turn":0,"duration_s":1.5}]}
"原地左转一秒"->{"ok":true,"steps":[{"op":"drive","throttle":0,"turn":-45,"duration_s":1}]}
"云台抬头20度再左转30度"->{"ok":true,"steps":[{"op":"gimbal","up":20,"left":30}]}
"云台转到水平120度俯仰50度"->{"ok":true,"steps":[{"op":"gimbal","yaw":120,"pitch":50}]}
"声呐看左边"->{"ok":true,"steps":[{"op":"sonar","angle":180}]}
"声呐看右边"->{"ok":true,"steps":[{"op":"sonar","angle":0}]}
"开启视觉追踪模式"->{"ok":true,"steps":[{"op":"vision","vision_mode":"track"}]}
"切到级联追踪"->{"ok":true,"steps":[{"op":"vision","vision_mode":"track","track_mode":"cascade"}]}
"别跟了，撤防"->{"ok":true,"steps":[{"op":"disarm"}]}
"切到差速模式"->{"ok":true,"steps":[{"op":"steer","strategy":"ar"}]}
"今天天气怎样"->{"ok":false,"steps":[],"reason":"仅支持小车控制"}"""


@dataclass(frozen=True)
class VoiceLimits:
    """室内硬限幅配置（默认收紧防撞，允许通过参数覆盖）。"""

    max_forward_throttle: int = 45
    max_reverse_throttle: int = 30
    max_reverse_duration_s: float = 2.0
    max_turn: int = 80
    min_duration_s: float = 0.2
    max_duration_s: float = 5.0
    max_total_drive_s: float = 10.0
    min_wait_s: float = 0.1
    max_wait_s: float = 3.0
    max_steps: int = 5
    pitch_min: int = GIMBAL_PITCH_MIN
    pitch_max: int = GIMBAL_PITCH_MAX
    yaw_min: int = GIMBAL_YAW_MIN
    yaw_max: int = GIMBAL_YAW_MAX
    sonar_min: int = SONAR_MIN
    sonar_max: int = SONAR_MAX
    level_min: int = LEVEL_MIN
    level_max: int = LEVEL_MAX


@dataclass
class VoicePlan:
    """LLM 或 Fast-Path 解析出的原始结构化动作计划。"""

    ok: bool
    steps: List[Dict[str, Any]] = field(default_factory=list)
    reason: str = ""
    source: str = "llm"       # "fastpath" | "llm"
    latency_ms: float = 0.0
    raw_json: str = ""


def scale_voice_limits(
    max_throttle: Optional[int] = None,
    *,
    base: Optional[VoiceLimits] = None,
) -> VoiceLimits:
    """按比例收紧前进/倒车油门上限（如 --max-throttle 30：前进 45→30，倒车 30→20），绝不放宽默认上限。"""
    limits = base or VoiceLimits()
    if max_throttle is None:
        return limits
    cap = int(max_throttle)
    if cap <= 0:
        raise ValueError("max_throttle 必须为正整数")
    fwd = min(limits.max_forward_throttle, cap)
    ratio = fwd / float(max(1, limits.max_forward_throttle))
    rev = max(1, min(limits.max_reverse_throttle, int(round(limits.max_reverse_throttle * ratio))))
    return replace(limits, max_forward_throttle=fwd, max_reverse_throttle=rev)


def default_gimbal_center(fw_caps: Optional[int]) -> Tuple[int, int]:
    """返回 (pitch, yaw) 默认前视回中角：akeman(含 CAP_STEER_SERVO) -> (65, 90)，arcade -> (80, 90)。"""
    has_steer = True if fw_caps is None else bool(int(fw_caps) & pgen.CAP_STEER_SERVO)
    pitch = GIMBAL_PITCH_CENTER_AKEMAN if has_steer else GIMBAL_PITCH_CENTER_ARCADE
    return pitch, GIMBAL_YAW_CENTER


def _fmt_dur(sec: float) -> str:
    return f"{sec:g}s"


def format_step_reply(step: Dict[str, Any]) -> str:
    """根据已校验/钳位后的单步参数生成确定性中文描述。"""
    op = step.get("op", "")
    if op == "stop":
        return "急停"
    if op == "disarm":
        return "安全撤防"
    if op == "drive":
        thr = int(step.get("throttle", 0))
        trn = int(step.get("turn", 0))
        dur = _fmt_dur(float(step.get("duration_s", 1.0)))
        if thr > 0 and trn == 0:
            return f"前进{dur}(油门{thr})"
        if thr < 0 and trn == 0:
            return f"后退{dur}(油门{thr})"
        if thr == 0 and trn < 0:
            return f"原地左转{dur}(转向{trn})"
        if thr == 0 and trn > 0:
            return f"原地右转{dur}(转向+{trn})"
        if thr == 0 and trn == 0:
            return f"停车{dur}"
        d_txt = "前进" if thr > 0 else "后退"
        t_txt = "右转" if trn > 0 else "左转"
        return f"{d_txt}{t_txt}{dur}(油门{thr},转向{trn:+d})"
    if op == "gimbal":
        return f"云台→P{step['pitch']}°/Y{step['yaw']}°" if ("pitch" in step and "yaw" in step) else "云台调整"
    if op == "sonar":
        return f"声呐→{step['angle']}°"
    if op == "center":
        lbl = {"all": "全部外设", "gimbal": "云台", "sonar": "声呐", "steering": "转向"}.get(
            step.get("target", "all"), "外设"
        )
        return f"{lbl}回中"
    if op == "mode":
        lbl = {"rc": "RC遥控", "auto_line": "自动循迹", "auto_avoid": "自动避障", "offboard": "Offboard+Arm"}.get(
            step.get("chassis_mode", ""), step.get("chassis_mode", "")
        )
        return f"切模式:{lbl}"
    if op == "vision":
        parts = []
        vmode = step.get("vision_mode")
        if vmode:
            parts.append({"track": "视觉追踪", "detect": "仅检测", "stream": "纯图传"}.get(vmode, vmode))
        tmode = step.get("track_mode")
        if tmode:
            parts.append({"gimbal": "云台", "cascade": "级联", "chassis": "底盘"}.get(tmode, tmode))
        if step.get("reset_tracker"):
            parts.append("复位跟踪器")
        return "视觉:" + "/".join(parts) if parts else "视觉设置"
    if op == "steer":
        return "切转向:阿克曼(AK)" if step.get("strategy") == "ak" else "切转向:差速(AR)"
    if op == "level":
        return f"速度档→{step['level']}"
    if op == "wait":
        return f"等待{_fmt_dur(float(step.get('duration_s', 0.5)))}"
    return op


def format_steps_reply(steps: List[Dict[str, Any]], clamped: bool = False) -> str:
    """根据已校验/钳位后的完整步骤列表生成中文回显。"""
    if not steps:
        return "无可执行动作"
    text = " → ".join(format_step_reply(s) for s in steps)
    return f"{text}（已限幅）" if clamped else text
