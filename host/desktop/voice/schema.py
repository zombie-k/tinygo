"""host/desktop/voice/schema.py — Ollama 结构化 Schema、固定 System Prompt、安全限幅与确定性回显。"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import re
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
ROTATE_DEG_MIN = 1
ROTATE_DEG_MAX = 360

VALID_OPS = (
    "stop",
    "disarm",
    "drive",
    "rotate",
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

# 外设与各控制域主体词单一真相源（rule_nlu / state_gate / SafetyValidator 共用）
GIMBAL_SUBJECT_KWS = (
    "云台", "镜头", "摄像头", "相机", "摄像机",
    "抬头", "低头", "俯仰", "仰角", "往上抬", "往下低", "向上抬", "向下低",
    "上抬", "下压", "平视", "看天", "看地", "gimbal", "camera", "pitch",
)
SONAR_SUBJECT_KWS = (
    "声呐", "声纳", "超声", "超声波", "雷达", "测距", "sonar", "ultrasonic",
)
CHASSIS_SUBJECT_KWS = (
    "底盘", "小车", "车身", "车辆", "车子", "原地",
    "前进", "往前", "向前", "前行", "直行", "直走",
    "后退", "往后", "向后", "倒车", "退后", "倒退",
    "调头", "掉头", "转圈", "转一圈", "转身", "向后转",
    "拐弯", "转弯",
)
STEER_SUBJECT_KWS = ("阿克曼", "差速", "转向策略", "转向模式", "前轮", "转向")
VISION_SUBJECT_KWS = (
    "视觉", "追踪", "跟踪", "跟随", "图传", "检测", "跟踪器",
    "级联", "cascade", "track", "detect", "stream",
)
VISION_ONLY_KWS = (
    "视觉检测", "视觉跟踪", "视觉追踪", "纯图传", "仅检测", "只检测", "仅图传",
    "视觉模式", "开启跟踪", "开启追踪", "开始跟随", "目标检测", "目标追踪", "目标跟踪",
)
CHASSIS_MODE_KWS = (
    "rc", "遥控", "循迹", "巡线", "避障", "外部控制", "offboard", "板外",
    "自动避障", "自动循迹", "自动巡线",
)
TRACK_MODE_PHRASES = (
    "级联", "cascade", "gimbal", "chassis", "track_mode",
    "云台追踪", "云台跟随", "用云台追", "用云台跟", "纯云台",
    "底盘追踪", "底盘跟随", "用底盘追", "用底盘跟", "纯底盘",
    "切到云台", "切到底盘", "换云台", "换底盘",
)
PERIPHERAL_SUBJECT_KWS = (*GIMBAL_SUBJECT_KWS, *SONAR_SUBJECT_KWS)

# OP_DOMAIN / SUBJECT_REGISTRY：跨层防串台单一真相源
OP_DOMAIN: Dict[str, str] = {
    "stop": "safety",
    "disarm": "safety",
    "wait": "meta",
    "drive": "chassis_motion",
    "rotate": "chassis_motion",
    "gimbal": "gimbal",
    "sonar": "sonar",
    "center": "peripheral_center",
    "mode": "chassis_mode",
    "vision": "vision",
    "steer": "steer",
    "level": "chassis_tune",
}

SUBJECT_REGISTRY: Dict[str, Dict[str, Any]] = {
    "gimbal": {
        "keywords": GIMBAL_SUBJECT_KWS,
        "ops": ("gimbal",),
        "center_targets": ("gimbal",),
        "requires_explicit_kw": True,
    },
    "sonar": {
        "keywords": SONAR_SUBJECT_KWS,
        "ops": ("sonar",),
        "center_targets": ("sonar",),
        "requires_explicit_kw": True,
    },
    "chassis_motion": {
        "keywords": CHASSIS_SUBJECT_KWS,
        "ops": ("drive", "rotate"),
        "blocked_by_peripheral_only": True,
    },
    "vision": {
        "keywords": VISION_SUBJECT_KWS,
        "only_keywords": VISION_ONLY_KWS,
        "track_mode_phrases": TRACK_MODE_PHRASES,
        "ops": ("vision",),
    },
    "chassis_mode": {
        "keywords": CHASSIS_MODE_KWS,
        "ops": ("mode",),
    },
    "steer": {
        "keywords": STEER_SUBJECT_KWS,
        "ops": ("steer",),
        "center_targets": ("steering",),
    },
}

# 决策 1-B：Failsafe 锁存期间的拒答提示与专用确认清锁口令（仅限规则层产出，严禁暴露给 LLM）
FAILSAFE_REJECT_MSG = (
    "当前处于故障锁存(Failsafe)，请确认安全后输入 :arm（或点击 Offboard+Arm），"
    "或说“确认安全清除故障并武装”清除锁存并重新武装"
)
_FAILSAFE_UNLOCK_RE = re.compile(
    r"^确认安全[，,、\s]*(?:并|并且|然后|现在)?(?:清除|解除|清)(?:故障锁存|故障|锁存)"
    r"(?:[，,、\s]*(?:并|并且|然后)?(?:重新武装|武装|进入offboard(?:武装|并武装)?|切(?:换)?(?:到)?offboard(?:武装|并武装)?))?$"
)


def is_failsafe_unlock_phrase(norm_text: str) -> bool:
    """精确校验决策 1-B 专用清锁口令（必须同时包含“确认安全”与“清除/解除故障或锁存”，不含其他动作）。"""
    compact = re.sub(r"\s+", "", str(norm_text or "").strip().lower())
    return bool(compact and _FAILSAFE_UNLOCK_RE.match(compact))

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
                    "left_deg": {"type": "integer"},
                    "right_deg": {"type": "integer"},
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
规则：成功设ok=true且不输出reason；闲聊/危险/意图不明(如未指明目标模式)设ok=false,steps=[]并填简短reason(<=12字)。
严禁脑补外设：未提云台/镜头禁止用gimbal，未提声呐/超声禁止用sonar，视觉切换禁止连带输出mode。
op与参数（只填该op需要的字段，最多5步）：
- drive: 控制车身/小车按时长移动(前进/后退/按秒原地转)。throttle(-30..45,正前进/负后退/0原地), turn(-80..80,负左转/正右转/0直行), duration_s(0.2..5,后退<=2,默认1)。慢=25,中=35,快=45,后退=-25,转向=45。直行时turn必须为0。
- rotate: 底盘按角度原地闭环旋转(左转/右转N度、原地调头/掉头180度、原地转圈/转一圈360度；严禁用于云台/声呐)；只填正整数 left_deg(1..360) 或 right_deg(1..360) 之一。
- gimbal: 仅限明确提云台/镜头/摄像头/抬头/低头；相对微调填正整数 up(抬头)/down(低头)/left(左转)/right(右转)，绝对角填 yaw(10..170,90前/<90左/>90右) 和/或 pitch(15..175,65前视/<90抬头/>90低头)。
- sonar: 仅限明确提声呐/超声/雷达；angle(0..180；与云台相反：180正左,135左前,90正前,45右前,0正右)。
- center: 回中 target="all"|"gimbal"|"sonar"|"steering"。
- mode: 底盘模式 chassis_mode="rc"|"auto_line"|"auto_avoid"|"offboard"。
- vision: 视觉模式 vision_mode="track"(追踪/跟踪/跟随/跟着我)|"detect"(仅检测/视觉检测)|"stream"(纯图传), reset_tracker=true。重要：仅当用户明确指定云台/级联/底盘追踪方式时才填 track_mode="gimbal"|"cascade"|"chassis"，未提及时严禁输出 track_mode。
- steer: 转向策略 strategy="ak"(阿克曼)|"ar"(差速)。
- level: 速度档 level(0..90)。
- stop(急停) / disarm(撤防/退出追踪) / wait(duration_s)。
示例：
"慢慢往前走两秒"->{"ok":true,"steps":[{"op":"drive","throttle":25,"turn":0,"duration_s":2}]}
"后退一秒半"->{"ok":true,"steps":[{"op":"drive","throttle":-25,"turn":0,"duration_s":1.5}]}
"原地左转10度"->{"ok":true,"steps":[{"op":"rotate","left_deg":10}]}
"原地调头"->{"ok":true,"steps":[{"op":"rotate","right_deg":180}]}
"前进两秒再原地掉头"->{"ok":true,"steps":[{"op":"drive","throttle":35,"turn":0,"duration_s":2},{"op":"rotate","right_deg":180}]}
"云台抬头20度再左转30度"->{"ok":true,"steps":[{"op":"gimbal","up":20,"left":30}]}
"云台转到水平120度俯仰50度"->{"ok":true,"steps":[{"op":"gimbal","yaw":120,"pitch":50}]}
"声呐看左边"->{"ok":true,"steps":[{"op":"sonar","angle":180}]}
"声呐看右边"->{"ok":true,"steps":[{"op":"sonar","angle":0}]}
"开启视觉跟踪"->{"ok":true,"steps":[{"op":"vision","vision_mode":"track"}]}
"切视觉检测"->{"ok":true,"steps":[{"op":"vision","vision_mode":"detect"}]}
"切到级联追踪"->{"ok":true,"steps":[{"op":"vision","vision_mode":"track","track_mode":"cascade"}]}
"别跟了，撤防"->{"ok":true,"steps":[{"op":"disarm"}]}
"切到差速模式"->{"ok":true,"steps":[{"op":"steer","strategy":"ar"}]}
"切换视觉"->{"ok":false,"steps":[],"reason":"请说明具体视觉模式"}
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
    # 原地转向开环定时近似参数（存在地面摩擦与轮胎打滑误差，需按实车地面重新标定）
    spot_turn: int = 45
    u_turn_s: float = 2.0         # 原地调头(~180°)开环近似时长（待实车按地面标定）
    spin_circle_s: float = 4.0    # 原地转一圈(~360°)开环近似时长（受 max_duration_s 钳位，待实车按地面标定）
    # 基于 IMU yaw_deg 的原地定角闭环旋转参数（可按实车极性与静摩擦微调）
    yaw_left_sign: int = 1        # 左转时遥测 yaw_deg 变化极性（+1=左转递增，-1=左转递减）
    rotate_tol_deg: float = 2.0   # 定角收敛死区（度）
    rotate_pulse_min_turn: int = 35  # 小误差短脉冲最小起步 turn（克服静摩擦）
    rotate_spot_turn: int = 45    # 大误差连续慢转 turn
    rotate_pulse_ms: int = 120    # 小误差单次点动脉冲基准时长（ms）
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
    if op == "rotate":
        if "left_deg" in step:
            return f"原地左转{int(step['left_deg'])}°"
        if "right_deg" in step:
            return f"原地右转{int(step['right_deg'])}°"
        return "原地旋转"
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
        if step.get("chassis_mode") == "offboard" and step.get("clear_failsafe"):
            return "确认安全:清除故障并进入Offboard+Arm"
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
