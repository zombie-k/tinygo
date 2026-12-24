"""host/desktop/voice/schema.py — Ollama 结构化 Schema、固定 System Prompt、安全限幅与确定性回显。"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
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
    "reset_yaw",
    "query",
)
LLM_ALLOWED_OPS = frozenset(op for op in VALID_OPS if op != "query")
VALID_QUERY_TOPICS = (
    "overview",
    "mode",
    "distance",
    "gimbal",
    "sonar",
    "imu",
    "speed",
    "link",
    "battery",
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
    "视觉", "追踪", "跟踪", "跟随", "跟着", "图传", "检测", "跟踪器",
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
CHASSIS_MOTION_HINT_KWS = (
    "前进", "往前", "向前", "前行", "直行", "直走", "走两步", "开走", "挪",
    "后退", "往后", "向后", "倒车", "退后", "倒退",
    "左转", "右转", "左旋", "右旋", "左偏", "右偏", "转弯", "拐弯", "往左", "往右", "向左", "向右",
    "转圈", "调头", "掉头", "转身", "向后转", "旋转", "移动", "原地",
)
NEG_CHASSIS_RE = re.compile(r"(?:底盘|车身|小车|车子?)?(?:不动|不要动|别动)|(?:别动|不要动)(?:底盘|车身|小车)")


def clamp_int(v: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(v)))


def wrap180(angle_deg: float) -> float:
    """将角度差规约到 (-180.0, 180.0]，兼容 ±180° 与 0~360° 跨界跳变。"""
    d = (float(angle_deg) + 180.0) % 360.0 - 180.0
    return 180.0 if d <= -180.0 else d

# OP_DOMAIN / SUBJECT_REGISTRY：跨层防串台单一真相源
OP_DOMAIN: Dict[str, str] = {
    "stop": "safety",
    "disarm": "safety",
    "wait": "meta",
    "query": "readonly",
    "drive": "chassis_motion",
    "rotate": "chassis_motion",
    "gimbal": "gimbal",
    "sonar": "sonar",
    "center": "peripheral_center",
    "mode": "chassis_mode",
    "vision": "vision",
    "steer": "steer",
    "level": "chassis_tune",
    "reset_yaw": "imu",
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
                    "topic": {"type": "string", "enum": list(VALID_QUERY_TOPICS)},
                },
            },
        },
        "reason": {"type": "string"},
    },
}

# System Prompt 必须逐字节固定以 100% 命中 Ollama KV 前缀缓存（严禁拼入动态遥测，实测 ~620 tokens）
SYSTEM_PROMPT = """你是STM32智能小车语音解析器，只输出紧凑JSON：{"ok":true,"steps":[...]} 或 {"ok":false,"steps":[],"reason":"<=10字"}。
规则：成功省略reason和0值字段；与控车无关(闲聊/写诗/问答/天气)或意图不明必设ok=false,steps=[]。
严禁脑补：未提云台/镜头/摄像头禁止用gimbal，未提声呐/超声禁止用sonar，未提视觉/追踪/图传/检测禁止用vision，视觉切换禁带mode，未提追踪方式严禁输出 track_mode。
op(最多5步)：
- drive: 车身移动。throttle(-30..45,正=前进/向前/挪,负=后退/倒车/撤回/退回,0=原地转;慢25/中35/快45/退-25), turn(-80..80,负左/正右,直行省略), duration_s(0.2..5,后退<=2,默认1)。
- rotate: 底盘原地定角旋转(原地转圈360/调头180,禁用于云台/声呐或按秒)。left_deg 或 right_deg(1..360)。
- gimbal: 仅限云台/镜头/摄像头/抬头/低头/抬高/压低。相对: up(上/抬)/down(下/压)/left(左)/right(右)(正整数); 绝对: yaw(10..170,90前/<90左), pitch(15..175,65前/<90抬)。
- sonar: 仅限声呐/超声/雷达。angle(0..180;180左/90前/0右)。
- center(target="all"|"gimbal"|"sonar"|"steering") | mode(chassis_mode="rc"|"auto_line"|"auto_avoid"|"offboard") | vision(vision_mode="track"|"detect"|"stream",track_mode="gimbal"|"cascade"|"chassis",reset_tracker=true) | steer(strategy="ak"|"ar") | level(0..90) | reset_yaw | stop | disarm | wait(duration_s)。
例：
"往前挪一点"->{"ok":true,"steps":[{"op":"drive","throttle":25,"duration_s":0.8}]}
"慢慢倒退一下"->{"ok":true,"steps":[{"op":"drive","throttle":-20,"duration_s":0.8}]}
"云台往上抬看上面"->{"ok":true,"steps":[{"op":"gimbal","up":15}]}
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
    yaw_left_sign: int = -1          # 左转时遥测 yaw_deg 变化极性（-1=右转增大/左转减小，实车默认；+1=左转增大）
    rotate_tol_deg: float = 3.0      # 定角收敛死区（度；10Hz 遥测 + akeman 原地差速默认 3.0°）
    rotate_loose_tol_deg: float = 5.0  # 反复过零阻尼或达最大微调拍数后的可接受收口容差（度）
    rotate_pulse_min_turn: int = 28  # 小误差短脉冲最小起步 turn（适配闭环速度环；推不动时自适应温和递增）
    rotate_spot_turn: int = 45       # 大误差连续慢转 turn
    rotate_pulse_ms: int = 120       # 小误差单次点动脉冲基准时长（ms）
    pitch_min: int = GIMBAL_PITCH_MIN
    pitch_max: int = GIMBAL_PITCH_MAX
    yaw_min: int = GIMBAL_YAW_MIN
    yaw_max: int = GIMBAL_YAW_MAX
    sonar_min: int = SONAR_MIN
    sonar_max: int = SONAR_MAX
    level_min: int = LEVEL_MIN
    level_max: int = LEVEL_MAX

    def __post_init__(self) -> None:
        float_fields = (
            "max_reverse_duration_s", "min_duration_s", "max_duration_s",
            "max_total_drive_s", "min_wait_s", "max_wait_s",
            "u_turn_s", "spin_circle_s", "rotate_tol_deg", "rotate_loose_tol_deg",
        )
        for name in float_fields:
            val = getattr(self, name)
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)) or float(val) <= 0.0:
                raise ValueError(f"VoiceLimits.{name} 必须为有限正数，收到 {val!r}")
        for name, lo, hi in (
            ("max_forward_throttle", 1, 100),
            ("max_reverse_throttle", 1, 100),
            ("max_turn", 1, 100),
            ("max_steps", 1, 20),
            ("spot_turn", 1, 100),
            ("rotate_pulse_min_turn", 1, 100),
            ("rotate_spot_turn", 1, 100),
            ("rotate_pulse_ms", 10, 2000),
        ):
            val = getattr(self, name)
            if isinstance(val, bool) or not isinstance(val, int) or not (lo <= val <= hi):
                raise ValueError(f"VoiceLimits.{name} 需在 [{lo}, {hi}] 内，收到 {val!r}")
        if self.yaw_left_sign not in (-1, 1):
            raise ValueError(f"VoiceLimits.yaw_left_sign 仅允许 -1 或 1，收到 {self.yaw_left_sign!r}")
        if self.min_duration_s > self.max_duration_s or self.max_duration_s > 30.0:
            raise ValueError("VoiceLimits duration 范围非法（要求 0 < min_duration_s <= max_duration_s <= 30）")
        if self.max_reverse_duration_s > 10.0:
            raise ValueError("VoiceLimits.max_reverse_duration_s 超过硬上限 10s")
        if self.max_total_drive_s < self.min_duration_s or self.max_total_drive_s > 60.0:
            raise ValueError("VoiceLimits.max_total_drive_s 范围非法（硬上限 60s）")
        if self.min_wait_s > self.max_wait_s or self.max_wait_s > 30.0:
            raise ValueError("VoiceLimits wait 范围非法")
        if self.rotate_tol_deg > self.rotate_loose_tol_deg or self.rotate_loose_tol_deg > 45.0:
            raise ValueError("VoiceLimits rotate_tol 范围非法")
        for lo_name, hi_name, hard_lo, hard_hi in (
            ("pitch_min", "pitch_max", 0, 180),
            ("yaw_min", "yaw_max", 0, 180),
            ("sonar_min", "sonar_max", 0, 180),
            ("level_min", "level_max", 0, 100),
        ):
            lo_v, hi_v = getattr(self, lo_name), getattr(self, hi_name)
            if not (hard_lo <= lo_v <= hi_v <= hard_hi):
                raise ValueError(f"VoiceLimits {lo_name}/{hi_name} 范围非法: [{lo_v}, {hi_v}]")


@dataclass
class VoicePlan:
    """LLM 或 Fast-Path 解析出的原始结构化动作计划。"""

    ok: bool
    steps: List[Dict[str, Any]] = field(default_factory=list)
    reason: str = ""
    source: str = "llm"       # "fastpath" | "llm"
    latency_ms: float = 0.0
    raw_json: str = ""
    context_subject: str = ""  # 仅由本地 ShortTermContext 设置，用于短程外设指代授权


def fp_ok(steps: List[Dict[str, Any]], *, context_subject: str = "") -> VoicePlan:
    """构造 0ms 确定性成功计划。"""
    return VoicePlan(ok=True, steps=steps, source="fastpath", latency_ms=0.0, context_subject=context_subject)


def fp_rej(reason: str) -> VoicePlan:
    """构造 0ms 确定性拒答计划。"""
    return VoicePlan(ok=False, steps=[], reason=reason, source="fastpath", latency_ms=0.0)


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
    if op == "reset_yaw":
        return "重置偏航角(偏航清零)"
    if op == "query":
        return f"状态查询({step.get('topic', 'overview')})"
    return op


def format_steps_reply(steps: List[Dict[str, Any]], clamped: bool = False) -> str:
    """根据已校验/钳位后的完整步骤列表生成中文回显。"""
    if not steps:
        return "无可执行动作"
    text = " → ".join(format_step_reply(s) for s in steps)
    return f"{text}（已限幅）" if clamped else text
