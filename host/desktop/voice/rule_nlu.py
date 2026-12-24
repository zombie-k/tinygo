"""host/desktop/voice/rule_nlu.py — 0ms 安全快通道 + 智能分句槽位 NLU + 句内主体继承。"""

from __future__ import annotations

import re
from typing import Any, Dict, List, Optional, Tuple

from .normalizer import NormalizedText, normalize_text
from .schema import (
    CHASSIS_MODE_KWS,
    CHASSIS_SUBJECT_KWS,
    GIMBAL_SUBJECT_KWS,
    PERIPHERAL_SUBJECT_KWS,
    SONAR_SUBJECT_KWS,
    STEER_SUBJECT_KWS,
    VISION_SUBJECT_KWS,
    VoiceLimits,
    VoicePlan,
    is_failsafe_unlock_phrase,
)

# 一级硬急停词：全句最高优先级，永不放过
_HARD_STOP_CN = ("急停", "刹车", "别动", "站住", "快停", "停车", "立即停", "马上停", "立刻停", "紧急停止")
_HARD_STOP_EN = re.compile(r"\b(?:emergency\s*stop|e-?stop|halt|stop)\b", re.IGNORECASE)

# 独立无时长/无后续动作时的 0ms 急停词（先剥离“停止追踪/跟踪/跟随”避免误锁 Failsafe）
_STANDALONE_STOP_SET = frozenset({"停", "停下", "停下来", "停止", "暂停", "停一停"})

# 负向停词与高危撞击词
_NEGATIVE_STOP_SET = frozenset({"不要停", "别停", "不停", "别停下", "不要停下"})
_DANGEROUS_CRASH_RE = re.compile(r"撞过去|撞墙|撞上去|冲撞|撞击|撞死|撞翻|撞他|撞它")

# 明确清锁词（不含“确认安全”时 0ms 拒绝，绝不送 LLM）
_RAW_CLEAR_FAULT_RE = re.compile(r"(?:清除|解除|清)(?:故障锁存|故障|锁存)")

# 枚举外设回中连接符保护：“云台、声呐都回中”不拆成两个孤立分句
_MULTI_TARGET_ENUM_RE = re.compile(
    r"(云台|镜头|摄像头|声呐|超声波|超声|前轮|转向)、(云台|镜头|摄像头|声呐|超声波|超声|前轮|转向)"
)

# 弧线转向短语内的连词保护：“前进并左转2秒”不拆句
_CURVE_CONJ_RE = re.compile(
    r"(前进|往前|向前|后退|往后|向后|倒车)(同时|并且|并)((?:往|向)?[左右](?:转|偏|拐))"
)
_CURVE_PLACEHOLDER = "\x00"

# 分句分隔符：标点 + 连词（句首“再”及“再次/再来”不切分）
_CLAUSE_SEP_RE = re.compile(
    r"[，,；;、]|然后|接着|之后|最后|并且|而且|并|(?<=.)再(?!次|来)"
)

# 模糊句 0ms 引导式拒答
_AMBIGUOUS_VISION_RE = re.compile(
    r"^(?:模式切换|切换|切|打开|开启|进入)?(?:到|为|成)?视觉(?:模式)?$"
)
_AMBIGUOUS_MODE_RE = re.compile(
    r"^(?:模式切换|切换模式|切模式|换模式|换个模式)$"
)
_AMBIGUOUS_AUTO_RE = re.compile(
    r"^(?:让)?(?:它|小车|车子)?自己开$|^自动驾驶$|^自动开$|^自由行驶$"
)
_AMBIGUOUS_TURN_RE = re.compile(
    r"^(?:转|转一下|转一转|拐|拐一下|动|动一下)$"
)
_AMBIGUOUS_SPEED_RE = re.compile(
    r"^(?:再)?(?:快一点|快点|加快|加速|提速|慢一点|慢点|减速|降速)$"
)

# 任何控车关键词（用于识别超长纯闲聊）
_ANY_CONTROL_KWS = (
    *GIMBAL_SUBJECT_KWS,
    *SONAR_SUBJECT_KWS,
    *CHASSIS_SUBJECT_KWS,
    *STEER_SUBJECT_KWS,
    *VISION_SUBJECT_KWS,
    *CHASSIS_MODE_KWS,
    "左", "右", "前", "后", "停", "等", "回中", "归中", "居中", "复位",
    "模式", "速度", "档位", "限速", "撤防", "武装", "故障", "锁存",
    "偏航", "陀螺仪", "imu", "yaw", "状态", "电量", "电池", "电压", "距离", "障碍", "连接", "连上",
)

# ─── 只读状态查询（100% 本地 0ms 接管，零写动作风险）───
_QUERY_BATTERY_RE = re.compile(
    r"(?:电量|电池|电压|还有多少电|剩多少电|电还有多少|多少电)"
)
_QUERY_LINK_RE = re.compile(
    r"^(?:(?:现在|当前|小车)?(?:连上了吗|连上没|连着吗|在线吗|连接上了吗|断开了吗|断开没|"
    r"(?:查看|查询|汇报|看看)?(?:连接|链路|串口|网络|通信|通讯|udp|ps2)(?:状态|情况|怎么样|正常吗)?)|"
    r"ps2(?:连上了吗|连上没|在线吗|正常吗))$"
)
_QUERY_DISTANCE_RE = re.compile(
    r"^(?:(?:前面|前方|前面离|前方离)?(?:障碍物?|超声|超声波|声呐)?(?:有多远|多远|距离(?:多少|是多少)?)|"
    r"(?:前方|前面|当前)?(?:测距|超声距离|障碍距离)(?:多少|是多少)?|"
    r"(?:前方|前面)?(?:有障碍物?吗|有没有障碍物?|有东西挡着吗|挡着了吗|空吗)|"
    r"(?:左右)?红外(?:状态|触发了吗|正常吗|怎么样))$"
)
_QUERY_GIMBAL_RE = re.compile(
    r"^(?:(?:当前|现在)?(?:云台|镜头|摄像头|相机)(?:现在|当前)?(?:几度|多少度|什么角度|角度(?:多少|是多少)?|朝哪(?:里|儿)?|在哪(?:里|儿)?|位置|状态)|"
    r"(?:查询|查看|汇报)(?:当前)?(?:云台|镜头|摄像头)(?:角度|位置|状态)?)$"
)
_QUERY_SONAR_RE = re.compile(
    r"^(?:(?:当前|现在)?(?:声呐|超声波?|雷达)(?:舵机)?(?:现在|当前)?(?:几度|多少度|什么角度|角度(?:多少|是多少)?|朝哪(?:里|儿)?|位置|状态)|"
    r"(?:查询|查看|汇报)(?:当前)?(?:声呐|超声波?)(?:角度|位置|状态)?)$"
)
_QUERY_IMU_RE = re.compile(
    r"^(?:(?:当前|现在)?(?:imu)?(?:偏航角?|yaw|陀螺仪)(?:现在|当前)?(?:多少|几度|是多少|角度(?:多少)?|读数|数值|正常吗|好不好|状态|怎么样)|"
    r"(?:imu|陀螺仪)(?:正常吗|就绪了吗|好着吗|状态|怎么样)|"
    r"(?:查询|查看|汇报)(?:当前)?(?:偏航角?|imu|陀螺仪)(?:状态|角度)?)$"
)
_QUERY_SPEED_RE = re.compile(
    r"^(?:(?:现在|当前)?(?:速度档位?|档位|限速|速度|轮速|车速|转向策略|转向模式|速度闭环)(?:现在|当前)?(?:多少|几档|多快|是什么|怎么样|开着吗|状态)|"
    r"(?:查询|查看|汇报)(?:当前)?(?:速度档位?|档位|速度|轮速|转向策略)|"
    r"(?:现在|当前)多快)$"
)
_QUERY_MODE_RE = re.compile(
    r"^(?:(?:现在|当前)?(?:处于|是)?(?:什么|啥)模式|"
    r"(?:现在|当前)模式(?:是什么)?|"
    r"(?:查询|查看|汇报)(?:当前)?模式|"
    r"(?:小车|现在|当前)?(?:在干嘛|在干什么)|"
    r"(?:当前|现在)?(?:控制权|谁在控(?:制)?|视觉模式)(?:是什么|归谁|怎么样)?|"
    r"(?:现在|当前)?(?:武装了吗|解锁了吗|故障了吗|锁存了吗|在追踪吗|在跟踪吗))$"
)
_QUERY_OVERVIEW_RE = re.compile(
    r"^(?:(?:汇报|报告|查看|查询|播报|说说|告诉我)(?:一下)?(?:当前|现在|小车|系统|整车)?(?:整体|全部|综合)?状态|"
    r"(?:现在|当前)(?:是什么|什么|啥)状态|"
    r"(?:当前|现在|系统|小车|整车)状态(?:怎么样|如何)?|"
    r"(?:小车)?怎么样了|状态总览)$"
)

_RESET_YAW_RE = re.compile(
    r"^(?:(?:重置|归零|清零|复位|校准)(?:imu)?(?:偏航角?|陀螺仪|yaw)|"
    r"(?:imu)?(?:偏航角?|陀螺仪|yaw)(?:归零|清零|重置|复位))$"
)

# ─── 分句级槽位正则 ───
_DISARM_CLAUSE_RE = re.compile(
    r"^(?:别跟了|不要跟了|(?:停止|退出|取消)(?:追踪|跟踪|跟随)|撤防|解除武装|disarm)$"
)
_WAIT_DUR_RE = re.compile(r"^(?:停|暂停|等|等待)(?:个)?(?P<dur>\d+(?:\.\d+)?)秒$")
_WAIT_SHORT_RE = re.compile(r"^(?:停|暂停|等|等待)(?:一下|一会|一会儿)?$")

_CENTER_VERB_RE = re.compile(r"回中|归中|居中|复位|回正|归正|复原|还原")

_VISION_RESET_RE = re.compile(r"^(?:复位|重置)(?:视觉)?(?:跟踪器|追踪器)$")
_VISION_DETECT_RE = re.compile(
    r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?(?:视觉检测|仅检测|只检测|目标检测)(?:模式)?$"
)
_VISION_STREAM_RE = re.compile(
    r"^(?:模式切换|切换|切|开启|打开|进入|回到|改为|改成)?(?:到|为|成)?(?:纯图传|仅图传|只图传|图传)(?:模式)?$"
)
_VISION_TRACK_RE = re.compile(
    r"^(?:模式切换|切换|切|开启|打开|进入|开始|改为|改成|用)?(?:到|为|成)?"
    r"(?P<tmode>纯?云台|级联|纯?底盘|gimbal|cascade|chassis)?"
    r"(?:视觉|目标)?(?:追踪|跟踪|跟随)(?:模式)?$"
    r"|^跟着我$"
)
_VISION_TRACK_MODE_ONLY_RE = re.compile(
    r"^(?:追踪方式|跟踪方式|跟随方式)?(?:切换|切|改为|改成|设为|换|用)?(?:到|为|成)?"
    r"(?P<tmode>纯?云台|级联|纯?底盘|gimbal|cascade|chassis)(?:追踪|跟踪|跟随)?(?:方式|模式)?$"
)

_MODE_RC_RE = re.compile(
    r"^(?:(?:模式切换|切换|切|回到|进入|改为|改成)(?:到|为|成)?(?:rc|遥控|手动遥控|手动)(?:模式)?|(?:rc|遥控)模式|rc)$"
)
_MODE_LINE_RE = re.compile(
    r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?(?:自动)?循迹(?:模式)?$"
)
_MODE_AVOID_RE = re.compile(
    r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?(?:自动)?避障(?:模式)?$"
)
_MODE_OFFBOARD_RE = re.compile(
    r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?offboard(?:模式)?$"
)

_STEER_AK_RE = re.compile(
    r"^(?:模式切换|切换|切|改为|改成|设为|用|使用)?(?:到|为|成)?阿克曼(?:转向)?(?:策略|模式)?$"
)
_STEER_AR_RE = re.compile(
    r"^(?:模式切换|切换|切|改为|改成|设为|用|使用)?(?:到|为|成)?差速(?:转向)?(?:策略|模式)?$"
)

_LEVEL_ABS_RE = re.compile(
    r"^(?:底盘)?(?:速度档位?|档位|限速|速度上限)(?:调到|调至|调成|设为|设置为|改成|改为|到|为)?(?P<val>\d+)(?:档)?$"
)
_LEVEL_REL_RE = re.compile(
    r"^(?:底盘)?(?:速度档位?|档位|限速)(?P<op>调高|提高|增加|加|上调|高|调低|降低|减少|减|下调|低)(?P<val>\d+)?(?:档)?$"
)

# 声呐槽位
_SONAR_PREFIX = r"(?:超声波|超声|声呐|雷达)?"
_SONAR_ABS_RE = re.compile(
    rf"^{_SONAR_PREFIX}(?:角度)?(?:转向|转到|调到|调至|设到|设为|到|为|转)?(?P<ang>\d+)度$"
)
_SONAR_REL_RE = re.compile(
    rf"^{_SONAR_PREFIX}(?:向|往)?(?P<dir>[左右])(?:转|偏|旋|移|调|微调|看)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点))$"
)
_SONAR_PRESET_TABLE: Tuple[Tuple[re.Pattern[str], int], ...] = (
    (re.compile(rf"^{_SONAR_PREFIX}(?:看|朝|转到|转向|面向|扫|指向)?(?:左前方|左前)$"), 135),
    (re.compile(rf"^{_SONAR_PREFIX}(?:看|朝|转到|转向|面向|扫|指向)?(?:右前方|右前)$"), 45),
    (re.compile(rf"^{_SONAR_PREFIX}(?:看|朝|转到|转向|面向|扫|指向)?(?:正前方|正前|前方|前面|正中|中间)$"), 90),
    (re.compile(rf"^{_SONAR_PREFIX}(?:(?:看|朝|转到|转向|面向|扫|指向)?(?:正左|最左|左边|左侧|左面)|(?:向|往)?左(?:看|转|偏|扫))$"), 180),
    (re.compile(rf"^{_SONAR_PREFIX}(?:(?:看|朝|转到|转向|面向|扫|指向)?(?:正右|最右|右边|右侧|右面)|(?:向|往)?右(?:看|转|偏|扫))$"), 0),
)

# 云台槽位
_GIMBAL_PREFIX = r"(?:云台|摄像头|摄像机|镜头|相机)?"
_GIMBAL_ABS_YAW_RE = re.compile(r"(?:水平|yaw)(?:角)?(?:转到|调到|调至|设为|到|为)?(?P<val>\d+)度?")
_GIMBAL_ABS_PITCH_RE = re.compile(r"(?:俯仰|仰角|pitch)(?:角)?(?:转到|调到|调至|设为|到|为)?(?P<val>\d+)度?")
_GIMBAL_UP_RE = re.compile(r"(?:抬头|往上抬|向上抬|上抬|往上仰|仰起|往上|向上|看天空?)(?:看)?(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?")
_GIMBAL_DOWN_RE = re.compile(r"(?:低头|往下低|向下低|下压|往下压|俯下|往下|向下|看地面?)(?:看)?(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?")
_GIMBAL_LEFT_RE = re.compile(r"(?:向|往)?左(?:转|旋|偏|移|看)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?")
_GIMBAL_RIGHT_RE = re.compile(r"(?:向|往)?右(?:转|旋|偏|移|看)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?")
_GIMBAL_HORIZON_RE = re.compile(rf"^{_GIMBAL_PREFIX}平视$")

# 底盘槽位
_CHASSIS_LEAD = r"(?:小车|车身|车辆|车子|底盘)?"
_SPEED_MOD = r"(?:(?P<speed>慢慢地?|慢点|慢速|稍微|轻轻地?|快点|快速|全速|中速|正常)(?:地|的)?)?"
_ROTATE_DEG_RE = re.compile(
    rf"^{_CHASSIS_LEAD}(?:原地)?(?:向|往)?(?P<dir>[左右])?(?:转|旋|旋转|偏)(?:个)?(?P<deg>\d+)度$"
)
_ROTATE_CIRCLE_RE = re.compile(
    rf"^{_CHASSIS_LEAD}(?:原地(?P<dir1>[左右])?(?:转圈|旋转)|(?:向|往)?(?P<dir2>[左右])?转圈)$"
)
_ROTATE_UTURN_RE = re.compile(
    rf"^{_CHASSIS_LEAD}(?:原地(?P<dir1>[左右])?调头|(?:向|往)?(?P<dir2>[左右])?(?:调头|转身)|向后转)$"
)
_SPOT_DRIVE_RE = re.compile(
    rf"^{_CHASSIS_LEAD}原地(?P<dir>[左右])?(?:(?P<kind>转圈|调头|旋转)|转)(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒)?$"
)
_CURVE_DRIVE_FB_RE = re.compile(
    rf"^{_CHASSIS_LEAD}{_SPEED_MOD}(?P<fb>前进|往前|向前|直行|后退|往后|向后|倒车)"
    rf"(?:同时|并且|并)?(?:向|往)?(?P<dir>[左右])(?:转|偏|拐)(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒)?$"
)
_CURVE_DRIVE_DIAG_RE = re.compile(
    rf"^{_CHASSIS_LEAD}{_SPEED_MOD}(?:向|往)?(?P<dir>[左右])(?P<fb>前方|后方)"
    rf"(?:走|开|前进|后退|移动|拐|转)?(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒)?$"
)
_CURVE_DRIVE_TURN_DUR_RE = re.compile(
    rf"^{_CHASSIS_LEAD}{_SPEED_MOD}(?:向|往)?(?P<dir>[左右])(?:拐弯|转弯|拐|转)(?:个)?(?P<dur>\d+(?:\.\d+)?)秒$"
)
_CURVE_DRIVE_TURN_ONLY_RE = re.compile(
    rf"^{_CHASSIS_LEAD}{_SPEED_MOD}(?:向|往)?(?P<dir>[左右])(?:拐弯|转弯)$"
)
_STRAIGHT_FWD_RE = re.compile(
    rf"^{_CHASSIS_LEAD}{_SPEED_MOD}(?:前进|往前走?|向前走?|前行|直行|直走|往前挪|向前挪|往前开|向前开|往前面走?)"
    rf"(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒|(?P<tiny>一点|两步))?$"
)
_STRAIGHT_REV_RE = re.compile(
    rf"^{_CHASSIS_LEAD}{_SPEED_MOD}(?:后退|往后退?|向后退?|倒车|退后|倒退|往后倒|向后倒|往后挪|往后开)"
    rf"(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒|(?P<tiny>一点|两步))?$"
)

# 显式纯底盘强标记（出现时打断外设主体继承，切回 chassis）
_CHASSIS_BREAK_INHERIT_KWS = (
    "原地", "底盘", "小车", "车身", "车辆", "车子",
    "前进", "往前", "向前", "前行", "直行", "直走",
    "后退", "往后", "向后", "倒车", "退后", "倒退",
    "调头", "转圈", "拐弯", "转弯",
)


def split_clauses(norm_text: str) -> List[str]:
    """智能分句：保护枚举回中与弧线转向内连词，切分逗号/分号/连词多步指令。"""
    s = str(norm_text or "").strip()
    if not s:
        return []
    # 保护“云台、声呐都回中”中的顿号
    if _CENTER_VERB_RE.search(s):
        s = _MULTI_TARGET_ENUM_RE.sub(r"\1和\2", s)
    # 保护“前进并左转2秒”中的并/并且/同时
    protected: List[str] = []

    def _mask_curve(m: re.Match[str]) -> str:
        protected.append(m.group(0))
        return f"{_CURVE_PLACEHOLDER}{len(protected) - 1}{_CURVE_PLACEHOLDER}"

    s = _CURVE_CONJ_RE.sub(_mask_curve, s)
    parts = [p.strip() for p in _CLAUSE_SEP_RE.split(s)]
    out: List[str] = []
    for p in parts:
        if not p:
            continue
        for idx, orig in enumerate(protected):
            p = p.replace(f"{_CURVE_PLACEHOLDER}{idx}{_CURVE_PLACEHOLDER}", orig)
        p = re.sub(r"^[，,；;、\s]+|[，,；;、\s]+$", "", p)
        if p:
            out.append(p)
    return out


def detect_clause_subject(clause: str) -> Optional[str]:
    """识别分句的显式主体标签。"""
    low = clause.lower()
    if any(k in low for k in GIMBAL_SUBJECT_KWS):
        return "gimbal"
    if any(k in low for k in SONAR_SUBJECT_KWS):
        return "sonar"
    if any(k in low for k in _CHASSIS_BREAK_INHERIT_KWS):
        return "chassis"
    if any(k in low for k in VISION_SUBJECT_KWS):
        return "vision"
    if any(k in low for k in CHASSIS_MODE_KWS):
        return "mode"
    if any(k in low for k in STEER_SUBJECT_KWS):
        return "steer"
    return None


def _speed_values(speed_word: Optional[str]) -> Tuple[int, int]:
    """根据速度修饰词返回 (fwd_thr, rev_thr)。"""
    sw = speed_word or ""
    if any(k in sw for k in ("慢", "稍微", "轻轻")):
        return 25, -20
    if any(k in sw for k in ("快", "全速")):
        return 45, -30
    return 35, -25


def _parse_center_clause(compact: str) -> Optional[List[Dict[str, Any]]]:
    if not _CENTER_VERB_RE.search(compact):
        return None
    if "跟踪器" in compact or "追踪器" in compact:
        return None
    if any(k in compact for k in ("偏航", "陀螺仪", "yaw")):
        return None
    # 必须是纯回中指令，不含运动/角度等其他操作
    if re.search(r"\d+(?:度|秒)", compact):
        return None

    targets: List[Tuple[int, str]] = []
    for kws, tgt in (
        (("云台", "镜头", "摄像头", "相机", "摄像机"), "gimbal"),
        (("声呐", "超声波", "超声", "雷达"), "sonar"),
        (("转向", "前轮"), "steering"),
    ):
        pos = [compact.find(k) for k in kws if k in compact]
        if pos:
            targets.append((min(pos), tgt))
    if targets:
        targets.sort(key=lambda x: x[0])
        return [{"op": "center", "target": tgt} for _, tgt in targets]

    if re.match(r"^(?:全部|所有|全|外设|全都|都)?(?:外设)?(?:都)?(?:回中|归中|居中|复位|回正|归正)$", compact):
        return [{"op": "center", "target": "all"}]
    return None


def _parse_vision_clause(compact: str) -> Optional[List[Dict[str, Any]]]:
    if _VISION_RESET_RE.match(compact):
        return [{"op": "vision", "reset_tracker": True}]
    if _VISION_DETECT_RE.match(compact):
        return [{"op": "vision", "vision_mode": "detect"}]
    if _VISION_STREAM_RE.match(compact):
        return [{"op": "vision", "vision_mode": "stream"}]
    m = _VISION_TRACK_RE.match(compact)
    if m:
        step: Dict[str, Any] = {"op": "vision", "vision_mode": "track"}
        tm_raw = m.groupdict().get("tmode")
        if tm_raw:
            step["track_mode"] = _map_track_mode(tm_raw)
        return [step]
    m2 = _VISION_TRACK_MODE_ONLY_RE.match(compact)
    if m2 and ("追踪" in compact or "跟踪" in compact or "跟随" in compact or "级联" in compact):
        return [{"op": "vision", "track_mode": _map_track_mode(m2.group("tmode"))}]
    return None


def _map_track_mode(raw: str) -> str:
    if "云台" in raw or raw == "gimbal":
        return "gimbal"
    if "底盘" in raw or raw == "chassis":
        return "chassis"
    return "cascade"


def _parse_sonar_clause(compact: str) -> Tuple[Optional[List[Dict[str, Any]]], Optional[str]]:
    # 防误用：声呐不支持按秒持续旋转或转圈/调头/360度
    if re.search(r"\d+(?:\.\d+)?秒|原地|转圈|调头|360度", compact):
        return None, "声呐舵机仅支持 0°~180° 角度定位，不支持按秒持续旋转或转圈"

    m_rel = _SONAR_REL_RE.match(compact)
    if m_rel:
        deg = int(m_rel.group("deg")) if m_rel.group("deg") else 15
        # 声呐极性：左加(+)、右减(-)（180=正左, 90=正前, 0=正右）
        delta = deg if m_rel.group("dir") == "左" else -deg
        return [{"op": "sonar", "delta": delta}], None

    m_abs = _SONAR_ABS_RE.match(compact)
    if m_abs:
        return [{"op": "sonar", "angle": int(m_abs.group("ang"))}], None

    for pat, ang in _SONAR_PRESET_TABLE:
        if pat.match(compact):
            return [{"op": "sonar", "angle": ang}], None

    return None, None


def _parse_gimbal_clause(compact: str) -> Tuple[Optional[List[Dict[str, Any]]], Optional[str]]:
    # 防误用：云台不支持按秒持续运动或底盘原地/转圈/调头
    if re.search(r"\d+(?:\.\d+)?秒|原地|转圈|调头", compact):
        return None, "云台仅支持按角度转动，请指定角度（如“云台左转30度”“云台抬头20度”）"

    if _GIMBAL_HORIZON_RE.match(compact):
        return [{"op": "gimbal", "level_horizon": True}], None

    # 绝对角度（需明确带“水平/yaw”或“俯仰/pitch”）
    m_yaw = _GIMBAL_ABS_YAW_RE.search(compact)
    m_pitch = _GIMBAL_ABS_PITCH_RE.search(compact)
    if m_yaw or m_pitch:
        step: Dict[str, Any] = {"op": "gimbal"}
        if m_pitch:
            step["pitch"] = int(m_pitch.group("val"))
        if m_yaw:
            step["yaw"] = int(m_yaw.group("val"))
        return [step], None

    # 相对微调（支持单句内同时含垂直+水平，如“云台抬头20度左转30度”；含未识别自由口语时交 LLM）
    step = {"op": "gimbal"}
    has_rel = False
    rem = re.sub(r"^(?:云台|摄像头|摄像机|镜头|相机)", "", compact)
    for key, pat, def_deg in (
        ("up", _GIMBAL_UP_RE, 15),
        ("down", _GIMBAL_DOWN_RE, 15),
        ("left", _GIMBAL_LEFT_RE, 20),
        ("right", _GIMBAL_RIGHT_RE, 20),
    ):
        m = pat.search(rem)
        if m:
            if m.group("deg"):
                step[key] = int(m.group("deg"))
            elif m.group("tiny"):
                step[key] = 10
            else:
                step[key] = def_deg
            rem = rem[:m.start()] + rem[m.end():]
            has_rel = True

    if has_rel:
        if ("up" in step and "down" in step) or ("left" in step and "right" in step):
            return None, "云台同一分句不能同时指定相反方向"
        # 若剔除云台主体与已匹配动作后仍残留自由口语词，交由 LLM 兜底
        leftover = re.sub(r"(?:稍微|轻轻|慢慢|点|一下|一会|再|并|然后|的|地|把)+", "", rem)
        if leftover:
            return None, None
        return [step], None

    return None, None


def _parse_chassis_clause(compact: str, limits: VoiceLimits) -> Optional[List[Dict[str, Any]]]:
    spot_turn = max(1, min(int(limits.spot_turn), int(limits.max_turn)))

    # 1. 定角闭环旋转（如 原地左转10度 / 右转30度 / 原地转360度(原转一圈) / 半圈(180度)）
    m_deg = _ROTATE_DEG_RE.match(compact)
    if m_deg:
        deg = int(m_deg.group("deg"))
        direction = m_deg.group("dir")
        if deg > 0 and (direction is not None or deg in (90, 180, 360, 720)):
            key = "left_deg" if direction == "左" else "right_deg"
            return [{"op": "rotate", key: deg}]

    # 2. 无时长原地转圈(360°) / 原地调头(180°)
    for pat, deg in ((_ROTATE_CIRCLE_RE, 360), (_ROTATE_UTURN_RE, 180)):
        m = pat.match(compact)
        if m:
            gd = m.groupdict()
            direction = gd.get("dir1") or gd.get("dir2") or "右"
            key = "left_deg" if direction == "左" else "right_deg"
            return [{"op": "rotate", key: deg}]

    # 3. 显式按秒原地转（含“原地左转”“原地左转2秒”“原地转圈3秒”“原地调头2秒”）
    m_spot = _SPOT_DRIVE_RE.match(compact)
    if m_spot:
        direction = m_spot.group("dir") or "右"
        kind = m_spot.group("kind")
        dur_s = m_spot.group("dur")
        # 若是原地转圈/调头/旋转且无秒数，前面已经命中闭环 rotate；这里只接管带秒数或纯“原地左右转”
        if kind and not dur_s:
            return None
        turn_val = -spot_turn if direction == "左" else spot_turn
        dur_val = round(float(dur_s), 2) if dur_s else 1.0
        return [{"op": "drive", "throttle": 0, "turn": turn_val, "duration_s": dur_val}]

    # 4. 弧线转向 drive（根治“向左拐弯两秒”被误判为 rotate）
    m_cfb = _CURVE_DRIVE_FB_RE.match(compact)
    if m_cfb:
        fwd_thr, rev_thr = _speed_values(m_cfb.group("speed"))
        is_fwd = m_cfb.group("fb") in ("前进", "往前", "向前", "直行")
        thr = min(fwd_thr, 30) if is_fwd else rev_thr
        trn = -35 if m_cfb.group("dir") == "左" else 35
        dur = round(float(m_cfb.group("dur")), 2) if m_cfb.group("dur") else 1.0
        return [{"op": "drive", "throttle": thr, "turn": trn, "duration_s": dur}]

    m_diag = _CURVE_DRIVE_DIAG_RE.match(compact)
    if m_diag:
        fwd_thr, rev_thr = _speed_values(m_diag.group("speed"))
        is_fwd = m_diag.group("fb") == "前方"
        thr = min(fwd_thr, 30) if is_fwd else rev_thr
        trn = -35 if m_diag.group("dir") == "左" else 35
        dur = round(float(m_diag.group("dur")), 2) if m_diag.group("dur") else 1.0
        return [{"op": "drive", "throttle": thr, "turn": trn, "duration_s": dur}]

    for pat in (_CURVE_DRIVE_TURN_DUR_RE, _CURVE_DRIVE_TURN_ONLY_RE):
        m_ct = pat.match(compact)
        if m_ct:
            fwd_thr, _ = _speed_values(m_ct.group("speed"))
            thr = min(fwd_thr, 30)
            trn = -35 if m_ct.group("dir") == "左" else 35
            dur_str = m_ct.groupdict().get("dur")
            dur = round(float(dur_str), 2) if dur_str else 1.0
            return [{"op": "drive", "throttle": thr, "turn": trn, "duration_s": dur}]

    # 5. 直线前进 / 后退
    m_fwd = _STRAIGHT_FWD_RE.match(compact)
    if m_fwd:
        fwd_thr, _ = _speed_values(m_fwd.group("speed"))
        tiny = bool(m_fwd.group("tiny")) or ("挪" in compact)
        if tiny and not m_fwd.group("dur"):
            thr = min(fwd_thr, 25)
            dur = 0.8
        else:
            thr = fwd_thr
            dur = round(float(m_fwd.group("dur")), 2) if m_fwd.group("dur") else 1.0
        return [{"op": "drive", "throttle": thr, "turn": 0, "duration_s": dur}]

    m_rev = _STRAIGHT_REV_RE.match(compact)
    if m_rev:
        _, rev_thr = _speed_values(m_rev.group("speed"))
        tiny = bool(m_rev.group("tiny")) or ("挪" in compact)
        dur = 0.8 if (tiny and not m_rev.group("dur")) else (round(float(m_rev.group("dur")), 2) if m_rev.group("dur") else 1.0)
        return [{"op": "drive", "throttle": rev_thr, "turn": 0, "duration_s": dur}]

    return None


def _can_merge_gimbal(prev: Dict[str, Any], nxt: Dict[str, Any]) -> bool:
    if prev.get("op") != "gimbal" or nxt.get("op") != "gimbal":
        return False
    # 仅合并相邻相对微调，且不同轴、不冲突
    abs_keys = ("pitch", "yaw", "level_horizon")
    if any(k in prev or k in nxt for k in abs_keys):
        return False
    prev_v = ("up" in prev or "down" in prev)
    nxt_v = ("up" in nxt or "down" in nxt)
    prev_h = ("left" in prev or "right" in prev)
    nxt_h = ("left" in nxt or "right" in nxt)
    return not (prev_v and nxt_v) and not (prev_h and nxt_h)


def _parse_query(compact: str) -> Optional[VoicePlan]:
    """100% 本地 0ms 识别 9 类只读状态查询，零写动作风险。"""
    if not compact:
        return None
    # 明确含控制动词（如“调到50”“切到”“抬头20度”）时不误判为查询
    if _QUERY_BATTERY_RE.search(compact):
        return VoicePlan(ok=True, steps=[{"op": "query", "topic": "battery"}], source="fastpath", latency_ms=0.0)
    for pat, topic in (
        (_QUERY_LINK_RE, "link"),
        (_QUERY_DISTANCE_RE, "distance"),
        (_QUERY_GIMBAL_RE, "gimbal"),
        (_QUERY_SONAR_RE, "sonar"),
        (_QUERY_IMU_RE, "imu"),
        (_QUERY_SPEED_RE, "speed"),
        (_QUERY_MODE_RE, "mode"),
        (_QUERY_OVERVIEW_RE, "overview"),
    ):
        if pat.match(compact):
            return VoicePlan(ok=True, steps=[{"op": "query", "topic": topic}], source="fastpath", latency_ms=0.0)
    return None


def _parse_single_clause(
    clause: str,
    *,
    inherited_subject: Optional[str],
    has_other_clauses: bool,
    limits: VoiceLimits,
) -> Tuple[Optional[List[Dict[str, Any]]], Optional[str], Optional[str]]:
    """解析单个分句，返回 (steps_or_None, next_subject, reject_reason_or_None)。"""
    compact = re.sub(r"[\s：:]+", "", clause).lower()
    if not compact:
        return None, inherited_subject, None

    # 1. 退权/撤防
    if _DISARM_CLAUSE_RE.match(compact):
        return [{"op": "disarm"}], None, None

    # 2. 等待（带时长，或复合句中的“停一下/暂停/等一下”，或独立“等一下”）
    m_wd = _WAIT_DUR_RE.match(compact)
    if m_wd:
        dur = round(float(m_wd.group("dur")), 2)
        if dur > 0:
            return [{"op": "wait", "duration_s": dur}], inherited_subject, None
    if _WAIT_SHORT_RE.match(compact):
        if has_other_clauses or compact.startswith("等"):
            return [{"op": "wait", "duration_s": 0.5}], inherited_subject, None

    # 3. 偏航清零（置前于回中/云台，杜绝误判为 center）
    if _RESET_YAW_RE.match(compact):
        return [{"op": "reset_yaw"}], "imu", None

    # 4. 回中（含多目标拆分，置前于云台/声呐）
    ctr = _parse_center_clause(compact)
    if ctr is not None:
        return ctr, None, None

    # 4. 视觉
    vis = _parse_vision_clause(compact)
    if vis is not None:
        return vis, "vision", None

    # 5. 底盘模式
    for pat, cm in (
        (_MODE_RC_RE, "rc"),
        (_MODE_LINE_RE, "auto_line"),
        (_MODE_AVOID_RE, "auto_avoid"),
        (_MODE_OFFBOARD_RE, "offboard"),
    ):
        if pat.match(compact):
            return [{"op": "mode", "chassis_mode": cm}], "mode", None

    # 6. 转向策略
    if _STEER_AK_RE.match(compact):
        return [{"op": "steer", "strategy": "ak"}], "steer", None
    if _STEER_AR_RE.match(compact):
        return [{"op": "steer", "strategy": "ar"}], "steer", None

    # 7. 速度档（绝对/相对）
    m_lv_abs = _LEVEL_ABS_RE.match(compact)
    if m_lv_abs:
        return [{"op": "level", "level": int(m_lv_abs.group("val"))}], "level", None
    m_lv_rel = _LEVEL_REL_RE.match(compact)
    if m_lv_rel:
        val = int(m_lv_rel.group("val")) if m_lv_rel.group("val") else 10
        delta = val if m_lv_rel.group("op") in ("调高", "提高", "增加", "加", "上调", "高") else -val
        return [{"op": "level", "delta": delta}], "level", None

    # 8. 主体归属与句内主体继承（gimbal / sonar / chassis）
    explicit = detect_clause_subject(compact)
    effective = explicit
    if effective is None and inherited_subject in ("gimbal", "sonar"):
        if not any(k in compact for k in _CHASSIS_BREAK_INHERIT_KWS):
            effective = inherited_subject

    if effective == "sonar":
        steps, rej = _parse_sonar_clause(compact)
        return steps, "sonar", rej

    if effective == "gimbal":
        steps, rej = _parse_gimbal_clause(compact)
        return steps, "gimbal", rej

    # 仅在未命中云台/声呐时解析底盘运动
    if not any(k in compact for k in PERIPHERAL_SUBJECT_KWS):
        ch = _parse_chassis_clause(compact, limits)
        if ch is not None:
            return ch, "chassis", None

    return None, explicit, None


def parse_rule_nlu(
    text: str,
    *,
    limits: Optional[VoiceLimits] = None,
    normalized: Optional[NormalizedText] = None,
) -> Optional[VoicePlan]:
    """0ms 确定性分句槽位解析器：覆盖安全急停、专用清锁、全 10 类 op、多步主体继承与模糊拒答。

    返回 VoicePlan（ok=True 或确定性 ok=False）；遇自由口语返回 None 交由 StateGate + LLM 兜底。
    """
    nt = normalized if normalized is not None else normalize_text(text)
    if not nt.raw:
        return None

    # 仅标点或赘词剥空 -> 0ms 拒答（纯标点保持返回 None 兼容空串，含中文/字母赘词被剥空则明确拒答）
    if not nt.norm:
        if re.search(r"[\u4e00-\u9fffA-Za-z0-9]", nt.raw):
            return VoicePlan(
                ok=False,
                steps=[],
                reason="未听清具体控车指令，请说明目标和动作（如“往前走两秒”“云台回中”）",
                source="fastpath",
                latency_ms=0.0,
            )
        return None

    norm = nt.norm
    compact_all = re.sub(r"[\s，,。\.！!？?、；;：:]+", "", norm)

    # Stage 3.1: 一级硬急停（全句扫描，最高优先级，永不放过）
    if any(w in compact_all for w in _HARD_STOP_CN) or _HARD_STOP_EN.search(nt.raw):
        return VoicePlan(ok=True, steps=[{"op": "stop"}], source="fastpath", latency_ms=0.0)

    # Stage 3.2: 负向“不要停/别停” -> 严禁触发急停，安全拒答引导
    if compact_all in _NEGATIVE_STOP_SET:
        return VoicePlan(
            ok=False,
            steps=[],
            reason="不支持“不要停”，请说明具体行驶方向与时长（如“往前走两秒”）",
            source="fastpath",
            latency_ms=0.0,
        )

    # Stage 3.3: 独立无时长/无后续动作的“停/停下/停一下/暂停/暂停一下” -> 0ms 急停
    stripped_track_stop = (
        compact_all.replace("停止追踪", "").replace("停止跟踪", "").replace("停止跟随", "")
    )
    if stripped_track_stop in _STANDALONE_STOP_SET:
        return VoicePlan(ok=True, steps=[{"op": "stop"}], source="fastpath", latency_ms=0.0)

    # Stage 3.4: 决策 1-B 专用清锁口令（仅规则层产出，LLM 禁止生成）
    if is_failsafe_unlock_phrase(norm):
        return VoicePlan(
            ok=True,
            steps=[{"op": "mode", "chassis_mode": "offboard", "clear_failsafe": True}],
            source="fastpath",
            latency_ms=0.0,
        )
    if _RAW_CLEAR_FAULT_RE.search(compact_all):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="为确保安全，解除故障锁存请完整说“确认安全清除故障并武装”，或点击 Offboard+Arm / 输入 :arm",
            source="fastpath",
            latency_ms=0.0,
        )

    # Stage 3.45: 只读状态查询（100% 本地 0ms 接管，支持任意连接/故障/视觉状态）
    q_plan = _parse_query(compact_all)
    if q_plan is not None:
        return q_plan

    # Stage 3.5: 高危撞击 / 模糊无上下文短句 / 超长无控车词闲聊 -> 0ms 确定性拒答
    if _DANGEROUS_CRASH_RE.search(compact_all):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="安全限制：不支持撞击或危险超速指令",
            source="fastpath",
            latency_ms=0.0,
        )
    if _AMBIGUOUS_VISION_RE.match(compact_all):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="请说明具体视觉模式：视觉检测 / 视觉跟踪 / 纯图传",
            source="fastpath",
            latency_ms=0.0,
        )
    if _AMBIGUOUS_MODE_RE.match(compact_all):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="请说明目标模式：RC / 自动循迹 / 自动避障 / Offboard，或视觉检测 / 视觉跟踪 / 纯图传",
            source="fastpath",
            latency_ms=0.0,
        )
    if _AMBIGUOUS_AUTO_RE.match(compact_all):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="请说明自动模式：自动循迹 或 自动避障",
            source="fastpath",
            latency_ms=0.0,
        )
    if _AMBIGUOUS_TURN_RE.match(compact_all):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="请说明转车身还是云台，以及方向（如“原地左转30度”或“云台左转20度”）",
            source="fastpath",
            latency_ms=0.0,
        )
    if _AMBIGUOUS_SPEED_RE.match(compact_all):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="请说明是要调高/调低速度档（如“速度档加10”），还是控制车速前进（如“快点往前走两秒”）",
            source="fastpath",
            latency_ms=0.0,
        )
    if len(compact_all) > 60 and not any(k in compact_all for k in _ANY_CONTROL_KWS):
        return VoicePlan(
            ok=False,
            steps=[],
            reason="仅支持小车控制指令，请简短说明操作（如“往前走两秒”“云台回中”）",
            source="fastpath",
            latency_ms=0.0,
        )

    # Stage 5: 智能分句切分 + 句内主体继承 + 全 10 类 op 槽位解析
    clauses = split_clauses(norm)
    if not clauses:
        return None

    lim = limits or VoiceLimits()
    all_steps: List[Dict[str, Any]] = []
    inherited_subject: Optional[str] = None
    has_other = len(clauses) > 1

    for clause in clauses:
        steps, next_subj, rej = _parse_single_clause(
            clause,
            inherited_subject=inherited_subject,
            has_other_clauses=has_other,
            limits=lim,
        )
        if rej is not None:
            return VoicePlan(ok=False, steps=[], reason=rej, source="fastpath", latency_ms=0.0)
        if steps is None:
            # 存在自由口语分句 -> 整句交由 StateGate + LLM 兜底
            return None
        for step in steps:
            if all_steps and _can_merge_gimbal(all_steps[-1], step):
                all_steps[-1] = {**all_steps[-1], **step}
            else:
                all_steps.append(step)
        inherited_subject = next_subj

    if not all_steps:
        return None
    return VoicePlan(ok=True, steps=all_steps, source="fastpath", latency_ms=0.0)
