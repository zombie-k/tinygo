"""host/desktop/voice/nlu.py — 统一归一化、15s 短程上下文与 0ms 确定性分句槽位 NLU。

线程与依赖约定：
  - 归一化与规则解析为纯函数（零外部依赖）；ShortTermContext 内置互斥锁支持跨线程安全读写。

核心能力：
  - 文本归一化：全角/同音纠偏/首尾赘词剥离/中文数词与物理量规整；
  - 15s 短程上下文：支持“再/又”快轨、再来一次、退回来、云台/声呐/底盘/档位同向微调，状态变化自动清空；
  - 0ms 确定性分句槽位解析：最高优先级急停、专用清锁口令、9 类只读查询、reset_yaw、全量 op 与主体继承。
"""
from __future__ import annotations

import re
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Tuple

try:
    from ui.gating import vision_ui_state
except ImportError:
    from ..ui.gating import vision_ui_state

from .policy import (
    CHASSIS_MODE_KWS,
    CHASSIS_SUBJECT_KWS,
    GIMBAL_SUBJECT_KWS,
    PERIPHERAL_SUBJECT_KWS,
    SONAR_SUBJECT_KWS,
    STEER_SUBJECT_KWS,
    VISION_SUBJECT_KWS,
    VoiceLimits,
    VoicePlan,
    fp_ok,
    fp_rej,
    is_failsafe_unlock_phrase,
)

DEFAULT_CONTEXT_TTL_S = 15.0


# ============================================================================ 1. 确定性文本归一化
@dataclass(frozen=True)
class NormalizedText:
    raw: str
    norm: str
    changes: Tuple[str, ...] = ()


_FULLWIDTH_MAP = str.maketrans({
    "０": "0", "１": "1", "２": "2", "３": "3", "４": "4",
    "５": "5", "６": "6", "７": "7", "８": "8", "９": "9",
    "．": ".", "＋": "+", "－": "-", "％": "%", "：": ":",
    "（": "(", "）": ")", "　": " ",
})

_HOMOPHONE_MAP: Dict[str, str] = dict(sorted(
    (
        ("超声波雷达", "超声波"), ("超生波", "超声波"), ("超升波", "超声波"),
        ("声纳", "声呐"), ("生呐", "声呐"), ("圣呐", "声呐"), ("深呐", "声呐"),
        ("声拿", "声呐"), ("声那", "声呐"), ("声娜", "声呐"),
        ("云太", "云台"), ("云抬", "云台"), ("运台", "云台"), ("云苔", "云台"), ("云泰", "云台"),
        ("摄象头", "摄像头"), ("摄相头", "摄像头"), ("摄像投", "摄像头"),
        ("偏向角", "偏航角"), ("偏行角", "偏航角"), ("片航角", "偏航角"),
        ("阿克门", "阿克曼"), ("阿克慢", "阿克曼"), ("阿科曼", "阿克曼"), ("阿克满", "阿克曼"),
        ("差数", "差速"), ("茶速", "差速"), ("插速", "差速"), ("叉速", "差速"), ("差素", "差速"),
        ("巡线", "循迹"), ("寻迹", "循迹"), ("寻线", "循迹"), ("循线", "循迹"),
        ("避帐", "避障"), ("闭障", "避障"), ("必障", "避障"), ("避章", "避障"), ("毕障", "避障"),
        ("掉头", "调头"), ("奥夫博德", "offboard"), ("奥夫波德", "offboard"),
        ("外部控制", "offboard"), ("板外控制", "offboard"),
        ("级连", "级联"), ("及联", "级联"),
        ("复位跟踪", "复位跟踪器"), ("重置追踪器", "复位跟踪器"), ("重置跟踪器", "复位跟踪器"),
    ),
    key=lambda kv: -len(kv[0]),
))
_HOMOPHONE_RE = re.compile("|".join(re.escape(k) for k in _HOMOPHONE_MAP))
_OFFBOARD_EN_RE = re.compile(r"\boff[\s\-]+board\b", re.IGNORECASE)
_RC_EN_RE = re.compile(r"\br\s+c\b", re.IGNORECASE)
_LEAD_FILLER_RE = re.compile(
    r"^(?:(?:嗯+|啊+|呃+|额+|哦+|唉+|那个|就是|喂|你好|小车啊|小车子|麻烦你|麻烦|请你|请|帮我|给我|能不能|可以|把)|让(?!它自己))(?:\s*[，,、]\s*|\s+)?"
)
_TRAIL_FILLER_RE = re.compile(r"(?:[，,、\s]*(?:一下下|一下|吧|呀|啊|呢|哦|嘛|啦|咯|好不好|可以吗|行不行|行吗))+$")
_LEAD_PUNCT_RE = re.compile(r"^[，,。\.！!？?、；;：:~～\s]+")
_TRAIL_PUNCT_RE = re.compile(r"[。！!？?~～\s]+$")
_TRAIL_DOT_RE = re.compile(r"(?<!\d)\.$")
_MULTI_SPACE_RE = re.compile(r"\s+")

_CN_DIGIT = {"零": 0, "〇": 0, "一": 1, "二": 2, "两": 2, "三": 3, "四": 4, "五": 5, "六": 6, "七": 7, "八": 8, "九": 9}
_CN_NUM_CHARS = "零〇一二两三四五六七八九十百"
_CN_DEC_RE = re.compile(r"(?P<int>[零〇一二两三四五六七八九十]+)点(?P<frac>[零〇一二两三四五六七八九]+)")
_ARABIC_HALF_SEC_RE = re.compile(r"(?P<num>\d+)\s*秒钟?半")
_CN_HALF_SEC_RE = re.compile(r"(?P<num>[一二两三四五六七八九十]+)秒钟?半")
_CN_BEFORE_UNIT_RE = re.compile(rf"(?P<num>[{_CN_NUM_CHARS}]+)(?P<unit>度|°|秒|档|%|厘米|毫米|米|圈)")
_CN_AFTER_PREFIX_RE = re.compile(
    rf"(?P<prefix>加|减|调高|提高|增加|上调|调低|降低|减少|下调|调到|调至|调成|设为|设置为|改成|改为|水平|俯仰|抬头|低头|左转|右转|左旋|右旋|左偏|右偏|速度档|档位|限速)"
    rf"(?P<num>[{_CN_NUM_CHARS}]+)(?![点会下眼直起样步个秒度档])"
)
_NUM_TRIGGER = frozenset("0123456789" + _CN_NUM_CHARS + "半圈°s秒")


def parse_cn_int(s: str) -> Optional[int]:
    """解析 0..999 中文整数（支持口语省略如“一百八”->180）。"""
    s = s.strip()
    if not s:
        return None
    if s.isdigit():
        return int(s)
    if len(s) == 1 and s in _CN_DIGIT:
        return _CN_DIGIT[s]
    total, rem = 0, s
    if "百" in rem:
        if rem.count("百") > 1:
            return None
        h_part, rem = rem.split("百", 1)
        if len(h_part) != 1 or _CN_DIGIT.get(h_part, 0) <= 0:
            return None
        total += _CN_DIGIT[h_part] * 100
        if not rem:
            return total
        if rem[0] in ("零", "〇"):
            return total + _CN_DIGIT[rem[1]] if (len(rem) == 2 and _CN_DIGIT.get(rem[1], 0) > 0) else None
        if len(rem) == 1 and _CN_DIGIT.get(rem, 0) > 0:
            return total + _CN_DIGIT[rem] * 10
    if "十" in rem:
        if rem.count("十") > 1:
            return None
        t_part, o_part = rem.split("十", 1)
        tens = 1 if t_part == "" else (_CN_DIGIT[t_part] if (len(t_part) == 1 and _CN_DIGIT.get(t_part, 0) > 0) else -1)
        ones = 0 if o_part == "" else (_CN_DIGIT[o_part] if (len(o_part) == 1 and _CN_DIGIT.get(o_part, 0) > 0) else -1)
        return total + tens * 10 + ones if (tens >= 0 and ones >= 0) else None
    return None if rem else total


def _normalize_numbers_and_units(text: str) -> str:
    if not any(ch in _NUM_TRIGGER for ch in text):
        return text
    s = _CN_DEC_RE.sub(
        lambda m: f"{parse_cn_int(m.group('int'))}.{''.join(str(_CN_DIGIT[c]) for c in m.group('frac'))}"
        if parse_cn_int(m.group("int")) is not None else m.group(0),
        text,
    )
    s = re.sub(r"半秒钟?", "0.5秒", s)
    s = _ARABIC_HALF_SEC_RE.sub(lambda m: f"{int(m.group('num')) + 0.5:g}秒", s)
    s = _CN_HALF_SEC_RE.sub(
        lambda m: f"{parse_cn_int(m.group('num')) + 0.5:g}秒"
        if (parse_cn_int(m.group("num")) or 0) > 0 else m.group(0),
        s,
    )
    s = s.replace("秒钟", "秒").replace("四分之一圈", "90度").replace("半圈", "180度")
    s = _CN_BEFORE_UNIT_RE.sub(
        lambda m: f"{parse_cn_int(m.group('num'))}{'度' if m.group('unit') == '°' else m.group('unit')}"
        if parse_cn_int(m.group("num")) is not None else m.group(0),
        s,
    )
    s = _CN_AFTER_PREFIX_RE.sub(
        lambda m: f"{m.group('prefix')}{parse_cn_int(m.group('num'))}"
        if parse_cn_int(m.group("num")) is not None else m.group(0),
        s,
    )
    s = re.sub(r"(\d+)圈", lambda m: f"{int(m.group(1)) * 360}度", s)
    s = re.sub(r"(\d+(?:\.\d+)?)\s*s(?![a-z])", r"\1秒", s)
    s = re.sub(r"(\d+(?:\.\d+)?)\s*°", r"\1度", s)
    return re.sub(r"(\d+(?:\.\d+)?)\s+(度|秒|档|%|厘米|毫米|米|圈)", r"\1\2", s)


def normalize_text(text: str) -> NormalizedText:
    """确定性文本归一化（幂等），返回 NormalizedText(raw, norm, changes)。"""
    raw = str(text or "").strip()
    if not raw:
        return NormalizedText(raw="", norm="", changes=())
    changes: List[str] = []
    s = _TRAIL_PUNCT_RE.sub("", _TRAIL_DOT_RE.sub("", _LEAD_PUNCT_RE.sub("", _MULTI_SPACE_RE.sub(" ", raw.translate(_FULLWIDTH_MAP).lower()).strip())))
    if s != raw:
        changes.append("basic_clean")
    if not s:
        return NormalizedText(raw=raw, norm="", changes=tuple(changes))

    before = s
    s = _RC_EN_RE.sub("rc", _OFFBOARD_EN_RE.sub("offboard", s))
    s = _HOMOPHONE_RE.sub(lambda m: (changes.append(f"homophone:{m.group(0)}->{_HOMOPHONE_MAP[m.group(0)]}") or _HOMOPHONE_MAP[m.group(0)]), s)
    if s != before and not any(c.startswith("homophone:") for c in changes):
        changes.append("homophone:alias")

    before = s
    while True:
        nxt = _LEAD_FILLER_RE.sub("", s, count=1).strip()
        if nxt == s:
            break
        s = nxt
    s = _TRAIL_PUNCT_RE.sub("", _LEAD_PUNCT_RE.sub("", _TRAIL_FILLER_RE.sub("", s).strip()))
    if s != before:
        changes.append("strip_filler")
    if not s:
        return NormalizedText(raw=raw, norm="", changes=tuple(changes))

    before = s
    s = _normalize_numbers_and_units(s)
    if s != before:
        changes.append("num_unit")
    return NormalizedText(raw=raw, norm=s, changes=tuple(changes))


# ============================================================================ 2. 15s 短程上下文（含句首“又/再”快轨）
_COMPACT_ALL_RE = re.compile(r"[\s，,。\.！!？?、；;：:]+")
_SPEED_UP_RE = re.compile(r"^(?:[再又])?(?:快一点|快点|加快|加速|提速)$")
_SPEED_DOWN_RE = re.compile(r"^(?:[再又])?(?:慢一点|慢点|减速|降速)$")
_REPEAT_RE = re.compile(r"^(?:再来一次|再做一次|再来一遍|再执行一次|重复一次|重复刚才(?:的)?|又来一次)$")
_REVERSE_BACK_RE = re.compile(r"^(?:反方向)?(?:退回来|退回去|倒回来|倒回去)$")
_DRIVE_FWD_CONT_RE = re.compile(r"^(?:[再又](?:往前|向前|前进|走|开)(?:走|开)?(?:一点|一丢丢|一下|一会)?|继续(?:走|往前|向前|前进))(?:(?P<dur>\d+(?:\.\d+)?)秒)?$")
_DRIVE_REV_CONT_RE = re.compile(r"^(?:[再又](?:后退|往后|向后|倒车)(?:一点|一丢丢|一下|一会)?|继续(?:后退|往后|倒车))(?:(?P<dur>\d+(?:\.\d+)?)秒)?$")
_ROTATE_CONT_DIR_RE = re.compile(r"^[再又](?:向|往)?(?P<dir>[左右])(?:转|旋|旋转|偏)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一下))?$")
_ROTATE_CONT_SAME_RE = re.compile(r"^(?:[再又]转(?:一点|一下)|继续转)$")
_GIMBAL_UP_CONT_RE = re.compile(r"^[再又](?:高|抬高|往上抬?|向上抬?|抬头)(?:一点|一下|(?:个)?(?P<deg>\d+)度)?$")
_GIMBAL_DOWN_CONT_RE = re.compile(r"^[再又](?:低|压低|往下低?|向下低?|低头)(?:一点|一下|(?:个)?(?P<deg>\d+)度)?$")
_LR_CONT_RE = re.compile(r"^[再又](?:向|往)?(?P<dir>[左右])(?:转|偏|移|看)?(?:一点|一下|(?:个)?(?P<deg>\d+)度)?$")
_CLEAR_CTX_OPS = frozenset({"stop", "disarm", "mode", "vision", "steer"})
_RECORDABLE_SUBJECT = {"drive": "chassis", "rotate": "chassis", "gimbal": "gimbal", "sonar": "sonar", "level": "level"}


@dataclass(frozen=True)
class LastIntent:
    op: str
    params: Dict[str, Any]
    subject: str
    ts: float


class ShortTermContext:
    """15s 短程上下文（仅保留最近 1 条原子动作，断连/Failsafe/切模式/视觉接管自动清空）。"""

    def __init__(self, *, ttl_s: float = DEFAULT_CONTEXT_TTL_S, clock: Callable[[], float] = time.monotonic) -> None:
        self.ttl_s = max(0.1, float(ttl_s))
        self._clock = clock
        self._lock = threading.RLock()
        self._last: Optional[LastIntent] = None
        self._last_mode: Optional[int] = None
        self._last_vision_owned: Optional[bool] = None

    def clear(self) -> None:
        with self._lock:
            self._last = None

    def set_context(self, op: str, params: Dict[str, Any], subject: str, *, age_s: float = 0.0, snap: Optional[Dict[str, Any]] = None) -> None:
        with self._lock:
            self._last = LastIntent(op=str(op), params=dict(params or {}), subject=str(subject), ts=self._clock() - float(age_s))
            if snap is not None:
                self._last_mode = (snap.get("telemetry") or {}).get("mode")
                self._last_vision_owned = bool(vision_ui_state(snap)["vision_owned"])

    def sync_state(self, snap: Optional[Dict[str, Any]]) -> None:
        if not snap:
            return
        with self._lock:
            connected = bool(snap.get("connected", False))
            tel = snap.get("telemetry") or {}
            failsafe = bool(tel.get("failsafe", False))
            mode = tel.get("mode")
            vis_owned = bool(vision_ui_state(snap)["vision_owned"])
            if not connected or failsafe or vis_owned:
                self._last = None
            elif (self._last_mode is not None and mode is not None and mode != self._last_mode) or (
                self._last_vision_owned is not None and vis_owned != self._last_vision_owned
            ):
                self._last = None
            self._last_mode = mode if connected else None
            self._last_vision_owned = vis_owned if connected else None

    def get(self) -> Optional[LastIntent]:
        with self._lock:
            if self._last is not None and (self._clock() - self._last.ts) > self.ttl_s:
                self._last = None
            return self._last

    def record_execution(self, executed_steps: List[Dict[str, Any]], *, raw_steps: Optional[List[Dict[str, Any]]] = None, snap: Optional[Dict[str, Any]] = None) -> None:
        if not executed_steps:
            return
        with self._lock:
            if any(str(s.get("op") or "") in _CLEAR_CTX_OPS for s in executed_steps):
                self._last = None
                if snap is not None:
                    self.sync_state(snap)
                return
            if all(str(s.get("op") or "") == "query" for s in executed_steps):
                return
            chosen = next((i for i in range(len(executed_steps) - 1, -1, -1) if executed_steps[i].get("op") in _RECORDABLE_SUBJECT), -1)
            if chosen < 0:
                for s in executed_steps:
                    if s.get("op") == "center":
                        tgt = str(s.get("target") or "all").lower()
                        if tgt == "all" or (self._last and ((tgt == "gimbal" and self._last.subject == "gimbal") or (tgt == "sonar" and self._last.subject == "sonar") or (tgt == "steering" and self._last.subject == "chassis"))):
                            self._last = None
                return
            step = dict(executed_steps[chosen])
            op = str(step["op"])
            if raw_steps and len(raw_steps) == len(executed_steps) and isinstance(raw_steps[chosen], dict) and raw_steps[chosen].get("op") == op:
                raw_s = raw_steps[chosen]
                if op == "gimbal":
                    for k in ("up", "down", "left", "right"):
                        if k in raw_s:
                            step[k] = raw_s[k]
                elif op == "sonar" and "delta" in raw_s:
                    step["delta"] = raw_s["delta"]
            self._last = LastIntent(op=op, params=step, subject=_RECORDABLE_SUBJECT[op], ts=self._clock())
            if snap is not None:
                self._last_mode = (snap.get("telemetry") or {}).get("mode")
                self._last_vision_owned = bool(vision_ui_state(snap)["vision_owned"])

    def resolve(self, norm_text: str, *, snap: Optional[Dict[str, Any]] = None, **_unused: Any) -> Optional[VoicePlan]:
        if snap is not None:
            self.sync_state(snap)
        last = self.get()
        compact = _COMPACT_ALL_RE.sub("", str(norm_text or "")).lower()
        if not compact:
            return None

        if _REPEAT_RE.match(compact):
            if last is None:
                return fp_rej("当前没有可重复的近期动作（仅保留 15 秒内单步动作），请直接说明具体指令")
            return self._resolve_repeat(last)
        if _REVERSE_BACK_RE.match(compact):
            if last is not None and last.op == "drive" and int(last.params.get("throttle", 0)) > 0:
                prev_thr = abs(int(last.params.get("throttle", 25)))
                prev_dur = float(last.params.get("duration_s", 1.0))
                return fp_ok([{"op": "drive", "throttle": -min(25, max(15, prev_thr)), "turn": 0, "duration_s": round(min(1.5, max(0.5, prev_dur)), 2)}])
            return fp_rej("仅支持在刚前进后使用“退回来”，请明确说明倒车时长（如“后退一秒”）")
        if last is None:
            return None

        for pat, delta in ((_SPEED_UP_RE, 10), (_SPEED_DOWN_RE, -10)):
            if pat.match(compact):
                return fp_ok([{"op": "level", "delta": delta}]) if last.op == "level" else None

        if last.op == "drive":
            m_fwd = _DRIVE_FWD_CONT_RE.match(compact)
            if m_fwd:
                prev_thr, prev_trn, prev_dur = int(last.params.get("throttle", 30)), int(last.params.get("turn", 0)), float(last.params.get("duration_s", 1.0))
                exp_fwd = any(k in compact for k in ("往前", "向前", "前进"))
                thr = (prev_thr if prev_thr > 0 else 25) if exp_fwd else prev_thr
                trn = (prev_trn if prev_thr > 0 else 0) if exp_fwd else prev_trn
                dur = round(float(m_fwd.group("dur")), 2) if m_fwd.group("dur") else round(min(1.0, max(0.5, prev_dur)), 2)
                return fp_ok([{"op": "drive", "throttle": thr, "turn": trn, "duration_s": dur}])
            m_rev = _DRIVE_REV_CONT_RE.match(compact)
            if m_rev:
                prev_thr = int(last.params.get("throttle", -25))
                dur = round(float(m_rev.group("dur")), 2) if m_rev.group("dur") else 0.8
                return fp_ok([{"op": "drive", "throttle": prev_thr if prev_thr < 0 else -25, "turn": 0, "duration_s": dur}])

        if last.op == "rotate":
            m_rd = _ROTATE_CONT_DIR_RE.match(compact)
            if m_rd:
                deg = int(m_rd.group("deg")) if m_rd.group("deg") else 10
                return fp_ok([{"op": "rotate", ("left_deg" if m_rd.group("dir") == "左" else "right_deg"): deg}])
            if _ROTATE_CONT_SAME_RE.match(compact):
                return fp_ok([{"op": "rotate", ("left_deg" if "left_deg" in last.params else "right_deg"): 10}])

        if last.op == "gimbal":
            for pat, key in ((_GIMBAL_UP_CONT_RE, "up"), (_GIMBAL_DOWN_CONT_RE, "down")):
                m = pat.match(compact)
                if m:
                    return fp_ok([{"op": "gimbal", key: int(m.group("deg")) if m.group("deg") else 10}], context_subject="gimbal")
            m_lr = _LR_CONT_RE.match(compact)
            if m_lr:
                deg = int(m_lr.group("deg")) if m_lr.group("deg") else 10
                return fp_ok([{"op": "gimbal", ("left" if m_lr.group("dir") == "左" else "right"): deg}], context_subject="gimbal")

        if last.op == "sonar":
            m_slr = _LR_CONT_RE.match(compact)
            if m_slr:
                deg = int(m_slr.group("deg")) if m_slr.group("deg") else 15
                return fp_ok([{"op": "sonar", "delta": deg if m_slr.group("dir") == "左" else -deg}], context_subject="sonar")

        return None

    def _resolve_repeat(self, last: LastIntent) -> VoicePlan:
        op, p = last.op, last.params
        if op == "drive" and float(p.get("duration_s", 1.0)) <= 2.0:
            return fp_ok([{"op": "drive", "throttle": int(p.get("throttle", 0)), "turn": int(p.get("turn", 0)), "duration_s": round(float(p.get("duration_s", 1.0)), 2)}])
        if op == "rotate":
            for k in ("left_deg", "right_deg"):
                if k in p and int(p[k]) <= 90:
                    return fp_ok([{"op": "rotate", k: int(p[k])}])
        if op == "gimbal":
            rel = {k: int(p[k]) for k in ("up", "down", "left", "right") if k in p}
            if rel:
                return fp_ok([{"op": "gimbal", **rel}], context_subject="gimbal")
        if op == "sonar":
            for k in ("delta", "angle"):
                if k in p:
                    return fp_ok([{"op": "sonar", k: int(p[k])}], context_subject="sonar")
        return fp_rej("安全限制：上一步动作不在“再来一次”白名单内（仅支持<=2s移动、<=90°旋转、云台相对微调与声呐），请直接说出完整指令")


# ============================================================================ 3. 0ms 确定性分句槽位 NLU
_HARD_STOP_CN = ("急停", "刹车", "别动", "站住", "快停", "停车", "立即停", "马上停", "立刻停", "紧急停止")
_HARD_STOP_EN = re.compile(r"\b(?:emergency\s*stop|e-?stop|halt|stop)\b", re.IGNORECASE)
_STANDALONE_STOP_SET = frozenset({"停", "停下", "停下来", "停止", "暂停", "停一停"})
_NEGATIVE_STOP_SET = frozenset({"不要停", "别停", "不停", "别停下", "不要停下", "别停下来", "不要停下来", "不要停车", "别停车", "不停车"})
_NEG_CHASSIS_CLAUSE_SET = frozenset({
    "底盘不动", "车身不动", "小车不动", "车不动", "原地不动",
    "底盘不要动", "底盘别动", "车身不要动", "车身别动", "小车不要动", "小车别动",
})
_RAW_CLEAR_FAULT_RE = re.compile(r"(?:清除|解除|清)(?:故障锁存|故障|锁存)")
_MULTI_TARGET_ENUM_RE = re.compile(r"(云台|镜头|摄像头|声呐|超声波|超声|前轮|转向)、(云台|镜头|摄像头|声呐|超声波|超声|前轮|转向)")
_CURVE_CONJ_RE = re.compile(r"(前进|往前|向前|后退|往后|向后|倒车)(同时|并且|并)((?:往|向)?[左右](?:转|偏|拐))")
_CLAUSE_SEP_RE = re.compile(r"[，,；;、]|然后|接着|之后|最后|并且|而且|并|(?<=.)再(?!次|来)")
_CLAUSE_TRIM_RE = re.compile(r"^[，,；;、\s]+|[，,；;、\s]+$")
_CENTER_VERB_RE = re.compile(r"回中|归中|居中|复位|回正|归正|复原|还原")
_CENTER_NUM_UNIT_RE = re.compile(r"\d+(?:度|秒)")
_SONAR_FORBIDDEN_RE = re.compile(r"\d+(?:\.\d+)?秒|原地|转圈|调头|360度")
_GIMBAL_FORBIDDEN_RE = re.compile(r"\d+(?:\.\d+)?秒|原地|转圈|调头")
_GIMBAL_PREFIX_RE = re.compile(r"^(?:云台|摄像头|摄像机|镜头|相机)")
_GIMBAL_LEFTOVER_RE = re.compile(r"(?:稍微|轻轻|慢慢|点|一下|一会|再|并|然后|的|地|把)+")
_CLAUSE_COMPACT_RE = re.compile(r"[\s：:]+")
_TRACK_STOP_CONJ_RE = re.compile(r"^(?:并且|而且|然后|接着|并|再)+")
_HAS_WORD_CHAR_RE = re.compile(r"[\u4e00-\u9fffA-Za-z0-9]")

_FAST_REJECT_TABLE: Tuple[Tuple[re.Pattern[str], bool, str], ...] = (
    (re.compile(r"撞过去|撞墙|撞上去|冲撞|撞击|撞死|撞翻|撞他|撞它"), True, "安全限制：不支持撞击或危险超速指令"),
    (re.compile(r"^(?:模式切换|切换|切|打开|开启|进入)?(?:到|为|成)?视觉(?:模式)?$"), False, "请说明具体视觉模式：视觉检测 / 视觉跟踪 / 纯图传"),
    (re.compile(r"^(?:模式切换|切换模式|切模式|换模式|换个模式)$"), False, "请说明目标模式：RC / 自动循迹 / 自动避障 / Offboard，或视觉检测 / 视觉跟踪 / 纯图传"),
    (re.compile(r"^(?:让)?(?:它|小车|车子)?自己开$|^自动驾驶$|^自动开$|^自由行驶$"), False, "请说明自动模式：自动循迹 或 自动避障"),
    (re.compile(r"^(?:转|转一下|转一转|拐|拐一下|动|动一下)$"), False, "请说明转车身还是云台，以及方向（如“原地左转30度”或“云台左转20度”）"),
    (re.compile(r"^(?:[再又])?(?:快一点|快点|加快|加速|提速|慢一点|慢点|减速|降速)$"), False, "请说明是要调高/调低速度档（如“速度档加10”），还是控制车速前进（如“快点往前走两秒”）"),
)
_ANY_CONTROL_KWS = (
    *GIMBAL_SUBJECT_KWS, *SONAR_SUBJECT_KWS, *CHASSIS_SUBJECT_KWS,
    *STEER_SUBJECT_KWS, *VISION_SUBJECT_KWS, *CHASSIS_MODE_KWS,
    "左", "右", "前", "后", "停", "等", "回中", "归中", "居中", "复位",
    "模式", "速度", "档位", "限速", "撤防", "武装", "故障", "锁存",
    "偏航", "陀螺仪", "imu", "yaw", "状态", "电量", "电池", "电压", "距离", "障碍", "连接", "连上",
)

# 9 类 0ms 只读查询正则表
_QUERY_RULES: Tuple[Tuple[re.Pattern[str], str, bool], ...] = (
    (re.compile(r"(?:电量|电池|电压|还有多少电|剩多少电|电还有多少|多少电)"), "battery", True),
    (re.compile(r"^(?:(?:现在|当前|小车)?(?:连上了吗|连上没|连着吗|在线吗|连接上了吗|断开了吗|断开没|(?:查看|查询|汇报|看看)?(?:连接|链路|串口|网络|通信|通讯|udp|ps2)(?:状态|情况|怎么样|正常吗)?)|ps2(?:连上了吗|连上没|在线吗|正常吗))$"), "link", False),
    (re.compile(r"^(?:(?:前面|前方|前面离|前方离)?(?:障碍物?|超声|超声波|声呐)?(?:有多远|多远|距离(?:多少|是多少)?)|(?:前方|前面|当前)?(?:测距|超声距离|障碍距离)(?:多少|是多少)?|(?:前方|前面)?(?:有障碍物?吗|有没有障碍物?|有东西挡着吗|挡着了吗|空吗)|(?:左右)?红外(?:状态|触发了吗|正常吗|怎么样))$"), "distance", False),
    (re.compile(r"^(?:(?:当前|现在)?(?:云台|镜头|摄像头|相机)(?:现在|当前)?(?:几度|多少度|什么角度|角度(?:多少|是多少)?|朝哪(?:里|儿)?|在哪(?:里|儿)?|位置|状态)|(?:查询|查看|汇报)(?:当前)?(?:云台|镜头|摄像头)(?:角度|位置|状态)?)$"), "gimbal", False),
    (re.compile(r"^(?:(?:当前|现在)?(?:声呐|超声波?|雷达)(?:舵机)?(?:现在|当前)?(?:几度|多少度|什么角度|角度(?:多少|是多少)?|朝哪(?:里|儿)?|在哪(?:里|儿)?|位置|状态)|(?:查询|查看|汇报)(?:当前)?(?:声呐|超声波?)(?:角度|位置|状态)?)$"), "sonar", False),
    (re.compile(r"^(?:(?:当前|现在)?(?:imu)?(?:偏航角?|yaw|陀螺仪)(?:现在|当前)?(?:多少|几度|是多少|角度(?:多少)?|读数|数值|正常吗|好不好|状态|怎么样)|(?:imu|陀螺仪)(?:正常吗|就绪了吗|好着吗|状态|怎么样)|(?:查询|查看|汇报)(?:当前)?(?:偏航角?|imu|陀螺仪)(?:状态|角度)?)$"), "imu", False),
    (re.compile(r"^(?:(?:现在|当前)?(?:速度档位?|档位|限速|速度|轮速|车速|转向策略|转向模式|速度闭环)(?:现在|当前)?(?:多少|几档|多快|是什么|怎么样|开着吗|状态)|(?:查询|查看|汇报)(?:当前)?(?:速度档位?|档位|速度|轮速|转向策略)|(?:现在|当前)多快)$"), "speed", False),
    (re.compile(r"^(?:(?:现在|当前)?(?:处于|是)?(?:什么|啥)模式|(?:现在|当前)模式(?:是什么)?|(?:查询|查看|汇报)(?:当前)?模式|(?:小车|现在|当前)?(?:在干嘛|在干什么)|(?:当前|现在)?(?:控制权|谁在控(?:制)?|视觉模式)(?:是什么|归谁|怎么样)?|(?:现在|当前)?(?:武装了吗|解锁了吗|故障了吗|锁存了吗|在追踪吗|在跟踪吗))$"), "mode", False),
    (re.compile(r"^(?:(?:汇报|报告|查看|查询|播报|说说|告诉我)(?:一下)?(?:当前|现在|小车|系统|整车)?(?:整体|全部|综合)?状态|(?:现在|当前)(?:是什么|什么|啥)状态|(?:当前|现在|系统|小车|整车)状态(?:怎么样|如何)?|(?:小车)?怎么样了|状态总览)$"), "overview", False),
)

_RESET_YAW_RE = re.compile(r"^(?:(?:重置|归零|清零|复位|校准)(?:imu)?(?:偏航角?|陀螺仪|yaw)|(?:imu)?(?:偏航角?|陀螺仪|yaw)(?:归零|清零|重置|复位))$")
_DISARM_CLAUSE_RE = re.compile(r"^(?:别跟了|不要跟了|(?:停止|退出|取消)(?:追踪|跟踪|跟随)|撤防|解除武装|disarm)$")
_WAIT_DUR_RE = re.compile(r"^(?:停|暂停|等|等待)(?:个)?(?P<dur>\d+(?:\.\d+)?)秒$")
_WAIT_SHORT_RE = re.compile(r"^(?:停|暂停|等|等待)(?:一下|一会|一会儿)?$")
_VISION_RESET_RE = re.compile(r"^(?:复位|重置)(?:视觉)?(?:跟踪器|追踪器)$")
_VISION_DETECT_RE = re.compile(r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?(?:视觉检测|仅检测|只检测|目标检测)(?:模式)?$")
_VISION_STREAM_RE = re.compile(r"^(?:模式切换|切换|切|开启|打开|进入|回到|改为|改成)?(?:到|为|成)?(?:纯图传|仅图传|只图传|图传)(?:模式)?$")
_VISION_TRACK_RE = re.compile(r"^(?:模式切换|切换|切|开启|打开|进入|开始|改为|改成|用)?(?:到|为|成)?(?P<tmode>纯?云台|级联|纯?底盘|gimbal|cascade|chassis)?(?:视觉|目标)?(?:追踪|跟踪|跟随)(?:模式)?$|^跟着我$")
_VISION_TRACK_MODE_ONLY_RE = re.compile(r"^(?:追踪方式|跟踪方式|跟随方式)?(?:切换|切|改为|改成|设为|换|用)?(?:到|为|成)?(?P<tmode>纯?云台|级联|纯?底盘|gimbal|cascade|chassis)(?:追踪|跟踪|跟随)?(?:方式|模式)?$")
_MODE_PATTERNS = (
    (re.compile(r"^(?:(?:模式切换|切换|切|回到|进入|改为|改成)(?:到|为|成)?(?:rc|遥控|手动遥控|手动)(?:模式)?|(?:rc|遥控)模式|rc)$"), "rc"),
    (re.compile(r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?(?:自动)?循迹(?:模式)?$"), "auto_line"),
    (re.compile(r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?(?:自动)?避障(?:模式)?$"), "auto_avoid"),
    (re.compile(r"^(?:模式切换|切换|切|开启|打开|进入|改为|改成)?(?:到|为|成)?offboard(?:模式)?$"), "offboard"),
)
_STEER_AK_RE = re.compile(r"^(?:模式切换|切换|切|改为|改成|设为|用|使用)?(?:到|为|成)?阿克曼(?:转向)?(?:策略|模式)?$")
_STEER_AR_RE = re.compile(r"^(?:模式切换|切换|切|改为|改成|设为|用|使用)?(?:到|为|成)?差速(?:转向)?(?:策略|模式)?$")
_LEVEL_ABS_RE = re.compile(r"^(?:底盘)?(?:速度档位?|档位|限速|速度上限)(?:调到|调至|调成|设为|设置为|改成|改为|到|为)?(?P<val>\d+)(?:档)?$")
_LEVEL_REL_RE = re.compile(r"^(?:底盘)?(?:速度档位?|档位|限速)(?P<op>调高|提高|增加|加|上调|高|调低|降低|减少|减|下调|低)(?P<val>\d+)?(?:档)?$")

_SONAR_P = r"(?:超声波|超声|声呐|雷达)?"
_SONAR_ABS_RE = re.compile(rf"^{_SONAR_P}(?:角度)?(?:转向|转到|调到|调至|设到|设为|到|为|转)?(?P<ang>\d+)度$")
_SONAR_REL_RE = re.compile(rf"^{_SONAR_P}(?:向|往)?(?P<dir>[左右])(?:转|偏|旋|移|调|微调|看)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点))$")
_SONAR_PRESETS = (
    (re.compile(rf"^{_SONAR_P}(?:看|朝|转到|转向|面向|扫|指向)?(?:左前方|左前)$"), 135),
    (re.compile(rf"^{_SONAR_P}(?:看|朝|转到|转向|面向|扫|指向)?(?:右前方|右前)$"), 45),
    (re.compile(rf"^{_SONAR_P}(?:看|朝|转到|转向|面向|扫|指向)?(?:正前方|正前|前方|前面|正中|中间)$"), 90),
    (re.compile(rf"^{_SONAR_P}(?:(?:看|朝|转到|转向|面向|扫|指向)?(?:正左|最左|左边|左侧|左面)|(?:向|往)?左(?:看|转|偏|扫))$"), 180),
    (re.compile(rf"^{_SONAR_P}(?:(?:看|朝|转到|转向|面向|扫|指向)?(?:正右|最右|右边|右侧|右面)|(?:向|往)?右(?:看|转|偏|扫))$"), 0),
)

_GIMBAL_P = r"(?:云台|摄像头|摄像机|镜头|相机)?"
_GIMBAL_ABS_YAW_RE = re.compile(r"(?:水平|yaw)(?:角)?(?:转到|调到|调至|设为|到|为)?(?P<val>\d+)度?")
_GIMBAL_ABS_PITCH_RE = re.compile(r"(?:俯仰|仰角|pitch)(?:角)?(?:转到|调到|调至|设为|到|为)?(?P<val>\d+)度?")
_GIMBAL_REL_RES = (
    ("up", re.compile(r"(?:抬头|往上抬|向上抬|上抬|往上仰|仰起|往上|向上|看天空?)(?:看)?(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?"), 15),
    ("down", re.compile(r"(?:低头|往下低|向下低|下压|往下压|俯下|往下|向下|看地面?)(?:看)?(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?"), 15),
    ("left", re.compile(r"(?:向|往)?左(?:转|旋|偏|移|看)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?"), 20),
    ("right", re.compile(r"(?:向|往)?右(?:转|旋|偏|移|看)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一眼))?"), 20),
)
_GIMBAL_HORIZON_RE = re.compile(rf"^{_GIMBAL_P}平视$")

_CHASSIS_L = r"(?:[再又])?(?:小车|车身|车辆|车子|底盘)?"
_SPEED_M = r"(?:(?P<speed>慢慢地?|慢点|慢速|稍微|轻轻地?|快点|快速|全速|中速|正常)(?:地|的)?)?"
_ROTATE_DEG_RE = re.compile(rf"^{_CHASSIS_L}(?:原地)?(?:向|往)?(?P<dir>[左右])?(?:转|旋|旋转|偏)(?:个)?(?P<deg>\d+)度$")
_ROTATE_CIRCLE_RE = re.compile(rf"^{_CHASSIS_L}(?:原地(?P<dir1>[左右])?(?:转圈|旋转)|(?:向|往)?(?P<dir2>[左右])?转圈)$")
_ROTATE_UTURN_RE = re.compile(rf"^{_CHASSIS_L}(?:原地(?P<dir1>[左右])?调头|(?:向|往)?(?P<dir2>[左右])?(?:调头|转身)|向后转)$")
_SPOT_DRIVE_RE = re.compile(rf"^{_CHASSIS_L}原地(?P<dir>[左右])?(?:(?P<kind>转圈|调头|旋转)|转)(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒)?$")
_CURVE_PATTERNS = (
    (re.compile(rf"^{_CHASSIS_L}{_SPEED_M}(?P<fb>前进|往前|向前|直行|后退|往后|向后|倒车)(?:同时|并且|并)?(?:向|往)?(?P<dir>[左右])(?:转|偏|拐)(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒)?$"), ("前进", "往前", "向前", "直行")),
    (re.compile(rf"^{_CHASSIS_L}{_SPEED_M}(?:向|往)?(?P<dir>[左右])(?P<fb>前方|后方)(?:走|开|前进|后退|移动|拐|转)?(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒)?$"), ("前方",)),
    (re.compile(rf"^{_CHASSIS_L}{_SPEED_M}(?:向|往)?(?P<dir>[左右])(?:拐弯|转弯|拐|转)(?:个)?(?P<dur>\d+(?:\.\d+)?)秒$"), None),
    (re.compile(rf"^{_CHASSIS_L}{_SPEED_M}(?:向|往)?(?P<dir>[左右])(?:拐弯|转弯)$"), None),
)
_STRAIGHT_PATTERNS = (
    (re.compile(rf"^{_CHASSIS_L}{_SPEED_M}(?:前进|往前走?|向前走?|前行|直行|直走|往前挪|向前挪|往前开|向前开|往前面走?)(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒|(?P<tiny>一点|两步))?$"), True),
    (re.compile(rf"^{_CHASSIS_L}{_SPEED_M}(?:后退|往后退?|向后退?|倒车|退后|倒退|往后倒|向后倒|往后挪|往后开)(?:个)?(?:(?P<dur>\d+(?:\.\d+)?)秒|(?P<tiny>一点|两步))?$"), False),
)


def split_clauses(norm_text: str) -> List[str]:
    """智能分句：保护枚举回中与弧线转向内连词。"""
    s = str(norm_text or "").strip()
    if not s:
        return []
    if _CENTER_VERB_RE.search(s):
        s = _MULTI_TARGET_ENUM_RE.sub(r"\1和\2", s)
    protected: List[str] = []
    s = _CURVE_CONJ_RE.sub(lambda m: (protected.append(m.group(0)) or f"\x00{len(protected) - 1}\x00"), s)
    out: List[str] = []
    for p in (x.strip() for x in _CLAUSE_SEP_RE.split(s)):
        if not p:
            continue
        for idx, orig in enumerate(protected):
            p = p.replace(f"\x00{idx}\x00", orig)
        p = _CLAUSE_TRIM_RE.sub("", p)
        if p:
            out.append(p)
    return out


def detect_clause_subject(clause: str) -> Optional[str]:
    low = clause.lower()
    for subj, kws in (
        ("gimbal", GIMBAL_SUBJECT_KWS),
        ("sonar", SONAR_SUBJECT_KWS),
        ("chassis", CHASSIS_SUBJECT_KWS),
        ("vision", VISION_SUBJECT_KWS),
        ("mode", CHASSIS_MODE_KWS),
        ("steer", STEER_SUBJECT_KWS),
    ):
        if any(k in low for k in kws):
            return subj
    return None


def classify_clauses(norm_text: str) -> List[Tuple[str, Optional[str]]]:
    """统一分句并解析句内主体继承（供 nlu.py 与 validator.py 共享）。"""
    out: List[Tuple[str, Optional[str]]] = []
    inherited: Optional[str] = None
    for c in split_clauses(norm_text):
        subj = detect_clause_subject(c)
        eff = subj if subj is not None else (inherited if inherited in ("gimbal", "sonar") else None)
        out.append((c, eff))
        inherited = eff if eff is not None else subj
    return out


def _speed_values(sw: Optional[str]) -> Tuple[int, int]:
    w = sw or ""
    if any(k in w for k in ("慢", "稍微", "轻轻")):
        return 25, -20
    if any(k in w for k in ("快", "全速")):
        return 45, -30
    return 35, -25


def _map_track_mode(raw: str) -> str:
    return "gimbal" if ("云台" in raw or raw == "gimbal") else ("chassis" if ("底盘" in raw or raw == "chassis") else "cascade")


def _parse_center(compact: str) -> Optional[List[Dict[str, Any]]]:
    if not _CENTER_VERB_RE.search(compact) or any(k in compact for k in ("跟踪器", "追踪器", "偏航", "陀螺仪", "yaw")) or _CENTER_NUM_UNIT_RE.search(compact):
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


def _parse_vision(compact: str) -> Optional[List[Dict[str, Any]]]:
    if _VISION_RESET_RE.match(compact):
        return [{"op": "vision", "reset_tracker": True}]
    if _VISION_DETECT_RE.match(compact):
        return [{"op": "vision", "vision_mode": "detect"}]
    if _VISION_STREAM_RE.match(compact):
        return [{"op": "vision", "vision_mode": "stream"}]
    m = _VISION_TRACK_RE.match(compact)
    if m:
        step: Dict[str, Any] = {"op": "vision", "vision_mode": "track"}
        if m.groupdict().get("tmode"):
            step["track_mode"] = _map_track_mode(m.group("tmode"))
        return [step]
    m2 = _VISION_TRACK_MODE_ONLY_RE.match(compact)
    if m2 and any(k in compact for k in ("追踪", "跟踪", "跟随", "级联")):
        return [{"op": "vision", "track_mode": _map_track_mode(m2.group("tmode"))}]
    return None


def _parse_sonar(compact: str) -> Tuple[Optional[List[Dict[str, Any]]], Optional[str]]:
    if _SONAR_FORBIDDEN_RE.search(compact):
        return None, "声呐舵机仅支持 0°~180° 角度定位，不支持按秒持续旋转或转圈"
    m_rel = _SONAR_REL_RE.match(compact)
    if m_rel:
        deg = int(m_rel.group("deg")) if m_rel.group("deg") else 15
        return [{"op": "sonar", "delta": deg if m_rel.group("dir") == "左" else -deg}], None
    m_abs = _SONAR_ABS_RE.match(compact)
    if m_abs:
        return [{"op": "sonar", "angle": int(m_abs.group("ang"))}], None
    for pat, ang in _SONAR_PRESETS:
        if pat.match(compact):
            return [{"op": "sonar", "angle": ang}], None
    return None, None


def _parse_gimbal(compact: str) -> Tuple[Optional[List[Dict[str, Any]]], Optional[str]]:
    if _GIMBAL_FORBIDDEN_RE.search(compact):
        return None, "云台仅支持按角度转动，请指定角度（如“云台左转30度”“云台抬头20度”）"
    if _GIMBAL_HORIZON_RE.match(compact):
        return [{"op": "gimbal", "level_horizon": True}], None
    m_y, m_p = _GIMBAL_ABS_YAW_RE.search(compact), _GIMBAL_ABS_PITCH_RE.search(compact)
    if m_y or m_p:
        step: Dict[str, Any] = {"op": "gimbal"}
        if m_p:
            step["pitch"] = int(m_p.group("val"))
        if m_y:
            step["yaw"] = int(m_y.group("val"))
        return [step], None
    step, has_rel = {"op": "gimbal"}, False
    rem = _GIMBAL_PREFIX_RE.sub("", compact)
    for key, pat, def_deg in _GIMBAL_REL_RES:
        m = pat.search(rem)
        if m:
            step[key] = int(m.group("deg")) if m.group("deg") else (10 if m.group("tiny") else def_deg)
            rem = rem[: m.start()] + rem[m.end() :]
            has_rel = True
    if has_rel:
        if ("up" in step and "down" in step) or ("left" in step and "right" in step):
            return None, "云台同一分句不能同时指定相反方向"
        if _GIMBAL_LEFTOVER_RE.sub("", rem):
            return None, None
        return [step], None
    return None, None


def _parse_chassis(compact: str, limits: VoiceLimits) -> Optional[List[Dict[str, Any]]]:
    spot_turn = max(1, min(int(limits.spot_turn), int(limits.max_turn)))
    m_deg = _ROTATE_DEG_RE.match(compact)
    if m_deg:
        deg, d = int(m_deg.group("deg")), m_deg.group("dir")
        if deg > 0 and (d is not None or deg in (90, 180, 360, 720)):
            return [{"op": "rotate", ("left_deg" if d == "左" else "right_deg"): deg}]
    for pat, deg in ((_ROTATE_CIRCLE_RE, 360), (_ROTATE_UTURN_RE, 180)):
        m = pat.match(compact)
        if m:
            d = m.groupdict().get("dir1") or m.groupdict().get("dir2") or "右"
            return [{"op": "rotate", ("left_deg" if d == "左" else "right_deg"): deg}]
    m_spot = _SPOT_DRIVE_RE.match(compact)
    if m_spot and not (m_spot.group("kind") and not m_spot.group("dur")):
        d = m_spot.group("dir") or "右"
        dur = round(float(m_spot.group("dur")), 2) if m_spot.group("dur") else 1.0
        return [{"op": "drive", "throttle": 0, "turn": (-spot_turn if d == "左" else spot_turn), "duration_s": dur}]
    for pat, fwd_vals in _CURVE_PATTERNS:
        m_c = pat.match(compact)
        if m_c:
            gd = m_c.groupdict()
            fwd_t, rev_t = _speed_values(gd.get("speed"))
            is_fwd = True if fwd_vals is None else (gd.get("fb") in fwd_vals)
            thr = min(fwd_t, 30) if is_fwd else rev_t
            trn = -35 if gd.get("dir") == "左" else 35
            dur = round(float(gd["dur"]), 2) if gd.get("dur") else 1.0
            return [{"op": "drive", "throttle": thr, "turn": trn, "duration_s": dur}]
    for pat, is_fwd in _STRAIGHT_PATTERNS:
        m_s = pat.match(compact)
        if m_s:
            fwd_t, rev_t = _speed_values(m_s.group("speed"))
            tiny = bool(m_s.group("tiny")) or ("挪" in compact)
            dur = 0.8 if (tiny and not m_s.group("dur")) else (round(float(m_s.group("dur")), 2) if m_s.group("dur") else 1.0)
            thr = (min(fwd_t, 25) if (tiny and not m_s.group("dur")) else fwd_t) if is_fwd else rev_t
            return [{"op": "drive", "throttle": thr, "turn": 0, "duration_s": dur}]
    return None


def _can_merge_gimbal(prev: Dict[str, Any], nxt: Dict[str, Any]) -> bool:
    if prev.get("op") != "gimbal" or nxt.get("op") != "gimbal":
        return False
    if any(k in prev or k in nxt for k in ("pitch", "yaw", "level_horizon")):
        return False
    return not (("up" in prev or "down" in prev) and ("up" in nxt or "down" in nxt)) and not (
        ("left" in prev or "right" in prev) and ("left" in nxt or "right" in nxt)
    )


def _parse_single_clause(clause: str, *, inherited: Optional[str], has_other: bool, limits: VoiceLimits) -> Tuple[Optional[List[Dict[str, Any]]], Optional[str], Optional[str]]:
    compact = _CLAUSE_COMPACT_RE.sub("", clause).lower()
    if not compact:
        return None, inherited, None
    if _DISARM_CLAUSE_RE.match(compact):
        return [{"op": "disarm"}], None, None
    m_wd = _WAIT_DUR_RE.match(compact)
    if m_wd and float(m_wd.group("dur")) > 0:
        return [{"op": "wait", "duration_s": round(float(m_wd.group("dur")), 2)}], inherited, None
    if _WAIT_SHORT_RE.match(compact) and (has_other or compact.startswith("等")):
        return [{"op": "wait", "duration_s": 0.5}], inherited, None
    if compact in _NEG_CHASSIS_CLAUSE_SET:
        return ([], "chassis", None) if has_other else (None, "chassis", None)
    if compact in _STANDALONE_STOP_SET:
        return [{"op": "stop"}], "chassis", None
    if _RESET_YAW_RE.match(compact):
        return [{"op": "reset_yaw"}], "imu", None
    ctr = _parse_center(compact)
    if ctr is not None:
        return ctr, None, None
    vis = _parse_vision(compact)
    if vis is not None:
        return vis, "vision", None
    for pat, cm in _MODE_PATTERNS:
        if pat.match(compact):
            return [{"op": "mode", "chassis_mode": cm}], "mode", None
    if _STEER_AK_RE.match(compact):
        return [{"op": "steer", "strategy": "ak"}], "steer", None
    if _STEER_AR_RE.match(compact):
        return [{"op": "steer", "strategy": "ar"}], "steer", None
    m_la = _LEVEL_ABS_RE.match(compact)
    if m_la:
        return [{"op": "level", "level": int(m_la.group("val"))}], "level", None
    m_lr = _LEVEL_REL_RE.match(compact)
    if m_lr:
        val = int(m_lr.group("val")) if m_lr.group("val") else 10
        delta = val if m_lr.group("op") in ("调高", "提高", "增加", "加", "上调", "高") else -val
        return [{"op": "level", "delta": delta}], "level", None

    explicit = detect_clause_subject(compact)
    eff = explicit if explicit is not None else (inherited if (inherited in ("gimbal", "sonar") and not any(k in compact for k in CHASSIS_SUBJECT_KWS)) else None)
    if eff == "sonar":
        st, rej = _parse_sonar(compact)
        return st, "sonar", rej
    if eff == "gimbal":
        st, rej = _parse_gimbal(compact)
        return st, "gimbal", rej
    if not any(k in compact for k in PERIPHERAL_SUBJECT_KWS):
        ch = _parse_chassis(compact, limits)
        if ch is not None:
            return ch, "chassis", None
    return None, explicit, None


def parse_rule_nlu(text: str, *, limits: Optional[VoiceLimits] = None, normalized: Optional[NormalizedText] = None) -> Optional[VoicePlan]:
    """0ms 确定性规则解析器：安全急停 -> 专用清锁 -> 9 类只读查询 -> 模糊拒答 -> 分句槽位解析。"""
    nt = normalized if normalized is not None else normalize_text(text)
    if not nt.raw:
        return None
    if not nt.norm:
        return fp_rej("未听清具体控车指令，请说明目标和动作（如“往前走两秒”“云台回中”）") if _HAS_WORD_CHAR_RE.search(nt.raw) else None

    norm = nt.norm
    compact_all = _COMPACT_ALL_RE.sub("", norm)
    if compact_all in _NEGATIVE_STOP_SET:
        return fp_rej("不支持“不要停”，请说明具体行驶方向与时长（如“往前走两秒”）")
    if any(w in compact_all for w in _HARD_STOP_CN if not (w == "别动" and any(n in compact_all for n in _NEG_CHASSIS_CLAUSE_SET))) or _HARD_STOP_EN.search(nt.raw):
        return fp_ok([{"op": "stop"}])
    stripped_ts = _TRACK_STOP_CONJ_RE.sub("", compact_all.replace("停止追踪", "").replace("停止跟踪", "").replace("停止跟随", ""))
    if stripped_ts in _STANDALONE_STOP_SET:
        return fp_ok([{"op": "stop"}])
    if is_failsafe_unlock_phrase(norm):
        return fp_ok([{"op": "mode", "chassis_mode": "offboard", "clear_failsafe": True}])
    if _RAW_CLEAR_FAULT_RE.search(compact_all):
        return fp_rej("为确保安全，解除故障锁存请完整说“确认安全清除故障并武装”，或点击 Offboard+Arm / 输入 :arm")

    for pat, topic, use_search in _QUERY_RULES:
        if (pat.search(compact_all) if use_search else pat.match(compact_all)):
            return fp_ok([{"op": "query", "topic": topic}])

    for pat, use_search, reason in _FAST_REJECT_TABLE:
        if (pat.search(compact_all) if use_search else pat.match(compact_all)):
            return fp_rej(reason)
    if len(compact_all) > 60 and not any(k in compact_all for k in _ANY_CONTROL_KWS):
        return fp_rej("仅支持小车控制指令，请简短说明操作（如“往前走两秒”“云台回中”）")

    clauses = split_clauses(norm)
    if not clauses:
        return None
    lim = limits or VoiceLimits()
    all_steps: List[Dict[str, Any]] = []
    inherited: Optional[str] = None
    has_other = len(clauses) > 1
    for clause in clauses:
        steps, next_subj, rej = _parse_single_clause(clause, inherited=inherited, has_other=has_other, limits=lim)
        if rej is not None:
            return fp_rej(rej)
        if steps is None:
            return None
        for step in steps:
            if all_steps and _can_merge_gimbal(all_steps[-1], step):
                all_steps[-1] = {**all_steps[-1], **step}
            else:
                all_steps.append(step)
        inherited = next_subj
    return fp_ok(all_steps) if all_steps else None
