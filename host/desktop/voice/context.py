"""host/desktop/voice/context.py — 短程多轮上下文指代解析器（15s TTL，零 Ollama 历史污染）。"""

from __future__ import annotations

import re
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional

try:
    from ui.styles import vision_ui_state
except ImportError:
    from ..ui.styles import vision_ui_state

from .schema import VoicePlan, fp_ok, fp_rej

DEFAULT_CONTEXT_TTL_S = 15.0
_COMPACT_RE = re.compile(r"[\s，,。\.！!？?、；;：:]+")

# 仅匹配显式指代短句（严禁吞掉独立完整指令或急停词）
_SPEED_UP_RE = re.compile(r"^(?:再)?(?:快一点|快点|加快|加速|提速)$")
_SPEED_DOWN_RE = re.compile(r"^(?:再)?(?:慢一点|慢点|减速|降速)$")
_REPEAT_RE = re.compile(r"^(?:再来一次|再做一次|再来一遍|再执行一次|重复一次|重复刚才(?:的)?)$")
_REVERSE_BACK_RE = re.compile(r"^(?:反方向)?(?:退回来|退回去|倒回来|倒回去)$")

_DRIVE_FWD_CONT_RE = re.compile(
    r"^(?:再(?:往前|向前|前进|走|开)(?:走|开)?(?:一点|一丢丢|一下|一会)?|继续(?:走|往前|向前|前进))"
    r"(?:(?P<dur>\d+(?:\.\d+)?)秒)?$"
)
_DRIVE_REV_CONT_RE = re.compile(
    r"^(?:再(?:后退|往后|向后|倒车)(?:一点|一丢丢|一下|一会)?|继续(?:后退|往后|倒车))"
    r"(?:(?P<dur>\d+(?:\.\d+)?)秒)?$"
)

_ROTATE_CONT_DIR_RE = re.compile(
    r"^再(?:向|往)?(?P<dir>[左右])(?:转|旋|旋转|偏)(?:个)?(?:(?P<deg>\d+)度|(?P<tiny>一点|一下))?$"
)
_ROTATE_CONT_SAME_RE = re.compile(r"^(?:再转(?:一点|一下)|继续转)$")

_GIMBAL_UP_CONT_RE = re.compile(r"^再(?:高|抬高|往上抬?|向上抬?|抬头)(?:一点|一下|(?:个)?(?P<deg>\d+)度)?$")
_GIMBAL_DOWN_CONT_RE = re.compile(r"^再(?:低|压低|往下低?|向下低?|低头)(?:一点|一下|(?:个)?(?P<deg>\d+)度)?$")
_LR_CONT_RE = re.compile(
    r"^再(?:向|往)?(?P<dir>[左右])(?:转|偏|移|看)?(?:一点|一下|(?:个)?(?P<deg>\d+)度)?$"
)

_CLEAR_OPS = frozenset({"stop", "disarm", "mode", "vision", "steer"})
_RECORDABLE_SUBJECT = {
    "drive": "chassis",
    "rotate": "chassis",
    "gimbal": "gimbal",
    "sonar": "sonar",
    "level": "level",
}


@dataclass(frozen=True)
class LastIntent:
    """最近一条成功执行的原子动作记录。"""

    op: str
    params: Dict[str, Any]
    subject: str
    ts: float


class ShortTermContext:
    """本地短程上下文（仅记录最近 1 条原子动作，15s TTL，状态变更自动清空）。"""

    def __init__(
        self,
        *,
        ttl_s: float = DEFAULT_CONTEXT_TTL_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.ttl_s = max(0.1, float(ttl_s))
        self._clock = clock
        self._lock = threading.RLock()
        self._last: Optional[LastIntent] = None
        self._last_mode: Optional[int] = None
        self._last_vision_owned: Optional[bool] = None

    def clear(self) -> None:
        with self._lock:
            self._last = None

    def set_context(
        self,
        op: str,
        params: Dict[str, Any],
        subject: str,
        *,
        age_s: float = 0.0,
        snap: Optional[Dict[str, Any]] = None,
    ) -> None:
        """注入指定上下文记录（供评测基准与单元测试使用）。"""
        with self._lock:
            self._last = LastIntent(
                op=str(op),
                params=dict(params or {}),
                subject=str(subject),
                ts=self._clock() - float(age_s),
            )
            if snap is not None:
                tel = snap.get("telemetry") or {}
                self._last_mode = tel.get("mode")
                self._last_vision_owned = bool(vision_ui_state(snap)["vision_owned"])

    def sync_state(self, snap: Optional[Dict[str, Any]]) -> None:
        """强安全状态同步：断连、Failsafe、模式切换、OwnerVision 切权时立即清空上下文。"""
        if not snap:
            return
        with self._lock:
            connected = bool(snap.get("connected", False))
            tel = snap.get("telemetry") or {}
            failsafe = bool(tel.get("failsafe", False))
            mode = tel.get("mode")
            vision_owned = bool(vision_ui_state(snap)["vision_owned"])

            if not connected or failsafe or vision_owned:
                self._last = None
            elif self._last_mode is not None and mode is not None and mode != self._last_mode:
                self._last = None
            elif self._last_vision_owned is not None and vision_owned != self._last_vision_owned:
                self._last = None

            self._last_mode = mode if connected else None
            self._last_vision_owned = vision_owned if connected else None

    def get(self) -> Optional[LastIntent]:
        """返回未过期的最近一条动作；超时 15s 自动清空。"""
        with self._lock:
            if self._last is None:
                return None
            if (self._clock() - self._last.ts) > self.ttl_s:
                self._last = None
                return None
            return self._last

    def record_execution(
        self,
        executed_steps: List[Dict[str, Any]],
        *,
        raw_steps: Optional[List[Dict[str, Any]]] = None,
        snap: Optional[Dict[str, Any]] = None,
    ) -> None:
        """记录本轮成功执行的最后一条原子动作；涉及停/撤防/切模式/切视觉/回中/切转向时清理冲突上下文。"""
        if not executed_steps:
            return
        with self._lock:
            if any(str(s.get("op") or "") in _CLEAR_OPS for s in executed_steps):
                self._last = None
                if snap is not None:
                    self.sync_state(snap)
                return

            # 若为纯只读查询则保留原上下文不变
            if all(str(s.get("op") or "") == "query" for s in executed_steps):
                return

            chosen_idx = -1
            for idx in range(len(executed_steps) - 1, -1, -1):
                if str(executed_steps[idx].get("op") or "") in _RECORDABLE_SUBJECT:
                    chosen_idx = idx
                    break
            if chosen_idx < 0:
                # 若仅执行了 center 等非记录动作，清理对应主体或全部冲突上下文
                for s in executed_steps:
                    if str(s.get("op") or "") == "center":
                        tgt = str(s.get("target") or "all").lower()
                        if tgt == "all" or (self._last is not None and (
                            (tgt == "gimbal" and self._last.subject == "gimbal")
                            or (tgt == "sonar" and self._last.subject == "sonar")
                            or (tgt == "steering" and self._last.subject == "chassis")
                        )):
                            self._last = None
                return

            step = dict(executed_steps[chosen_idx])
            op = str(step["op"])
            # 对云台/声呐相对动作保留原始相对参数，便于“再来一次”继续微调
            if raw_steps and len(raw_steps) == len(executed_steps):
                raw_s = raw_steps[chosen_idx]
                if isinstance(raw_s, dict) and raw_s.get("op") == op:
                    if op == "gimbal" and any(k in raw_s for k in ("up", "down", "left", "right")):
                        for k in ("up", "down", "left", "right"):
                            if k in raw_s:
                                step[k] = raw_s[k]
                    elif op == "sonar" and "delta" in raw_s:
                        step["delta"] = raw_s["delta"]

            self._last = LastIntent(
                op=op,
                params=step,
                subject=_RECORDABLE_SUBJECT[op],
                ts=self._clock(),
            )
            if snap is not None:
                tel = snap.get("telemetry") or {}
                self._last_mode = tel.get("mode")
                self._last_vision_owned = bool(vision_ui_state(snap)["vision_owned"])

    def resolve(
        self,
        norm_text: str,
        *,
        snap: Optional[Dict[str, Any]] = None,
        **_unused: Any,
    ) -> Optional[VoicePlan]:
        """按保守白名单将指代短句解析为确定性 VoicePlan；未命中返回 None 交常规流程。"""
        if snap is not None:
            self.sync_state(snap)
        last = self.get()
        compact = _COMPACT_RE.sub("", str(norm_text or "")).lower()
        if not compact:
            return None

        # “再来一次”与“退回来”在无上下文时直接给清晰拒答，不送 LLM 猜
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

        # 决策 5-A：“快一点/慢一点”仅在 15s 内上轮为 level 时输出 level ± 10，否则放行至 rule_nlu 安全拒答
        for pat, delta in ((_SPEED_UP_RE, 10), (_SPEED_DOWN_RE, -10)):
            if pat.match(compact):
                return fp_ok([{"op": "level", "delta": delta}]) if last.op == "level" else None

        # 同向微调：drive（“继续走”保留前向/倒车/原地转原方向，显式“往前/前进”才切前向）
        if last.op == "drive":
            m_fwd = _DRIVE_FWD_CONT_RE.match(compact)
            if m_fwd:
                prev_thr = int(last.params.get("throttle", 30))
                prev_trn = int(last.params.get("turn", 0))
                prev_dur = float(last.params.get("duration_s", 1.0))
                explicit_fwd = any(k in compact for k in ("往前", "向前", "前进"))
                thr = (prev_thr if prev_thr > 0 else 25) if explicit_fwd else prev_thr
                trn = (prev_trn if prev_thr > 0 else 0) if explicit_fwd else prev_trn
                dur = round(float(m_fwd.group("dur")), 2) if m_fwd.group("dur") else round(min(1.0, max(0.5, prev_dur)), 2)
                return fp_ok([{"op": "drive", "throttle": thr, "turn": trn, "duration_s": dur}])
            m_rev = _DRIVE_REV_CONT_RE.match(compact)
            if m_rev:
                prev_thr = int(last.params.get("throttle", -25))
                thr = prev_thr if prev_thr < 0 else -25
                dur = round(float(m_rev.group("dur")), 2) if m_rev.group("dur") else 0.8
                return fp_ok([{"op": "drive", "throttle": thr, "turn": 0, "duration_s": dur}])

        # 同向微调：rotate
        if last.op == "rotate":
            m_rd = _ROTATE_CONT_DIR_RE.match(compact)
            if m_rd:
                deg = int(m_rd.group("deg")) if m_rd.group("deg") else 10
                return fp_ok([{"op": "rotate", ("left_deg" if m_rd.group("dir") == "左" else "right_deg"): deg}])
            if _ROTATE_CONT_SAME_RE.match(compact):
                return fp_ok([{"op": "rotate", ("left_deg" if "left_deg" in last.params else "right_deg"): 10}])

        # 同向微调：gimbal（继承云台主体，免重复说“云台”）
        if last.op == "gimbal":
            for pat, key in ((_GIMBAL_UP_CONT_RE, "up"), (_GIMBAL_DOWN_CONT_RE, "down")):
                m = pat.match(compact)
                if m:
                    return fp_ok([{"op": "gimbal", key: int(m.group("deg")) if m.group("deg") else 10}], context_subject="gimbal")
            m_lr = _LR_CONT_RE.match(compact)
            if m_lr:
                deg = int(m_lr.group("deg")) if m_lr.group("deg") else 10
                return fp_ok([{"op": "gimbal", ("left" if m_lr.group("dir") == "左" else "right"): deg}], context_subject="gimbal")

        # 同向微调：sonar（继承声呐主体）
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
