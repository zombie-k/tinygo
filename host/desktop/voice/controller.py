"""host/desktop/voice/controller.py — 统一纯函数 plan_and_validate() 与 VoiceController 门面。

线程与软依赖约定：
  - plan_and_validate() 是无副作用纯函数，可在任意线程调用，同时服务 VoiceController 与 tools/eval-voice-nlu.py；
  - VoiceController 内部在后台工作线程执行 ASR/LLM/宏调度，PTT 录音不中断在途动作队列，
    并通过 _submit_gen 代际令牌阻止过期线程回写 ShortTermContext；
  - ASR/TTS/Ollama 均为按需惰性软依赖。
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional

try:
    import protocol_gen as pgen
except ImportError:
    from .. import protocol_gen as pgen

from .asr import AudioGateError, LocalASR, PTTRecorder, SAMPLE_RATE
from .feedback import AudioFeedback
from .nlu import DEFAULT_CONTEXT_TTL_S, NormalizedText, ShortTermContext, normalize_text, parse_rule_nlu
from .planner import CommandPlanner
from .policy import ExecutionResult, VoiceLimits, VoicePlan, format_steps_reply
from .query import QueryResponder
from .runner import StepRunner
from .validator import SafetyValidator, check_pre_llm_gate, is_immediate_safety_plan, is_pure_query_steps


@dataclass
class PlanDecision:
    """纯函数 plan_and_validate() 的确定性输出（供 VoiceController 与评测器共用）。"""

    ok: bool
    steps: List[Dict[str, Any]] = field(default_factory=list)
    raw_steps: List[Dict[str, Any]] = field(default_factory=list)
    reply: str = ""
    source: str = "none"       # "fastpath" | "local" | "llm" | "none"
    latency_ms: float = 0.0
    clamped: bool = False
    llm_called: bool = False
    gate_rejected: bool = False
    delegated_to_llm: bool = False
    normalized: NormalizedText = field(default_factory=lambda: NormalizedText("", ""))


def plan_and_validate(
    text: str,
    snap: Dict[str, Any],
    *,
    limits: Optional[VoiceLimits] = None,
    context: Optional[ShortTermContext] = None,
    planner: Optional[CommandPlanner] = None,
    auto_arm: bool = False,
    prefast: Optional[VoicePlan] = None,
    real_snap: Optional[Dict[str, Any]] = None,
) -> PlanDecision:
    """端到端无副作用规划与校验纯函数：Normalize -> Context -> Rule NLU -> Pre-LLM Gate -> Planner -> SafetyValidator。"""
    raw = str(text or "").strip()
    nt = normalize_text(raw)
    if not raw:
        return PlanDecision(ok=False, reply="空指令", source="local", normalized=nt)

    lim = limits or VoiceLimits()
    validator = SafetyValidator(limits=lim)
    plan: Optional[VoicePlan] = prefast

    if plan is None and context is not None:
        plan = context.resolve(nt.norm, snap=snap)
    if plan is None:
        plan = parse_rule_nlu(raw, limits=lim, normalized=nt)

    llm_called = False
    if plan is None:
        gate_err = check_pre_llm_gate(nt.norm, snap, auto_arm=auto_arm, normalized=nt)
        if gate_err is not None:
            return PlanDecision(ok=False, reply=gate_err, source="local", gate_rejected=True, normalized=nt)
        if planner is None:
            return PlanDecision(ok=False, reply="需交由 LLM 兜底解析", source="none", delegated_to_llm=True, normalized=nt)
        llm_called = True
        try:
            plan = planner.plan(nt.norm or raw)
        except Exception as exc:
            return PlanDecision(ok=False, reply=str(exc), source="llm", llm_called=True, normalized=nt)

    is_query = bool(plan.ok and is_pure_query_steps(plan.steps))
    val_snap = (real_snap if real_snap is not None else snap) if is_query else snap
    ok, steps, err, clamped = validator.validate(plan, val_snap, raw_text=raw, auto_arm=auto_arm, normalized=nt)
    if not ok:
        return PlanDecision(
            ok=False,
            reply=err,
            source=plan.source,
            latency_ms=plan.latency_ms,
            llm_called=llm_called,
            normalized=nt,
        )

    reply = QueryResponder.format_steps(steps, val_snap) if is_query else format_steps_reply(steps, clamped=clamped)
    return PlanDecision(
        ok=True,
        steps=steps,
        raw_steps=list(plan.steps),
        reply=reply,
        source=plan.source,
        latency_ms=plan.latency_ms,
        clamped=clamped,
        llm_called=llm_called,
        normalized=nt,
    )


class VoiceController:
    """语音/文本控车统一门面：串联 plan_and_validate()、StepRunner、PTT/ASR 与 AudioFeedback。"""

    def __init__(
        self,
        session: Any,
        planner: Optional[CommandPlanner] = None,
        *,
        limits: Optional[VoiceLimits] = None,
        auto_arm: bool = False,
        dry_run: bool = False,
        slice_s: float = 0.05,
        context_ttl_s: float = DEFAULT_CONTEXT_TTL_S,
        context: Optional[ShortTermContext] = None,
        asr: Optional[Any] = None,
        recorder: Optional[Any] = None,
        asr_model_dir: Optional[str] = None,
        beep_enabled: bool = True,
        tts_enabled: bool = False,
        feedback: Optional[Any] = None,
        on_result: Optional[Callable[[ExecutionResult], None]] = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Optional[Callable[[float], None]] = None,
    ) -> None:
        self.session = session
        self.planner = planner
        self.limits = limits or VoiceLimits()
        self.runner = StepRunner(session, limits=self.limits, slice_s=slice_s, clock=clock, sleep=sleep)
        self.context = context if context is not None else ShortTermContext(ttl_s=context_ttl_s, clock=clock)
        self.auto_arm = bool(auto_arm)
        self.dry_run = bool(dry_run)
        self._asr = asr
        self._recorder = recorder
        self._asr_model_dir = asr_model_dir
        self.feedback = feedback if feedback is not None else AudioFeedback(beep_enabled=beep_enabled, tts_enabled=tts_enabled)
        self._on_result = on_result

        self._lock = threading.Lock()
        self._submit_gen = 0
        self._ptt_gen = 0
        self._seq = 0
        self._state = "idle"
        self._recording = False
        self._last_text = ""
        self._last_norm = ""
        self._last_via = ""
        self._last_plan_summary = ""
        self._last_reply = "预演模式就绪（仅解析与校验，不下发控制帧）" if self.dry_run else "就绪（急停词 0ms 本地拦截）"
        self._last_source = ""
        self._last_latency_ms = 0.0
        self._step_progress = ""

    def _abort_planner(self) -> None:
        fn = getattr(self.planner, "abort_inflight", None)
        if callable(fn):
            try:
                fn()
            except Exception:
                pass

    def _set_status(
        self,
        state: str,
        reply: str,
        *,
        text: Optional[str] = None,
        norm_text: Optional[str] = None,
        input_via: Optional[str] = None,
        plan_summary: Optional[str] = None,
        source: str = "",
        latency_ms: float = 0.0,
        step_progress: Optional[str] = None,
    ) -> None:
        with self._lock:
            self._seq += 1
            self._state = state
            self._last_reply = reply
            if text is not None:
                self._last_text = text
            if norm_text is not None:
                self._last_norm = norm_text
            if input_via is not None:
                self._last_via = input_via
            if plan_summary is not None:
                self._last_plan_summary = plan_summary
            self._last_source = source
            self._last_latency_ms = latency_ms
            self._step_progress = step_progress if step_progress is not None else ("" if state != "running" else self._step_progress)

    def status_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "seq": self._seq,
                "state": self._state,
                "text": self._last_text,
                "raw_text": self._last_text,
                "norm_text": self._last_norm,
                "input_via": self._last_via,
                "plan_summary": self._last_plan_summary,
                "reply": self._last_reply,
                "source": self._last_source,
                "latency_ms": self._last_latency_ms,
                "step_progress": self._step_progress,
                "auto_arm": self.auto_arm,
                "dry_run": self.dry_run,
                "beep_enabled": bool(getattr(self.feedback, "beep_enabled", False)),
                "tts_enabled": bool(getattr(self.feedback, "tts_enabled", False)),
                "recording": self._recording,
                "running": self._recording or self._state in ("recording", "transcribing", "planning", "running") or self.runner.running,
            }

    def set_auto_arm(self, enabled: bool) -> None:
        with self._lock:
            self.auto_arm = bool(enabled)
            self._seq += 1

    def set_beep_enabled(self, enabled: bool) -> None:
        if hasattr(self.feedback, "set_beep_enabled"):
            self.feedback.set_beep_enabled(bool(enabled))
        with self._lock:
            self._seq += 1

    def set_tts_enabled(self, enabled: bool) -> None:
        if hasattr(self.feedback, "set_tts_enabled"):
            self.feedback.set_tts_enabled(bool(enabled))
        with self._lock:
            self._seq += 1

    def _get_recorder(self) -> Any:
        with self._lock:
            if self._recorder is None:
                self._recorder = PTTRecorder()
            return self._recorder

    def _get_asr(self) -> Any:
        with self._lock:
            if self._asr is None:
                self._asr = LocalASR(model_dir=self._asr_model_dir)
            return self._asr

    def abort_ptt(self) -> bool:
        """中止在途录音（不打断在途语音动作队列）。"""
        with self._lock:
            self._ptt_gen += 1
            was_rec, self._recording, rec = self._recording, False, self._recorder
        if rec is not None:
            try:
                rec.abort()
            except Exception:
                pass
        if was_rec:
            if self.runner.running:
                with self._lock:
                    self._seq += 1
                    self._state = "running"
            else:
                self._set_status("idle", "已取消录音", source="asr")
        return was_rec

    def start_ptt(self) -> bool:
        """开始 PTT 录音（不中断在途动作队列）。"""
        rec = self._get_recorder()
        with self._lock:
            if self._recording:
                return True
            self._ptt_gen += 1
            pg = self._ptt_gen
        try:
            backend = rec.start()
        except Exception as exc:
            self._set_status("error", str(exc), source="asr", input_via="mic")
            self.feedback.beep("reject")
            return False
        with self._lock:
            if self._ptt_gen != pg:
                rec.abort()
                return False
            self._recording = True
        self.feedback.beep("rec_start")
        self._set_status("recording", f"录音中({backend}，松开识别)…", text="", norm_text="", input_via="mic", plan_summary="", source="asr")
        return True

    def stop_ptt_and_submit(self, *, auto_arm: Optional[bool] = None) -> bool:
        with self._lock:
            if not self._recording:
                return False
            self._recording = False
            pg, rec = self._ptt_gen, self._recorder
            use_arm = self.auto_arm if auto_arm is None else bool(auto_arm)
        if rec is None:
            return False
        try:
            pcm = rec.stop()
        except Exception as exc:
            if not self._is_ptt_stale(pg):
                self._set_status("error", str(exc), source="asr", input_via="mic")
                self.feedback.beep("reject")
            return False
        self.feedback.beep("rec_stop")
        if self._is_ptt_stale(pg):
            return False
        if not pcm:
            self._finish(ExecutionResult(ok=False, reply="录音过短，请按住说完再松开", status="rejected", source="gate"), "", norm_text="", input_via="mic", plan_summary="")
            return False
        sr = int(getattr(rec, "sample_rate", SAMPLE_RATE))
        self._set_status("transcribing", "语音识别中(CPU)…", source="asr", input_via="mic")
        threading.Thread(target=self._run_asr, args=(pcm, sr, pg, use_arm), daemon=True, name="voice-asr").start()
        return True

    def _run_asr(self, pcm: bytes, sr: int, pg: int, use_arm: bool) -> None:
        t0 = time.monotonic()
        try:
            text = str(self._get_asr().transcribe_pcm16(pcm, sample_rate=sr) or "").strip()
        except AudioGateError as exc:
            if not self._is_ptt_stale(pg):
                self._finish(ExecutionResult(ok=False, reply=str(exc), status="rejected", source="gate"), "", norm_text="", input_via="mic", plan_summary="")
            return
        except Exception as exc:
            if not self._is_ptt_stale(pg):
                self._finish(ExecutionResult(ok=False, reply=str(exc), status="error", source="asr", latency_ms=(time.monotonic() - t0) * 1000.0), "", norm_text="", input_via="mic", plan_summary="")
            return
        if self._is_ptt_stale(pg):
            return
        if not text:
            self._finish(ExecutionResult(ok=False, reply="未识别到有效语音", status="rejected", source="asr", latency_ms=(time.monotonic() - t0) * 1000.0), "", norm_text="", input_via="mic", plan_summary="")
            return
        with self._lock:
            if self._ptt_gen != pg:
                return
            self._submit_gen += 1
            sgen = self._submit_gen
        self._run_pipeline(text, sgen, use_arm, input_via="mic")

    def cancel_all(self, *, zero_drive: bool = True, reason: str = "已取消语音队列") -> None:
        with self._lock:
            self._submit_gen += 1
            self._ptt_gen += 1
            was_rec, self._recording, rec = self._recording, False, self._recorder
            was_busy = was_rec or self._state in ("recording", "transcribing", "planning", "running") or self.runner.running
        self.context.clear()
        self._abort_planner()
        if rec is not None:
            try:
                rec.abort()
            except Exception:
                pass
        self.runner.cancel_all(zero_drive=zero_drive and not self.dry_run)
        if was_busy:
            self._set_status("cancelled", reason, source="local")

    def start_warmup(self) -> None:
        wfn = getattr(self.planner, "warmup", None)
        if callable(wfn):
            threading.Thread(target=lambda: self._quiet_call(wfn), daemon=True, name="voice-warmup").start()
        cand = self._asr or LocalASR(model_dir=self._asr_model_dir)
        if hasattr(cand, "availability") and cand.availability()[0]:
            self._asr = cand
            threading.Thread(target=lambda: self._quiet_call(cand.warmup), daemon=True, name="voice-asr-warmup").start()

    @staticmethod
    def _quiet_call(fn: Callable[[], Any]) -> None:
        try:
            fn()
        except Exception:
            pass

    def execute_text(self, text: str, *, auto_arm: Optional[bool] = None) -> ExecutionResult:
        self.abort_ptt()
        with self._lock:
            self._submit_gen += 1
            sgen = self._submit_gen
            use_arm = self.auto_arm if auto_arm is None else bool(auto_arm)
        return self._run_pipeline(text, sgen, use_arm, input_via="text")

    def submit_text(self, text: str, *, auto_arm: Optional[bool] = None) -> None:
        raw = str(text or "").strip()
        if not raw:
            return
        self.abort_ptt()
        with self._lock:
            self._submit_gen += 1
            sgen = self._submit_gen
            use_arm = self.auto_arm if auto_arm is None else bool(auto_arm)
        fp = parse_rule_nlu(raw, limits=self.limits)
        prefast = fp if is_immediate_safety_plan(fp) else None
        if prefast is not None:
            self.context.clear()
            self._abort_planner()
            self.runner.cancel_all(zero_drive=False)
        threading.Thread(target=self._run_pipeline, args=(raw, sgen, use_arm, prefast, "text"), daemon=True, name="voice-exec").start()

    def _effective_snap(self) -> Dict[str, Any]:
        snap = self.session.snapshot()
        if self.dry_run and not snap.get("connected"):
            return {
                **snap,
                "connected": True,
                "is_udp": True,
                "uart_drive": True,
                "agent": {"ok": True, "owner": "pc", "has_vision": True, "has_detector": True, "vision_mode": "detect", "track_mode": "cascade"},
                "telemetry": {**(snap.get("telemetry") or {}), "mode": pgen.MODE_OFFBOARD, "armed": True, "failsafe": False, "obstacle": False, "imu_ok": True},
            }
        return snap

    def _is_stale(self, sgen: int) -> bool:
        with self._lock:
            return self._submit_gen != sgen

    def _is_ptt_stale(self, pg: int) -> bool:
        with self._lock:
            return self._ptt_gen != pg

    def _finish(self, res: ExecutionResult, text: str, *, norm_text: str, input_via: str, plan_summary: str) -> ExecutionResult:
        self._set_status(res.status, res.reply, text=text, norm_text=norm_text, input_via=input_via, plan_summary=plan_summary, source=res.source, latency_ms=res.latency_ms)
        tag = "SYS" if res.ok else ("WARN" if res.status in ("rejected", "aborted", "cancelled") else "ERR")
        if hasattr(self.session, "log"):
            self.session.log(tag, f"[VOICE/{res.source} {res.latency_ms:.0f}ms] {text!r} -> {res.reply}")
        try:
            self.feedback.notify_result(res)
        except Exception:
            pass
        if self._on_result is not None:
            try:
                self._on_result(res)
            except Exception:
                pass
        return res

    def _run_pipeline(self, text: str, sgen: int, use_arm: bool, prefast: Optional[VoicePlan] = None, input_via: str = "text") -> ExecutionResult:
        raw = str(text or "").strip()
        if not raw:
            return ExecutionResult(ok=False, reply="空指令", status="rejected", source="local")

        real_snap = self.session.snapshot()
        eff_snap = self._effective_snap()
        self.context.sync_state(eff_snap)

        if prefast is not None and is_immediate_safety_plan(prefast):
            self.context.clear()
            self._abort_planner()
            self.runner.cancel_all(zero_drive=False)

        nt = normalize_text(raw)
        if prefast is None and self.context.resolve(nt.norm, snap=eff_snap) is None and parse_rule_nlu(raw, limits=self.limits, normalized=nt) is None:
            self._set_status("planning", f"解析中：{raw}", text=raw, norm_text=nt.norm, input_via=input_via, plan_summary="", source="llm")

        dec = plan_and_validate(
            raw,
            eff_snap,
            limits=self.limits,
            context=self.context,
            planner=self.planner,
            auto_arm=use_arm,
            prefast=prefast,
            real_snap=real_snap,
        )
        if self._is_stale(sgen):
            return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=dec.source)
        if not dec.ok:
            st = "error" if (dec.llm_called and ("Ollama" in dec.reply or "无法连接" in dec.reply)) else "rejected"
            return self._finish(
                ExecutionResult(ok=False, reply=dec.reply, status=st, source=dec.source, latency_ms=dec.latency_ms),
                raw, norm_text=dec.normalized.norm, input_via=input_via, plan_summary="",
            )

        preview = format_steps_reply(dec.steps, clamped=dec.clamped)
        if is_pure_query_steps(dec.steps):
            return self._finish(
                ExecutionResult(ok=True, reply=dec.reply, status="done", source=dec.source, latency_ms=dec.latency_ms, steps=dec.steps, executed_steps=len(dec.steps)),
                raw, norm_text=dec.normalized.norm, input_via=input_via, plan_summary=preview,
            )

        # 仅在新有效写指令校验通过后打断旧执行队列
        if not (len(dec.steps) == 1 and dec.steps[0].get("op") in ("stop", "disarm")):
            self.runner.cancel_all(zero_drive=not self.dry_run)

        if self.dry_run:
            with self._lock:
                stale = self._submit_gen != sgen
                if not stale:
                    self.context.record_execution(dec.steps, raw_steps=dec.raw_steps, snap=eff_snap)
            if stale:
                return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=dec.source)
            return self._finish(
                ExecutionResult(ok=True, reply=f"[预演] {preview}", status="done", source=dec.source, latency_ms=dec.latency_ms, steps=dec.steps, clamped=dec.clamped),
                raw, norm_text=dec.normalized.norm, input_via=input_via, plan_summary=preview,
            )

        if self._is_stale(sgen):
            return ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=dec.source)

        self._set_status("running", f"执行中：{preview}", text=raw, norm_text=dec.normalized.norm, input_via=input_via, plan_summary=preview, source=dec.source, latency_ms=dec.latency_ms)
        res = self.runner.execute_steps(
            dec.steps,
            clamped=dec.clamped,
            source=dec.source,
            latency_ms=dec.latency_ms,
            on_progress=lambda i, n, lbl: self._set_status(
                "running", f"执行中 [{i}/{n}] {lbl}", text=raw, norm_text=dec.normalized.norm,
                input_via=input_via, plan_summary=preview, source=dec.source, latency_ms=dec.latency_ms,
                step_progress=f"{i}/{n} {lbl}",
            ),
        )
        post_snap = self.session.snapshot() if res.ok else None
        # 过期线程严禁回写上下文
        with self._lock:
            stale = self._submit_gen != sgen
            if res.ok and not stale:
                self.context.record_execution(dec.steps, raw_steps=dec.raw_steps, snap=post_snap)
            elif not stale:
                self.context.clear()
        if stale:
            return res if not res.ok else ExecutionResult(ok=False, reply="指令已取消", status="cancelled", source=dec.source)
        return self._finish(res, raw, norm_text=dec.normalized.norm, input_via=input_via, plan_summary=preview)
