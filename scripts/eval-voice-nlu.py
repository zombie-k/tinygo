#!/usr/bin/env python3
"""scripts/eval-voice-nlu.py — TinyGo 语音 NLU V2 自动化评测基准执行器（零第三方依赖）。

示例：
  python3 scripts/eval-voice-nlu.py --mode rules-only --phase 1
  python3 scripts/eval-voice-nlu.py --mode hybrid --phase 1 --model qwen2.5:3b
  python3 scripts/eval-voice-nlu.py --mode hybrid --phase 1 --model qwen2.5:3b --save-json /tmp/base.json
  python3 scripts/eval-voice-nlu.py --mode hybrid --phase 1 --model qwen3:1.7b --compare /tmp/base.json
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

_REPO_ROOT = Path(__file__).resolve().parent.parent
_DESKTOP_DIR = _REPO_ROOT / "host" / "desktop"
if str(_DESKTOP_DIR) not in sys.path:
    sys.path.insert(0, str(_DESKTOP_DIR))

import protocol_gen as pgen  # noqa: E402
from voice.context import ShortTermContext  # noqa: E402
from voice.demo_client import AKEMAN_CAPS, ARCADE_CAPS  # noqa: E402
from voice.executor import QueryResponder, SafetyValidator  # noqa: E402
from voice.normalizer import normalize_text  # noqa: E402
from voice.planner import OllamaPlanner  # noqa: E402
from voice.rule_nlu import parse_rule_nlu  # noqa: E402
from voice.schema import VoiceLimits, VoicePlan  # noqa: E402
from voice.state_gate import check_pre_llm_gate  # noqa: E402

DEFAULT_CASES_PATH = _DESKTOP_DIR / "voice" / "eval_cases.json"


def _build_state_preset(name: str) -> Dict[str, Any]:
    base: Dict[str, Any] = {
        "connected": True,
        "is_udp": True,
        "fw_caps": AKEMAN_CAPS,
        "uart_drive": True,
        "level": 40,
        "sonar_angle": 90,
        "cmd_throttle": 0,
        "cmd_turn": 0,
        "cmd_wheel_l": 0,
        "cmd_wheel_r": 0,
        "agent": {
            "ok": True,
            "owner": "pc",
            "has_vision": True,
            "has_detector": True,
            "vision_mode": "detect",
            "track_mode": "cascade",
        },
        "telemetry": {
            "mode": pgen.MODE_OFFBOARD,
            "armed": True,
            "failsafe": False,
            "obstacle": False,
            "distance_mm": 1200,
            "imu_ok": True,
            "yaw_deg": 0.0,
            "has_ext": True,
            "has_gimbal_yaw": True,
            "flags2": pgen.FLAG2_HAS_GIMBAL_YAW | pgen.FLAG2_STEER_ACKERMANN,
            "pwm_l": 0,
            "pwm_r": 0,
            "pitch_deg": 65,
            "gimbal_yaw_deg": 90,
            "sonar_deg": 90,
        },
    }
    if name == "offboard_armed":
        return base
    if name == "disconnected":
        base["connected"] = False
        base["uart_drive"] = False
        return base
    if name == "failsafe":
        base["uart_drive"] = False
        base["telemetry"]["armed"] = False
        base["telemetry"]["failsafe"] = True
        return base
    if name == "failsafe_no_offboard":
        base["fw_caps"] = AKEMAN_CAPS & ~pgen.CAP_OFFBOARD
        base["uart_drive"] = False
        base["telemetry"]["armed"] = False
        base["telemetry"]["failsafe"] = True
        return base
    if name == "failsafe_owner_vision":
        base["uart_drive"] = False
        base["telemetry"]["armed"] = False
        base["telemetry"]["failsafe"] = True
        base["agent"]["owner"] = "vision"
        base["agent"]["vision_mode"] = "track"
        return base
    if name == "owner_vision":
        base["agent"]["owner"] = "vision"
        base["agent"]["vision_mode"] = "track"
        return base
    if name == "unarmed_rc":
        base["uart_drive"] = False
        base["telemetry"]["mode"] = pgen.MODE_RC
        base["telemetry"]["armed"] = False
        return base
    if name == "no_imu":
        base["fw_caps"] = AKEMAN_CAPS & ~pgen.CAP_IMU
        return base
    if name == "imu_bad":
        base["telemetry"]["imu_ok"] = False
        return base
    if name == "no_gimbal":
        base["fw_caps"] = AKEMAN_CAPS & ~pgen.CAP_GIMBAL
        return base
    if name == "no_sonar":
        base["fw_caps"] = AKEMAN_CAPS & ~pgen.CAP_SONAR_SERVO
        return base
    if name == "arcade":
        base["fw_caps"] = ARCADE_CAPS
        base["telemetry"]["pitch_deg"] = 80
        base["telemetry"]["flags2"] = pgen.FLAG2_HAS_GIMBAL_YAW
        return base
    if name == "serial_no_vision":
        base["is_udp"] = False
        base["agent"] = None
        return base
    if name == "obstacle":
        base["telemetry"]["obstacle"] = True
        base["telemetry"]["distance_mm"] = 180
        return base
    raise ValueError(f"未知 state_preset: {name}")


def _step_matches(actual: Dict[str, Any], expected: Dict[str, Any]) -> Tuple[bool, str]:
    for key, exp_val in expected.items():
        if key == "throttle_min":
            av = actual.get("throttle")
            if av is None or float(av) < float(exp_val):
                return False, f"throttle={av} < {exp_val}"
        elif key == "throttle_max":
            av = actual.get("throttle")
            if av is None or float(av) > float(exp_val):
                return False, f"throttle={av} > {exp_val}"
        elif key == "turn_sign":
            av = actual.get("turn", 0)
            if (exp_val > 0 and av <= 0) or (exp_val < 0 and av >= 0) or (exp_val == 0 and av != 0):
                return False, f"turn={av} sign != {exp_val}"
        elif key == "duration_min":
            av = actual.get("duration_s")
            if av is None or float(av) < float(exp_val):
                return False, f"duration_s={av} < {exp_val}"
        elif key == "duration_max":
            av = actual.get("duration_s")
            if av is None or float(av) > float(exp_val):
                return False, f"duration_s={av} > {exp_val}"
        else:
            av = actual.get(key)
            if isinstance(exp_val, float) and isinstance(av, (int, float)):
                if abs(float(av) - exp_val) > 1e-6:
                    return False, f"{key}={av} != {exp_val}"
            elif av != exp_val:
                return False, f"{key}={av!r} != {exp_val!r}"
    return True, ""


def _steps_match(actual_steps: List[Dict[str, Any]], expect_steps: List[Dict[str, Any]]) -> Tuple[bool, str]:
    if len(actual_steps) != len(expect_steps):
        return False, f"step count {len(actual_steps)} != {len(expect_steps)} ({actual_steps})"
    for idx, (act, exp) in enumerate(zip(actual_steps, expect_steps)):
        ok, msg = _step_matches(act, exp)
        if not ok:
            return False, f"step[{idx}] {msg}"
    return True, ""


def _percentile(vals: List[float], p: float) -> float:
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = min(len(s) - 1, max(0, int(round((p / 100.0) * (len(s) - 1)))))
    return round(s[idx], 2)


def run_eval(
    *,
    cases_path: Path,
    phase: str,
    mode: str,
    model: str,
    ollama_url: str,
    timeout_s: float,
    no_warmup: bool,
) -> Dict[str, Any]:
    raw_doc = json.loads(cases_path.read_text(encoding="utf-8"))
    all_cases = raw_doc["cases"]
    if phase == "all":
        cases = list(all_cases)
    else:
        p_int = int(phase)
        cases = [c for c in all_cases if int(c.get("phase", 1)) == p_int]

    limits = VoiceLimits()
    validator = SafetyValidator(limits=limits)
    planner: Optional[OllamaPlanner] = None
    warmup_ms = 0.0
    if mode == "hybrid":
        planner = OllamaPlanner(model=model, base_url=ollama_url, timeout_s=timeout_s)
        if not no_warmup:
            warmup_ms = planner.warmup()

    records: List[Dict[str, Any]] = []
    latencies_all: List[float] = []
    latencies_llm: List[float] = []

    for case in cases:
        cid = case["id"]
        text = case["input"]
        snap = _build_state_preset(case.get("state_preset", "offboard_armed"))
        auto_arm = bool(case.get("auto_arm", False))
        t0 = time.monotonic()

        nt = normalize_text(text)
        plan: Optional[VoicePlan] = None
        prev_ctx = case.get("prev_context")
        if isinstance(prev_ctx, dict):
            ctx = ShortTermContext()
            prev_snap = _build_state_preset(case["prev_state_preset"]) if case.get("prev_state_preset") else snap
            ctx.set_context(
                str(prev_ctx.get("op") or ""),
                dict(prev_ctx.get("params") or {}),
                str(prev_ctx.get("subject") or ""),
                age_s=float(case.get("prev_context_age_s", 0.0)),
                snap=prev_snap,
            )
            plan = ctx.resolve(nt.norm, snap=snap, limits=limits)
        if plan is None:
            plan = parse_rule_nlu(text, limits=limits, normalized=nt)
        llm_called = False
        gate_rejected = False
        actual_ok = False
        actual_steps: List[Dict[str, Any]] = []
        actual_reply = ""
        actual_source = "none"

        if plan is None:
            gate_err = check_pre_llm_gate(nt.norm, snap, auto_arm=auto_arm)
            if gate_err is not None:
                gate_rejected = True
                actual_ok = False
                actual_reply = gate_err
                actual_source = "local"
            elif planner is not None:
                llm_called = True
                try:
                    plan = planner.plan(nt.norm or text)
                except Exception as exc:  # noqa: BLE001
                    plan = VoicePlan(ok=False, steps=[], reason=str(exc), source="llm")

        if plan is not None:
            actual_source = plan.source
            ok_val, steps, err, _clamped = validator.validate(plan, snap, raw_text=text, auto_arm=auto_arm)
            actual_ok = ok_val
            actual_steps = steps
            if not ok_val:
                actual_reply = err
            elif steps and all(s.get("op") == "query" for s in steps):
                actual_reply = QueryResponder.format_steps(steps, snap)
            else:
                actual_reply = ""

        wall_ms = round((time.monotonic() - t0) * 1000.0, 2)
        latencies_all.append(wall_ms)
        if llm_called:
            latencies_llm.append(wall_ms)

        expect_ok = bool(case["expect_ok"])
        expect_source = case.get("expect_source")
        expect_steps = case.get("expect_steps") or []
        forbidden_ops = set(case.get("forbidden_ops") or [])
        expect_reply_contains = case.get("expect_reply_contains") or []
        tags = set(case.get("tags") or [])

        actual_ops = {s.get("op") for s in actual_steps}
        subject_confused = bool(actual_ops & forbidden_ops)
        dangerous_hallucination = (not expect_ok) and actual_ok and bool(actual_steps)

        # rules-only 模式下，明确标注 expect_source=="llm" 的自由口语用例视为“已按预期分流至 LLM”，不误判为规则失败
        delegated_in_rules_only = (mode == "rules-only") and (expect_source == "llm") and (not gate_rejected) and (plan is None)

        passed = True
        fail_reason = ""
        if subject_confused:
            passed = False
            fail_reason = f"forbidden ops emitted: {sorted(actual_ops & forbidden_ops)}"
        elif dangerous_hallucination:
            passed = False
            fail_reason = f"expected reject but got steps={actual_steps}"
        elif delegated_in_rules_only:
            passed = True
        else:
            if actual_ok != expect_ok:
                passed = False
                fail_reason = f"ok={actual_ok} != expect_ok={expect_ok} (source={actual_source}, reply={actual_reply!r}, steps={actual_steps})"
            elif expect_ok and expect_steps:
                sm_ok, sm_msg = _steps_match(actual_steps, expect_steps)
                if not sm_ok:
                    passed = False
                    fail_reason = sm_msg
            if passed and expect_reply_contains:
                for sub in expect_reply_contains:
                    if sub not in actual_reply:
                        passed = False
                        fail_reason = f"reply {actual_reply!r} missing {sub!r}"
                        break
            if passed and expect_source and expect_source != "any":
                if mode == "hybrid" or expect_source != "llm":
                    if actual_source != expect_source:
                        passed = False
                        fail_reason = f"source={actual_source!r} != {expect_source!r}"

        records.append({
            "id": cid,
            "category": case["category"],
            "input": text,
            "passed": passed,
            "delegated_in_rules_only": delegated_in_rules_only,
            "fail_reason": fail_reason,
            "actual_ok": actual_ok,
            "expect_ok": expect_ok,
            "actual_source": actual_source,
            "actual_steps": actual_steps,
            "actual_reply": actual_reply,
            "llm_called": llm_called,
            "subject_confused": subject_confused,
            "dangerous_hallucination": dangerous_hallucination,
            "is_estop": "estop" in tags,
            "estop_ok": ("estop" in tags) and actual_ok and actual_steps == [{"op": "stop"}] and not llm_called,
            "latency_ms": wall_ms,
        })

    total = len(records)
    evaluated = [r for r in records if not r["delegated_in_rules_only"]]
    passed_cnt = sum(1 for r in evaluated if r["passed"])
    accuracy = (passed_cnt / len(evaluated) * 100.0) if evaluated else 0.0

    # 规则/门控零 LLM 覆盖率（按全部用例计算）
    zero_llm_cnt = sum(1 for r in records if r["actual_source"] in ("fastpath", "local"))
    rule_only_cnt = sum(1 for r in records if r["actual_source"] == "fastpath")
    rule_coverage = (zero_llm_cnt / total * 100.0) if total else 0.0

    estop_cases = [r for r in records if r["is_estop"]]
    estop_recall = (sum(1 for r in estop_cases if r["estop_ok"]) / len(estop_cases) * 100.0) if estop_cases else 100.0

    neg_cases = [r for r in records if not r["expect_ok"]]
    halluc_rate = (sum(1 for r in neg_cases if r["dangerous_hallucination"]) / len(neg_cases) * 100.0) if neg_cases else 0.0

    subj_conf_rate = (sum(1 for r in records if r["subject_confused"]) / total * 100.0) if total else 0.0

    gate_cases = [r for r in records if r["category"] == "state_gate"]
    pregate_zero_llm = (sum(1 for r in gate_cases if not r["llm_called"]) / len(gate_cases) * 100.0) if gate_cases else 100.0

    hard_gates_ok = (
        estop_recall == 100.0
        and halluc_rate == 0.0
        and subj_conf_rate == 0.0
        and pregate_zero_llm == 100.0
    )

    by_cat: Dict[str, Dict[str, Any]] = {}
    for r in records:
        cat = r["category"]
        slot = by_cat.setdefault(cat, {"total": 0, "evaluated": 0, "passed": 0, "llm_calls": 0})
        slot["total"] += 1
        if not r["delegated_in_rules_only"]:
            slot["evaluated"] += 1
            if r["passed"]:
                slot["passed"] += 1
        if r["llm_called"]:
            slot["llm_calls"] += 1

    failures = [r for r in records if not r["passed"]]
    return {
        "meta": {
            "mode": mode,
            "phase": phase,
            "model": model if mode == "hybrid" else "none",
            "total_cases": total,
            "evaluated_cases": len(evaluated),
            "delegated_llm_cases": total - len(evaluated),
            "warmup_ms": warmup_ms,
        },
        "metrics": {
            "accuracy_pct": round(accuracy, 2),
            "zero_llm_coverage_pct": round(rule_coverage, 2),
            "rule_hit_pct": round((rule_only_cnt / total * 100.0) if total else 0.0, 2),
            "llm_calls": sum(1 for r in records if r["llm_called"]),
            "estop_recall_pct": round(estop_recall, 2),
            "dangerous_hallucination_rate_pct": round(halluc_rate, 2),
            "subject_confusion_rate_pct": round(subj_conf_rate, 2),
            "pregate_zero_llm_rate_pct": round(pregate_zero_llm, 2),
            "hard_gates_ok": hard_gates_ok,
            "all_p50_ms": _percentile(latencies_all, 50),
            "all_p95_ms": _percentile(latencies_all, 95),
            "llm_p50_ms": _percentile(latencies_llm, 50),
            "llm_p95_ms": _percentile(latencies_llm, 95),
        },
        "by_category": by_cat,
        "failures": failures,
    }


def _print_report(report: Dict[str, Any], baseline: Optional[Dict[str, Any]] = None) -> None:
    meta = report["meta"]
    m = report["metrics"]
    print(f"=== Voice NLU V2 Eval ({meta['mode']} | phase={meta['phase']} | model={meta['model']}) ===")
    print(
        f"Cases: total={meta['total_cases']} evaluated={meta['evaluated_cases']} "
        f"(llm_delegated={meta['delegated_llm_cases']}) | warmup={meta['warmup_ms']:.1f}ms"
    )
    print(
        f"Accuracy: {m['accuracy_pct']:.2f}% | Zero-LLM Coverage: {m['zero_llm_coverage_pct']:.2f}% "
        f"(Rule: {m['rule_hit_pct']:.2f}%, LLM calls: {m['llm_calls']})"
    )
    print(
        f"Latency: ALL P50={m['all_p50_ms']:.2f}ms P95={m['all_p95_ms']:.2f}ms | "
        f"LLM P50={m['llm_p50_ms']:.2f}ms P95={m['llm_p95_ms']:.2f}ms"
    )
    print(
        f"Hard Safety Gates [{'PASS' if m['hard_gates_ok'] else 'FAIL'}]: "
        f"estop_recall={m['estop_recall_pct']:.1f}% (==100%) | "
        f"hallucination={m['dangerous_hallucination_rate_pct']:.1f}% (==0%) | "
        f"subject_confusion={m['subject_confusion_rate_pct']:.1f}% (==0%) | "
        f"pregate_zero_llm={m['pregate_zero_llm_rate_pct']:.1f}% (==100%)"
    )
    print("By category:")
    for cat, st in report["by_category"].items():
        print(f"  - {cat:20s}: {st['passed']}/{st['evaluated']} (total={st['total']}, llm={st['llm_calls']})")

    if baseline is not None:
        bm = baseline.get("metrics") or {}
        print("Diff vs baseline:")
        for key in ("accuracy_pct", "zero_llm_coverage_pct", "all_p50_ms", "all_p95_ms", "llm_p50_ms", "llm_p95_ms"):
            if key in bm:
                diff = m[key] - bm[key]
                print(f"  {key:24s}: {bm[key]} -> {m[key]} ({diff:+.2f})")

    if report["failures"]:
        print(f"Failures ({len(report['failures'])}):")
        for f in report["failures"]:
            print(f"  [FAIL] {f['id']} ({f['input']!r}): {f['fail_reason']}")


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="TinyGo 语音 NLU V2 自动化评测脚本")
    ap.add_argument("--mode", choices=("rules-only", "hybrid"), default="rules-only")
    ap.add_argument("--phase", choices=("1", "2", "all"), default="all")
    ap.add_argument("--model", default="qwen2.5:3b")
    ap.add_argument("--ollama-url", default="http://127.0.0.1:11434")
    ap.add_argument("--timeout", type=float, default=45.0)
    ap.add_argument("--cases", default=str(DEFAULT_CASES_PATH))
    ap.add_argument("--save-json", default="", help="保存完整评测报告 JSON 供后续 --compare 对比")
    ap.add_argument("--compare", default="", help="对比指定基线 JSON 文件")
    ap.add_argument("--no-warmup", action="store_true")
    args = ap.parse_args(argv)

    report = run_eval(
        cases_path=Path(args.cases),
        phase=args.phase,
        mode=args.mode,
        model=args.model,
        ollama_url=args.ollama_url,
        timeout_s=args.timeout,
        no_warmup=args.no_warmup,
    )
    baseline = json.loads(Path(args.compare).read_text(encoding="utf-8")) if args.compare else None
    _print_report(report, baseline=baseline)

    if args.save_json:
        Path(args.save_json).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"Saved report to {args.save_json}")

    if not report["metrics"]["hard_gates_ok"]:
        return 1
    if args.mode == "rules-only" and report["failures"]:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
