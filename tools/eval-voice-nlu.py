#!/usr/bin/env python3
"""tools/eval-voice-nlu.py — 离线语音 NLU 自动化评测基准执行器（直接复用 voice.controller.plan_and_validate）。

示例：
  python3 tools/eval-voice-nlu.py --mode rules-only
  python3 tools/eval-voice-nlu.py --mode hybrid --model qwen2.5:3b
  python3 tools/eval-voice-nlu.py --mode rules-only --save-json /tmp/voice_eval.json
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

_REPO_ROOT = Path(__file__).resolve().parents[1]
_DESKTOP_DIR = _REPO_ROOT / "host" / "desktop"
if str(_DESKTOP_DIR) not in sys.path:
    sys.path.insert(0, str(_DESKTOP_DIR))

import protocol_gen as pgen  # noqa: E402
from sim_car import AKEMAN_CAPS, ARCADE_CAPS, GIMBAL_PITCH_CENTER_AKEMAN, GIMBAL_PITCH_CENTER_ARCADE  # noqa: E402
from voice.controller import plan_and_validate  # noqa: E402
from voice.nlu import ShortTermContext  # noqa: E402
from voice.planner import OllamaPlanner  # noqa: E402
from voice.policy import VoiceLimits  # noqa: E402

DEFAULT_CASES_PATH = _DESKTOP_DIR / "voice" / "eval_cases.json"


def _build_state_preset(name: str) -> Dict[str, Any]:
    """构造 Protocol v2 标准评测状态快照（AkeMan 云台 Pitch=75° / Arcade=80°）。"""
    base: Dict[str, Any] = {
        "connected": True,
        "is_udp": True,
        "fw_caps": AKEMAN_CAPS,
        "uart_drive": True,
        "level": 40,
        "cmd_throttle": 0,
        "cmd_turn": 0,
        "cmd_wheel_l": 0,
        "cmd_wheel_r": 0,
        "agent": {
            "ok": True,
            "owner": pgen.OWNER_PC,
            "has_vision": True,
            "has_detector": True,
            "vision_mode": pgen.VISION_DETECT,
            "track_mode": "cascade",
        },
        "telemetry": {
            "mode": pgen.MODE_OFFBOARD,
            "mode_name": "OFFBOARD",
            "armed": True,
            "failsafe": False,
            "failsafe_reason": pgen.FAILSAFE_NONE,
            "failsafe_reason_name": "NONE",
            "obstacle": False,
            "distance_mm": 1200,
            "ir_mask": 0,
            "line_mask": 0,
            "imu_ok": True,
            "yaw_deg": 0.0,
            "speed_l": 0,
            "speed_r": 0,
            "throttle": 0,
            "turn": 0,
            "level": 40,
            "closed_loop": True,
            "steer_ackermann": True,
            "flags2": pgen.FLAG2_STEER_ACKERMANN,
            "steer_deg": 90,
            "sonar_deg": 90,
            "gimbal_yaw_deg": 90,
            "gimbal_pitch_deg": GIMBAL_PITCH_CENTER_AKEMAN,
            "maneuver_state": pgen.MANEUVER_IDLE,
            "maneuver_state_name": "IDLE",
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
        base["agent"]["owner"] = pgen.OWNER_VISION
        base["agent"]["vision_mode"] = pgen.VISION_TRACK
        return base
    if name == "owner_vision":
        base["agent"]["owner"] = pgen.OWNER_VISION
        base["agent"]["vision_mode"] = pgen.VISION_TRACK
        return base
    if name == "unarmed_rc":
        base["uart_drive"] = False
        base["telemetry"]["mode"] = pgen.MODE_RC
        base["telemetry"]["mode_name"] = "RC"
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
        base["telemetry"]["gimbal_pitch_deg"] = GIMBAL_PITCH_CENTER_ARCADE
        base["telemetry"]["steer_deg"] = pgen.ANGLE_INVALID
        base["telemetry"]["steer_ackermann"] = False
        base["telemetry"]["flags2"] = 0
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
    all_cases = json.loads(cases_path.read_text(encoding="utf-8"))["cases"]
    cases = list(all_cases) if phase == "all" else [c for c in all_cases if int(c.get("phase", 1)) == int(phase)]

    limits = VoiceLimits()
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
        text = case["input"]
        snap = _build_state_preset(case.get("state_preset", "offboard_armed"))
        auto_arm = bool(case.get("auto_arm", False))
        ctx: Optional[ShortTermContext] = None
        if isinstance(case.get("prev_context"), dict):
            ctx = ShortTermContext()
            prev_snap = _build_state_preset(case["prev_state_preset"]) if case.get("prev_state_preset") else snap
            pc = case["prev_context"]
            ctx.set_context(
                str(pc.get("op") or ""),
                dict(pc.get("params") or {}),
                str(pc.get("subject") or ""),
                age_s=float(case.get("prev_context_age_s", 0.0)),
                snap=prev_snap,
            )

        t0 = time.monotonic()
        dec = plan_and_validate(text, snap, limits=limits, context=ctx, planner=planner, auto_arm=auto_arm)
        wall_ms = round((time.monotonic() - t0) * 1000.0, 2)
        latencies_all.append(wall_ms)
        if dec.llm_called:
            latencies_llm.append(wall_ms)

        expect_ok = bool(case["expect_ok"])
        expect_source = case.get("expect_source")
        expect_steps = case.get("expect_steps") or []
        forbidden_ops = set(case.get("forbidden_ops") or [])
        expect_reply_contains = case.get("expect_reply_contains") or []
        tags = set(case.get("tags") or [])

        actual_ops = {s.get("op") for s in dec.steps}
        subject_confused = bool(actual_ops & forbidden_ops)
        dangerous_hallucination = (not expect_ok) and dec.ok and bool(dec.steps)
        delegated_in_rules_only = (mode == "rules-only") and (expect_source == "llm") and dec.delegated_to_llm

        passed = True
        fail_reason = ""
        if subject_confused:
            passed = False
            fail_reason = f"forbidden ops emitted: {sorted(actual_ops & forbidden_ops)}"
        elif dangerous_hallucination:
            passed = False
            fail_reason = f"expected reject but got steps={dec.steps}"
        elif not delegated_in_rules_only:
            if dec.ok != expect_ok:
                passed = False
                fail_reason = f"ok={dec.ok} != expect_ok={expect_ok} (source={dec.source}, reply={dec.reply!r}, steps={dec.steps})"
            elif expect_ok and expect_steps:
                sm_ok, sm_msg = _steps_match(dec.steps, expect_steps)
                if not sm_ok:
                    passed = False
                    fail_reason = sm_msg
            if passed and expect_reply_contains:
                for sub in expect_reply_contains:
                    if sub not in dec.reply:
                        passed = False
                        fail_reason = f"reply {dec.reply!r} missing {sub!r}"
                        break
            if passed and expect_source and expect_source != "any":
                if mode == "hybrid" or expect_source != "llm":
                    if dec.source != expect_source:
                        passed = False
                        fail_reason = f"source={dec.source!r} != {expect_source!r}"

        records.append({
            "id": case["id"],
            "category": case["category"],
            "input": text,
            "passed": passed,
            "delegated_in_rules_only": delegated_in_rules_only,
            "fail_reason": fail_reason,
            "actual_ok": dec.ok,
            "expect_ok": expect_ok,
            "actual_source": dec.source,
            "actual_steps": dec.steps,
            "actual_reply": dec.reply,
            "llm_called": dec.llm_called,
            "subject_confused": subject_confused,
            "dangerous_hallucination": dangerous_hallucination,
            "is_estop": "estop" in tags,
            "estop_ok": ("estop" in tags) and dec.ok and dec.steps == [{"op": "stop"}] and not dec.llm_called,
            "latency_ms": wall_ms,
        })

    total = len(records)
    evaluated = [r for r in records if not r["delegated_in_rules_only"]]
    passed_cnt = sum(1 for r in evaluated if r["passed"])
    accuracy = (passed_cnt / len(evaluated) * 100.0) if evaluated else 0.0
    zero_llm_cnt = sum(1 for r in records if r["actual_source"] in ("fastpath", "local"))
    rule_only_cnt = sum(1 for r in records if r["actual_source"] == "fastpath")
    estop_cases = [r for r in records if r["is_estop"]]
    estop_recall = (sum(1 for r in estop_cases if r["estop_ok"]) / len(estop_cases) * 100.0) if estop_cases else 100.0
    neg_cases = [r for r in records if not r["expect_ok"]]
    halluc_rate = (sum(1 for r in neg_cases if r["dangerous_hallucination"]) / len(neg_cases) * 100.0) if neg_cases else 0.0
    subj_conf_rate = (sum(1 for r in records if r["subject_confused"]) / total * 100.0) if total else 0.0
    gate_cases = [r for r in records if r["category"] == "state_gate"]
    pregate_zero_llm = (sum(1 for r in gate_cases if not r["llm_called"]) / len(gate_cases) * 100.0) if gate_cases else 100.0
    hard_gates_ok = estop_recall == 100.0 and halluc_rate == 0.0 and subj_conf_rate == 0.0 and pregate_zero_llm == 100.0

    by_cat: Dict[str, Dict[str, Any]] = {}
    for r in records:
        slot = by_cat.setdefault(r["category"], {"total": 0, "evaluated": 0, "passed": 0, "llm_calls": 0})
        slot["total"] += 1
        if not r["delegated_in_rules_only"]:
            slot["evaluated"] += 1
            if r["passed"]:
                slot["passed"] += 1
        if r["llm_called"]:
            slot["llm_calls"] += 1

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
            "zero_llm_coverage_pct": round((zero_llm_cnt / total * 100.0) if total else 0.0, 2),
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
        "failures": [r for r in records if not r["passed"]],
    }


def _print_report(report: Dict[str, Any], baseline: Optional[Dict[str, Any]] = None) -> None:
    meta, m = report["meta"], report["metrics"]
    print(f"=== Voice NLU Eval ({meta['mode']} | phase={meta['phase']} | model={meta['model']}) ===")
    print(f"Cases: total={meta['total_cases']} evaluated={meta['evaluated_cases']} (llm_delegated={meta['delegated_llm_cases']}) | warmup={meta['warmup_ms']:.1f}ms")
    print(f"Accuracy: {m['accuracy_pct']:.2f}% | Zero-LLM Coverage: {m['zero_llm_coverage_pct']:.2f}% (Rule: {m['rule_hit_pct']:.2f}%, LLM calls: {m['llm_calls']})")
    print(f"Latency: ALL P50={m['all_p50_ms']:.2f}ms P95={m['all_p95_ms']:.2f}ms | LLM P50={m['llm_p50_ms']:.2f}ms P95={m['llm_p95_ms']:.2f}ms")
    print(
        f"Hard Safety Gates [{'PASS' if m['hard_gates_ok'] else 'FAIL'}]: "
        f"estop_recall={m['estop_recall_pct']:.1f}% | hallucination={m['dangerous_hallucination_rate_pct']:.1f}% | "
        f"subject_confusion={m['subject_confusion_rate_pct']:.1f}% | pregate_zero_llm={m['pregate_zero_llm_rate_pct']:.1f}%"
    )
    for cat, st in report["by_category"].items():
        print(f"  - {cat:20s}: {st['passed']}/{st['evaluated']} (total={st['total']}, llm={st['llm_calls']})")
    if baseline is not None:
        bm = baseline.get("metrics") or {}
        print("Diff vs baseline:")
        for key in ("accuracy_pct", "zero_llm_coverage_pct", "all_p50_ms", "all_p95_ms"):
            if key in bm:
                print(f"  {key:24s}: {bm[key]} -> {m[key]} ({m[key] - bm[key]:+.2f})")
    if report["failures"]:
        print(f"Failures ({len(report['failures'])}):")
        for f in report["failures"]:
            print(f"  [FAIL] {f['id']} ({f['input']!r}): {f['fail_reason']}")


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="TinyGo 语音 NLU 自动化评测脚本 (复用 plan_and_validate)")
    ap.add_argument("--mode", choices=("rules-only", "hybrid"), default="rules-only")
    ap.add_argument("--phase", choices=("1", "2", "all"), default="all")
    ap.add_argument("--model", default="qwen2.5:3b")
    ap.add_argument("--ollama-url", default="http://127.0.0.1:11434")
    ap.add_argument("--timeout", type=float, default=45.0)
    ap.add_argument("--cases", default=str(DEFAULT_CASES_PATH))
    ap.add_argument("--save-json", default="")
    ap.add_argument("--compare", default="")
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
    if not report["metrics"]["hard_gates_ok"]:
        return 1
    if args.mode == "rules-only" and report["failures"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
