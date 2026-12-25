#!/usr/bin/env python3
"""host/desktop/voice_cli.py — 无头中文语音/文本控车 CLI（Protocol v2 + STM32 本地闭环机动）。

示例：
  python3 host/desktop/voice_cli.py --demo --auto-arm
  python3 host/desktop/voice_cli.py --demo --auto-arm --cmd "往前走两秒" --cmd "原地左转90度"
  python3 host/desktop/voice_cli.py --port /dev/ttyUSB0 --model qwen2.5:3b
  python3 host/desktop/voice_cli.py --port udp://192.168.1.50:9000 --auto-arm --mic
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Optional

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from session import CarSession  # noqa: E402
from voice.asr import ASRError, AudioGateError, LocalASR, PTTRecorder  # noqa: E402
from voice.controller import VoiceController  # noqa: E402
from voice.feedback import AudioFeedback  # noqa: E402
from voice.planner import OllamaPlanner  # noqa: E402
from voice.policy import VoiceLimits, scale_voice_limits  # noqa: E402


def _wait_telemetry(sess: CarSession, timeout_s: float = 1.5) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        snap = sess.snapshot()
        if snap.get("telemetry_rx_count", 0) > 0 and snap.get("fw_caps") is not None:
            return
        time.sleep(0.03)


def _print_state(sess: CarSession) -> None:
    snap = sess.snapshot()
    tel = snap["telemetry"]
    ag = snap.get("agent") or {}
    vis_txt = (
        f" owner={ag.get('owner','-')} vision={ag.get('vision_mode','-')} track={ag.get('track_mode','-')}"
        if snap.get("is_udp") else ""
    )
    fs_hint = " [故障锁存: 输入 :arm 清除并武装]" if tel.get("failsafe") else ""
    print(
        f"  [STATE] mode={tel['mode_name']} armed={tel['armed']} fs={tel['failsafe']} "
        f"T={tel['throttle']:+d}/S={tel['turn']:+d} yaw={tel['yaw_deg']:+.1f}° "
        f"maneuver={tel['maneuver_state_name']} "
        f"gimbal=(P{tel['gimbal_pitch_deg']}°,Y{tel['gimbal_yaw_deg']}°) sonar={tel['sonar_deg']}° "
        f"lvl={snap['level']}{vis_txt}{fs_hint}"
    )


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="TinyGo STM32 离线语音/文本控车无头 CLI (Protocol v2)")
    ap.add_argument("--demo", action="store_true", help="使用内置高保真 SimCar 离线仿真")
    ap.add_argument("--demo-car", choices=("akeman", "arcade"), default="akeman", help="仿真车型（默认 akeman）")
    ap.add_argument("--port", default="", help="实车端点：/dev/ttyUSB0、/dev/rfcomm0 或 udp://<IP>:9000")
    ap.add_argument("--baud", type=int, default=115200, help="串口波特率")
    ap.add_argument("--model", default="qwen2.5:3b", help="Ollama 模型名")
    ap.add_argument("--ollama-url", default="http://127.0.0.1:11434", help="Ollama 地址")
    ap.add_argument("--timeout", type=float, default=15.0, help="Ollama 请求超时秒数")
    ap.add_argument("--auto-arm", action="store_true", help="未武装时自动 Offboard+Arm")
    ap.add_argument("--mic", action="store_true", help="启用本地 CPU 麦克风 PTT")
    ap.add_argument("--asr-model-dir", default="", help="SenseVoice 模型目录")
    ap.add_argument("--max-throttle", type=int, default=None, help="按比例收紧前进/倒车油门上限")
    ap.add_argument("--dry-run", action="store_true", help="预演模式（不下发控制帧）")
    ap.add_argument("--no-beep", action="store_true", help="关闭语音提示音")
    ap.add_argument("--tts", action="store_true", help="开启离线 TTS 播报")
    ap.add_argument("--no-warmup", action="store_true", help="跳过启动预热")
    ap.add_argument("--cmd", action="append", default=[], help="非交互顺序执行指定文本指令")
    return ap


def _record_and_transcribe(recorder: PTTRecorder, asr: LocalASR, feedback: Optional[AudioFeedback] = None) -> Optional[str]:
    try:
        backend = recorder.start()
    except ASRError as exc:
        if feedback is not None:
            feedback.beep("reject")
        print(f"  [ASR ERR] {exc}")
        return None
    if feedback is not None:
        feedback.beep("rec_start")
    print(f"  [REC/{backend}] 录音中（最长 {recorder.max_duration_s:g}s），按回车结束说话…")
    try:
        input()
    except (EOFError, KeyboardInterrupt):
        recorder.abort()
        print()
        return None
    try:
        pcm = recorder.stop()
    except ASRError as exc:
        if feedback is not None:
            feedback.beep("reject")
        print(f"  [ASR ERR] {exc}")
        return None
    if feedback is not None:
        feedback.beep("rec_stop")
    if not pcm:
        msg = "录音过短，请按住说完再松开"
        if feedback is not None:
            feedback.beep("reject")
            feedback.speak(msg)
        print(f"  [GATE 0ms] {msg}")
        return None
    t0 = time.monotonic()
    try:
        text = asr.transcribe_pcm16(pcm, sample_rate=recorder.sample_rate)
    except (AudioGateError, ASRError) as exc:
        if feedback is not None:
            feedback.beep("reject")
            feedback.speak(str(exc))
        print(f"  [ASR] {exc}")
        return None
    print(f"  [ASR {(time.monotonic() - t0) * 1000.0:.0f}ms] {text}")
    return text or None


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not args.demo and not args.port and not args.dry_run:
        print("错误：请指定 --demo、--port <端点> 或 --dry-run", file=sys.stderr)
        return 2

    try:
        limits = scale_voice_limits(args.max_throttle, base=VoiceLimits())
    except ValueError as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 2

    sess = CarSession()
    if args.demo:
        sess.connect(f"demo://{args.demo_car}", args.baud)
        _wait_telemetry(sess)
    elif args.port:
        sess.connect(args.port, args.baud)
        _wait_telemetry(sess, timeout_s=2.0)

    planner = OllamaPlanner(model=args.model, base_url=args.ollama_url, timeout_s=args.timeout)
    recorder = PTTRecorder() if args.mic else None
    asr = LocalASR(model_dir=args.asr_model_dir or None) if args.mic else None
    ctrl = VoiceController(
        sess,
        planner,
        limits=limits,
        auto_arm=args.auto_arm,
        dry_run=args.dry_run,
        asr=asr,
        recorder=recorder,
        asr_model_dir=args.asr_model_dir or None,
        beep_enabled=not args.no_beep,
        tts_enabled=args.tts,
    )

    try:
        if not args.no_warmup:
            ctrl.start_warmup()
        if args.cmd:
            rc = 0
            for raw in args.cmd:
                t0 = time.monotonic()
                res = ctrl.execute_text(raw)
                wall_ms = (time.monotonic() - t0) * 1000.0
                print(
                    f">>> {raw}\n"
                    f"  [{'OK' if res.ok else res.status.upper()}] ({res.source} llm={res.latency_ms:.0f}ms total={wall_ms:.0f}ms) "
                    f"{res.reply} | steps={res.steps}"
                )
                if not args.dry_run and sess.connected:
                    time.sleep(0.15)
                    _print_state(sess)
                if res.status == "error":
                    rc = 1
            return rc

        print(f"TinyGo 语音控车 CLI 已就绪 | endpoint={sess.port or 'offline'} auto_arm={args.auto_arm}")
        print("输入中文指令回车执行；:state 查看状态，:arm 手动武装，:quit 退出（执行中 Ctrl+C 仅中止当前步）。")
        prompt = "car[mic]> " if args.mic else "car> "
        while True:
            try:
                line = input(prompt).strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                if recorder is not None and asr is not None:
                    spoken = _record_and_transcribe(recorder, asr, feedback=ctrl.feedback)
                    if not spoken:
                        continue
                    line = spoken
                else:
                    continue
            if line in (":q", ":quit", "exit"):
                break
            if line == ":state":
                _print_state(sess)
                continue
            if line == ":arm":
                if args.dry_run:
                    print("  [DRY-RUN] 预演模式禁止武装")
                    continue
                print(f"  [ARM] {'OK' if sess.enter_link_and_arm() else 'FAILED'}")
                time.sleep(0.12)
                _print_state(sess)
                continue
            try:
                res = ctrl.execute_text(line)
            except KeyboardInterrupt:
                ctrl.cancel_all(reason="Ctrl+C 已中止当前步骤")
                print("\n  [CANCELLED] Ctrl+C 已中止当前步骤（空闲时再按 Ctrl+C 退出）")
                continue
            print(f"  [{'OK' if res.ok else res.status.upper()}] ({res.source} {res.latency_ms:.0f}ms) {res.reply}")
            if not args.dry_run and sess.connected:
                time.sleep(0.12)
                _print_state(sess)
    finally:
        if recorder is not None:
            recorder.abort()
        ctrl.cancel_all()
        ctrl.feedback.close()
        sess.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
