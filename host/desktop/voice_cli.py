#!/usr/bin/env python3
"""host/desktop/voice_cli.py — 无头中文语音/文本 + Ollama 控车 CLI（支持 --demo 离线仿真与实车）。

示例：
  python3 host/desktop/voice_cli.py --demo --auto-arm
  python3 host/desktop/voice_cli.py --demo --auto-arm --cmd "往前走两秒" --cmd "云台抬头20度再左转30度"
  python3 host/desktop/voice_cli.py --port /dev/ttyUSB0 --model qwen2.5:3b
  python3 host/desktop/voice_cli.py --port udp://192.168.1.50:9000 --auto-arm
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from ground_station import GroundStation  # noqa: E402
from voice.asr import ASRError, LocalASR, PTTRecorder  # noqa: E402
from voice.demo_client import DemoCarClient  # noqa: E402
from voice.executor import VoiceController  # noqa: E402
from voice.planner import OllamaPlanner  # noqa: E402
from voice.schema import VoiceLimits, scale_voice_limits  # noqa: E402


def _wait_telemetry(gs: GroundStation, timeout_s: float = 1.5) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        snap = gs.snapshot()
        if snap.get("telemetry_rx_count", 0) > 0 and snap.get("fw_caps") is not None:
            return
        time.sleep(0.03)


def _print_state(gs: GroundStation) -> None:
    snap = gs.snapshot()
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
        f"gimbal=(P{tel['pitch_deg']}°,Y{tel['gimbal_yaw_deg']}°) sonar={tel['sonar_deg']}° "
        f"lvl={snap['level']}{vis_txt}{fs_hint}"
    )


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="TinyGo STM32 语音/文本大模型控车无头 CLI")
    ap.add_argument("--demo", action="store_true", help="使用内置 DemoCarClient 离线仿真闭环")
    ap.add_argument("--demo-car", choices=("akeman", "arcade"), default="akeman", help="仿真车型（默认 akeman）")
    ap.add_argument("--port", default="", help="实车端点：/dev/ttyUSB0、/dev/rfcomm0 或 udp://<IP>:9000")
    ap.add_argument("--baud", type=int, default=115200, help="串口波特率（默认 115200）")
    ap.add_argument("--model", default="qwen2.5:3b", help="Ollama 模型名（默认 qwen2.5:3b）")
    ap.add_argument("--ollama-url", default="http://127.0.0.1:11434", help="Ollama 地址（默认 http://127.0.0.1:11434）")
    ap.add_argument("--timeout", type=float, default=15.0, help="Ollama 请求超时秒数（默认 15s）")
    ap.add_argument("--auto-arm", action="store_true", help="收到移动指令时若未武装则自动 Offboard+Arm（默认关闭）")
    ap.add_argument("--mic", action="store_true", help="启用本地 CPU 麦克风 PTT（回车开始/回车结束录音并识别）")
    ap.add_argument("--asr-model-dir", default="", help="SenseVoice 模型目录（覆盖 CAR_ASR_MODEL_DIR 与默认缓存）")
    ap.add_argument("--max-throttle", type=int, default=None, help="按比例收紧前进/倒车油门上限（例如落地首测 --max-throttle 30）")
    ap.add_argument("--dry-run", action="store_true", help="预演模式：仅跑 ASR/Fast-Path/Ollama/校验并打印计划，不下发控制帧")
    ap.add_argument("--max-forward", type=int, default=45, help="最大前进油门上限（默认 45）")
    ap.add_argument("--max-reverse", type=int, default=30, help="最大后退油门上限（默认 30）")
    ap.add_argument("--max-turn", type=int, default=80, help="最大转向幅值上限（默认 80）")
    ap.add_argument("--yaw-left-sign", type=int, choices=(-1, 1), default=1, help="左转时 IMU yaw_deg 变化极性（+1=左转递增，-1=左转递减，默认 1）")
    ap.add_argument("--no-warmup", action="store_true", help="跳过启动时的 Ollama KV 缓存预热")
    ap.add_argument("--cmd", action="append", default=[], help="非交互顺序执行指定文本指令（可重复传入多次）")
    return ap


def _record_and_transcribe(recorder: PTTRecorder, asr: LocalASR) -> Optional[str]:
    """终端 PTT：开始录音 -> 等待回车结束 -> 本地 CPU 转写。"""
    try:
        backend = recorder.start()
    except ASRError as exc:
        print(f"  [ASR ERR] {exc}")
        return None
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
        print(f"  [ASR ERR] {exc}")
        return None
    if not pcm:
        print("  [ASR] 未录到有效音频")
        return None
    t0 = time.monotonic()
    try:
        text = asr.transcribe_pcm16(pcm, sample_rate=recorder.sample_rate)
    except ASRError as exc:
        print(f"  [ASR ERR] {exc}")
        return None
    asr_ms = (time.monotonic() - t0) * 1000.0
    if not text:
        print(f"  [ASR {asr_ms:.0f}ms] 未识别到有效语音")
        return None
    print(f"  [ASR {asr_ms:.0f}ms] {text}")
    return text


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not args.demo and not args.port and not args.dry_run:
        print("错误：请指定 --demo、--port <串口/udp://端点> 或 --dry-run", file=sys.stderr)
        return 2

    base_limits = VoiceLimits(
        max_forward_throttle=args.max_forward,
        max_reverse_throttle=args.max_reverse,
        max_turn=args.max_turn,
        yaw_left_sign=args.yaw_left_sign,
    )
    try:
        limits = scale_voice_limits(args.max_throttle, base=base_limits)
    except ValueError as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 2

    gs = GroundStation()
    if args.demo:
        gs.client = DemoCarClient(car=args.demo_car, with_vision=True)
        gs.connect_serial(f"demo://{args.demo_car}", args.baud)
        _wait_telemetry(gs)
    elif args.port:
        gs.connect_serial(args.port, args.baud)
        _wait_telemetry(gs, timeout_s=2.0)

    planner = OllamaPlanner(model=args.model, base_url=args.ollama_url, timeout_s=args.timeout)
    recorder = PTTRecorder() if args.mic else None
    asr = LocalASR(model_dir=args.asr_model_dir or None) if args.mic else None
    ctrl = VoiceController(
        gs,
        planner,
        limits=limits,
        auto_arm=args.auto_arm,
        dry_run=args.dry_run,
        asr=asr,
        recorder=recorder,
        asr_model_dir=args.asr_model_dir or None,
    )

    try:
        if asr is not None:
            ok_asr, asr_msg = asr.availability()
            print(f"[{'ASR' if ok_asr else 'WARN'}] {asr_msg}")

        if not args.no_warmup:
            try:
                ms = planner.warmup()
                print(f"[WARMUP] {args.model} @ {args.ollama_url} ready ({ms:.0f}ms)")
            except Exception as exc:  # noqa: BLE001
                print(f"[WARN] 预热失败（继续运行，Fast-Path 仍可用）: {exc}")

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
                if not args.dry_run and gs.snapshot().get("connected"):
                    # 等待 150ms 让 10Hz 遥测与 200°/s 云台斜坡刷新后再打印状态
                    time.sleep(0.15)
                    _print_state(gs)
                if res.status == "error":
                    rc = 1
            return rc

        mode_tag = " [DRY-RUN 预演]" if args.dry_run else ""
        mic_hint = "直接回车开始/结束录音；也可" if args.mic else ""
        print(
            f"TinyGo 语音控车 CLI 已就绪{mode_tag} | endpoint={gs.port or 'offline'} "
            f"model={args.model} auto_arm={args.auto_arm} "
            f"limits=(fwd<={limits.max_forward_throttle}, rev<={limits.max_reverse_throttle}, turn<={limits.max_turn})\n"
            f"{mic_hint}输入中文指令回车执行；输入 :state 查看状态，:arm 手动武装，:quit 退出。"
        )
        if not args.dry_run and gs.snapshot().get("connected") and (gs.snapshot().get("telemetry") or {}).get("failsafe"):
            print("  [WARN] 当前车辆处于故障锁存(fs=True)，移动前请确认安全并输入 :arm 清除锁存并进入 Offboard 武装。")
        prompt = "car[mic]> " if args.mic else "car> "
        while True:
            try:
                line = input(prompt).strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                if recorder is not None and asr is not None:
                    spoken = _record_and_transcribe(recorder, asr)
                    if not spoken:
                        continue
                    line = spoken
                else:
                    continue
            if line in (":q", ":quit", "exit"):
                break
            if line == ":state":
                _print_state(gs)
                continue
            if line == ":arm":
                if args.dry_run:
                    print("  [DRY-RUN] 预演模式禁止下发武装帧")
                    continue
                ok = gs.enter_link_and_arm()
                print(f"  [ARM] {'OK' if ok else 'FAILED'}")
                time.sleep(0.15)
                _print_state(gs)
                continue
            res = ctrl.execute_text(line)
            print(
                f"  [{'OK' if res.ok else res.status.upper()}] ({res.source} {res.latency_ms:.0f}ms) "
                f"{res.reply} | steps={res.steps}"
            )
            if not args.dry_run and gs.snapshot().get("connected"):
                time.sleep(0.12)
                _print_state(gs)
    finally:
        if recorder is not None:
            recorder.abort()
        ctrl.cancel_all()
        gs.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
