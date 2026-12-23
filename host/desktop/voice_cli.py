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
from voice.demo_client import DemoCarClient  # noqa: E402
from voice.executor import VoiceController  # noqa: E402
from voice.planner import OllamaPlanner  # noqa: E402
from voice.schema import VoiceLimits  # noqa: E402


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
    print(
        f"  [STATE] mode={tel['mode_name']} armed={tel['armed']} fs={tel['failsafe']} "
        f"T={tel['throttle']:+d}/S={tel['turn']:+d} "
        f"gimbal=(P{tel['pitch_deg']}°,Y{tel['gimbal_yaw_deg']}°) sonar={tel['sonar_deg']}° "
        f"lvl={snap['level']}{vis_txt}"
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
    ap.add_argument("--max-forward", type=int, default=45, help="最大前进油门上限（默认 45）")
    ap.add_argument("--max-reverse", type=int, default=30, help="最大后退油门上限（默认 30）")
    ap.add_argument("--max-turn", type=int, default=80, help="最大转向幅值上限（默认 80）")
    ap.add_argument("--no-warmup", action="store_true", help="跳过启动时的 Ollama KV 缓存预热")
    ap.add_argument("--cmd", action="append", default=[], help="非交互顺序执行指定文本指令（可重复传入多次）")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not args.demo and not args.port:
        print("错误：请指定 --demo 或 --port <串口/udp://端点>", file=sys.stderr)
        return 2

    gs = GroundStation()
    if args.demo:
        gs.client = DemoCarClient(car=args.demo_car, with_vision=True)
        gs.connect_serial(f"demo://{args.demo_car}", args.baud)
        _wait_telemetry(gs)
    else:
        gs.connect_serial(args.port, args.baud)
        _wait_telemetry(gs, timeout_s=2.0)

    planner = OllamaPlanner(model=args.model, base_url=args.ollama_url, timeout_s=args.timeout)
    limits = VoiceLimits(
        max_forward_throttle=args.max_forward,
        max_reverse_throttle=args.max_reverse,
        max_turn=args.max_turn,
    )
    ctrl = VoiceController(gs, planner, limits=limits, auto_arm=args.auto_arm)

    try:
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
                # 等待 150ms 让 10Hz 遥测与 200°/s 云台斜坡刷新后再打印状态
                time.sleep(0.15)
                _print_state(gs)
                if res.status == "error":
                    rc = 1
            return rc

        print(
            f"TinyGo 语音控车 CLI 已就绪 | endpoint={gs.port} model={args.model} auto_arm={args.auto_arm}\n"
            "输入中文指令回车执行；输入 :state 查看状态，:arm 手动武装，:quit 退出。"
        )
        while True:
            try:
                line = input("car> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                continue
            if line in (":q", ":quit", "exit"):
                break
            if line == ":state":
                _print_state(gs)
                continue
            if line == ":arm":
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
            time.sleep(0.12)
            _print_state(gs)
    finally:
        ctrl.cancel_all()
        gs.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
