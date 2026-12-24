#!/usr/bin/env python3
"""host/desktop/main.py — TinyGo 原生 Qt 桌面上位机统一入口。

用法：
  python3 host/desktop/main.py                                    # 打开 Qt 地面站
  python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200  # 模式 A：PC 直连 STM32
  python3 host/desktop/main.py --port udp://192.168.1.50:9000     # 模式 B：经树莓派 car-agent
  python3 host/desktop/main.py --list-ports                       # 列出本地串口
  python3 host/desktop/main.py --self-test                        # 协议自检（无 GUI，供 CI）
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import protocol as proto  # noqa: E402


def self_test() -> int:
    """协议自检：CRC、金帧、分片、坏帧重同步、遥测往返。返回 0=通过。"""
    checks: list[tuple[str, bool]] = []

    checks.append(("CRC8('123456789')==0xF4", proto.crc8(b"123456789") == 0xF4))

    ping = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A)
    checks.append(("ping golden", ping.hex(" ").upper() == "AA 55 01 01 00 01 2A 00 0C ED"))

    parser = proto.Parser()
    parsed = []
    for b in ping:
        parsed.extend(parser.feed(bytes([b])))
    checks.append(("parser single", len(parsed) == 1 and parsed[0]["cmd"] == proto.CMD_SYSTEM_PING))

    parser = proto.Parser()
    packets = parser.feed(ping[:5]) + parser.feed(ping[5:])
    checks.append(("parser split", len(packets) == 1 and packets[0]["seq"] == 0x2A))

    payload = proto.encode_telemetry_payload(
        3, proto.FLAG_ARMED | proto.FLAG_LINK, 42, -7, 1234, 0x0003, 0x0011, -9000, 12, -8
    )
    t = proto.decode_telemetry(payload)
    checks.append((
        "telemetry roundtrip",
        t is not None
        and t["mode"] == 3
        and t["throttle"] == 42
        and t["turn"] == -7
        and t["distance_mm"] == 1234
        and t["yaw_cdeg"] == -9000
        and t["speed_l"] == 12
        and t["speed_r"] == -8,
    ))

    bad = bytearray(ping)
    bad[-2] ^= 0xFF
    parser = proto.Parser()
    checks.append(("resync after bad CRC", len(parser.feed(bytes(bad))) == 0 and len(parser.feed(ping)) == 1))

    checks.append(("SetReady/SetTelemetry numbers",
                   proto.CMD_SYSTEM_SET_READY == 0x11 and proto.CMD_SYSTEM_SET_TELEMETRY == 0x12))
    checks.append(("result 6 is UNSUPPORTED", proto.RESULT_NAMES[6] == "UNSUPPORTED"))
    steer = proto.encode_request(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, 1, bytes([90]))
    sframes = proto.Parser().feed(steer)
    checks.append(("steering angle one-byte payload",
                   len(sframes) == 1 and sframes[0]["payload"] == bytes([90])))

    ok = True
    for name, passed in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")
        ok = ok and passed
    print("SELF-TEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="TinyGo 原生 Qt 桌面上位机（支持串口直连与树莓派 UDP）")
    parser.add_argument("--port", default="", help="端点：/dev/ttyUSB0、/dev/rfcomm0 或 udp://<树莓派IP>:9000")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率（默认 115200）")
    parser.add_argument("--demo", action="store_true", help="使用内置 DemoCarClient 离线仿真（零硬件联调）")
    parser.add_argument("--demo-car", choices=("akeman", "arcade"), default="akeman", help="仿真车型（默认 akeman）")
    parser.add_argument("--model", default="qwen2.5:3b", help="Ollama 模型名（默认 qwen2.5:3b）")
    parser.add_argument("--ollama-url", default="http://127.0.0.1:11434", help="Ollama 服务地址")
    parser.add_argument("--voice-timeout", type=float, default=15.0, help="Ollama 超时秒数")
    parser.add_argument("--asr-model-dir", default="", help="本地 CPU SenseVoice 模型目录（覆盖 CAR_ASR_MODEL_DIR）")
    parser.add_argument("--max-throttle", type=int, default=None, help="按比例收紧语音前进/倒车油门上限（如落地首测 --max-throttle 30）")
    parser.add_argument("--yaw-left-sign", type=int, choices=(1, -1), default=-1, help="左转时 IMU yaw_deg 变化极性（-1=右转增大/左转减小，默认 -1；+1=左转增大）")
    parser.add_argument("--no-beep", action="store_true", help="关闭语音本地短提示音")
    parser.add_argument("--tts", action="store_true", help="开启离线 TTS 播报（仅播报查询答案与拒答/中止原因）")
    parser.add_argument("--dry-run", action="store_true", help="语音预演模式：仅跑 ASR/Fast-Path/Ollama/校验，不下发控制帧")
    parser.add_argument("--no-warmup", action="store_true", help="禁用启动时的 Ollama/ASR 后台预热")
    parser.add_argument("--list-ports", action="store_true", help="列出串口后退出")
    parser.add_argument("--self-test", action="store_true", help="运行协议自检后退出")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.self_test:
        return self_test()

    if args.list_ports:
        from client import CarClient

        for port in CarClient.list_ports():
            print(port)
        return 0

    import dashboard_qt

    sys.argv = [sys.argv[0]]
    if args.demo:
        sys.argv.extend(["--demo", "--demo-car", args.demo_car])
    elif args.port:
        sys.argv.extend(["--port", args.port])
    if args.baud != 115200:
        sys.argv.extend(["--baud", str(args.baud)])
    if args.model != "qwen2.5:3b":
        sys.argv.extend(["--model", args.model])
    if args.ollama_url != "http://127.0.0.1:11434":
        sys.argv.extend(["--ollama-url", args.ollama_url])
    if args.voice_timeout != 15.0:
        sys.argv.extend(["--voice-timeout", str(args.voice_timeout)])
    if args.asr_model_dir:
        sys.argv.extend(["--asr-model-dir", args.asr_model_dir])
    if args.max_throttle is not None:
        sys.argv.extend(["--max-throttle", str(args.max_throttle)])
    if args.yaw_left_sign != -1:
        sys.argv.extend(["--yaw-left-sign", str(args.yaw_left_sign)])
    if args.no_beep:
        sys.argv.append("--no-beep")
    if args.tts:
        sys.argv.append("--tts")
    if args.dry_run:
        sys.argv.append("--dry-run")
    if args.no_warmup:
        sys.argv.append("--no-warmup")
    dashboard_qt.main()
    return 0


if __name__ == "__main__":
    sys.exit(main())
