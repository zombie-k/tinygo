#!/usr/bin/env python3
"""host/desktop/main.py — TinyGo 原生 Qt 桌面上位机统一入口（Protocol v2 / Relay v2）。

用法：
  python3 host/desktop/main.py                                    # 打开 Qt 驾驶舱
  python3 host/desktop/main.py --demo --demo-car akeman           # 离线高保真仿真联调
  python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200  # 串口直连 STM32
  python3 host/desktop/main.py --port udp://192.168.1.50:9000     # 树莓派 UDP 中继
  python3 host/desktop/main.py --list-ports                       # 列出本地串口
  python3 host/desktop/main.py --self-test                        # Protocol v2 & Relay v2 离线自检
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import protocol as proto  # noqa: E402
import relay  # noqa: E402


def self_test() -> int:
    """无 GUI / 无硬件协议自检：CRC8、Protocol v2 金帧、分片重同步、24B 遥测、7B Status、Relay v2 媒体帧。"""
    checks: list[tuple[str, bool]] = []

    checks.append(("CRC8('123456789')==0xF4", proto.crc8(b"123456789") == 0xF4))

    ping = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A)
    expected_body = bytes([proto.VERSION, proto.TYPE_REQ, proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A, 0x00])
    expected_ping = proto.SYNC + expected_body + bytes([proto.crc8(expected_body), proto.TAIL])
    checks.append(("v2 ping frame", ping == expected_ping and ping[2] == 2))

    parser = proto.Parser()
    parsed = []
    for b in ping:
        parsed.extend(parser.feed(bytes([b])))
    checks.append(("parser byte-by-byte", len(parsed) == 1 and parsed[0]["cmd"] == proto.CMD_SYSTEM_PING))

    parser = proto.Parser()
    packets = parser.feed(ping[:5]) + parser.feed(ping[5:])
    checks.append(("parser split", len(packets) == 1 and packets[0]["seq"] == 0x2A))

    bad = bytearray(ping)
    bad[-2] ^= 0xFF
    parser = proto.Parser()
    checks.append(("resync after bad CRC", len(parser.feed(bytes(bad))) == 0 and len(parser.feed(ping)) == 1))

    f2 = proto.pack_flags2(ackermann=True, mailbox_ovf=False, maneuver_state=proto.MANEUVER_RUNNING)
    sb = proto.pack_sensor_bits(ir_mask=0x01, line_mask=0x15)
    tel_bytes = proto.encode_telemetry_payload(
        mode=proto.MODE_OFFBOARD,
        flags=proto.FLAG_ARMED | proto.FLAG_IMU_OK | proto.FLAG_CLOSED_LOOP,
        flags2=f2,
        failsafe_reason=proto.FAILSAFE_NONE,
        throttle=35,
        turn=-12,
        distance_mm=880,
        sensor_bits=sb,
        level=50,
        yaw_cdeg=9025,
        speed_l=210,
        speed_r=220,
        steer_deg=105,
        sonar_deg=90,
        gimbal_yaw_deg=88,
        gimbal_pitch_deg=75,
        uptime_ms16=43210,
        odom_delta=18,
    )
    t = proto.decode_telemetry(tel_bytes)
    checks.append((
        "telemetry v2 24B roundtrip",
        t is not None
        and len(tel_bytes) == 24
        and t["mode"] == proto.MODE_OFFBOARD
        and t["throttle"] == 35
        and t["turn"] == -12
        and t["distance_mm"] == 880
        and t["ir_mask"] == 0x01
        and t["line_mask"] == 0x15
        and t["yaw_cdeg"] == 9025
        and t["steer_deg"] == 105
        and t["gimbal_pitch_deg"] == 75
        and t["uptime_ms16"] == 43210
        and t["odom_delta"] == 18
        and t["maneuver_state"] == proto.MANEUVER_RUNNING
        and t["steer_ackermann"] is True,
    ))

    st_payload = bytes([proto.RESULT_OK, proto.MODE_OFFBOARD, 1, 40, proto.FLAG_ARMED, 0x01, 0xFF])
    st = proto.decode_status(st_payload)
    checks.append(("status v2 7B decode", st is not None and st["caps"] == 0x01FF and st["armed"] is True))

    ta_bytes = proto.pack_turn_angle(9000, 45, 3000)
    dd_bytes = proto.pack_drive_dist(1200, 40, hold_heading=True, timeout_ms=5000)
    checks.append(("maneuver builders", len(ta_bytes) == 5 and len(dd_bytes) == 8))

    mf_raw = relay.encode_media_frame({"ts_ms": 123, "owner": relay.OWNER_PC}, telemetry_bytes=tel_bytes, jpeg=b"\xff\xd8\xff\xd9")
    mf = relay.decode_media_frame(mf_raw)
    checks.append((
        "relay v2 media frame roundtrip",
        mf is not None
        and mf.meta["owner"] == relay.OWNER_PC
        and mf.telemetry is not None
        and mf.telemetry["gimbal_pitch_deg"] == 75
        and mf.jpeg == b"\xff\xd8\xff\xd9",
    ))

    ok = True
    for name, passed in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")
        ok = ok and passed
    print("SELF-TEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def add_runtime_args(parser: argparse.ArgumentParser) -> argparse.ArgumentParser:
    parser.add_argument("--port", default="", help="端点：/dev/ttyUSB0、/dev/rfcomm0、udp://<IP>:9000 或 demo://akeman")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率（默认 115200）")
    parser.add_argument("--demo", action="store_true", help="使用内置高保真 SimCar 离线仿真")
    parser.add_argument("--demo-car", choices=("akeman", "arcade"), default="akeman", help="仿真车型（默认 akeman）")
    parser.add_argument("--no-voice", action="store_true", help="禁用顶部可选语音状态栏插件")
    parser.add_argument("--model", default="qwen2.5:3b", help="Ollama 模型名（默认 qwen2.5:3b）")
    parser.add_argument("--ollama-url", default="http://127.0.0.1:11434", help="Ollama 地址")
    parser.add_argument("--voice-timeout", type=float, default=15.0, help="Ollama 超时秒数")
    parser.add_argument("--asr-model-dir", default="", help="SenseVoice 模型目录")
    parser.add_argument("--max-throttle", type=int, default=None, help="按比例收紧语音前进/倒车油门上限")
    parser.add_argument("--no-beep", action="store_true", help="关闭语音提示音")
    parser.add_argument("--tts", action="store_true", help="开启离线 TTS 播报")
    parser.add_argument("--dry-run", action="store_true", help="语音预演模式（不下发控制帧）")
    parser.add_argument("--no-warmup", action="store_true", help="禁用启动时 Ollama/ASR 后台预热")
    return parser


def build_parser() -> argparse.ArgumentParser:
    p = add_runtime_args(argparse.ArgumentParser(description="TinyGo 原生 Qt 桌面上位机 (Protocol v2)"))
    p.add_argument("--list-ports", action="store_true", help="列出串口后退出")
    p.add_argument("--self-test", action="store_true", help="运行协议与中继自检后退出")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.self_test:
        return self_test()
    if args.list_ports:
        from session import list_serial_ports

        for port in list_serial_ports():
            print(port)
        return 0

    from session import CarSession
    from ui.main_window import CockpitWindow
    from ui.qt_compat import QtWidgets

    app = QtWidgets.QApplication(sys.argv)
    sess = CarSession()
    initial_port = f"demo://{args.demo_car}" if args.demo else args.port

    voice_ctrl = None
    if not args.no_voice:
        try:
            from voice.controller import VoiceController
            from voice.planner import OllamaPlanner
            from voice.policy import scale_voice_limits

            limits = scale_voice_limits(args.max_throttle)
            planner = OllamaPlanner(model=args.model, base_url=args.ollama_url, timeout_s=args.voice_timeout)
            voice_ctrl = VoiceController(
                sess,
                planner,
                limits=limits,
                dry_run=args.dry_run,
                asr_model_dir=args.asr_model_dir or None,
                beep_enabled=not args.no_beep,
                tts_enabled=args.tts,
            )
            if not args.no_warmup:
                voice_ctrl.start_warmup()
        except Exception as exc:
            sess.log("WARN", f"语音插件未加载: {exc}")

    win = CockpitWindow(sess, voice_controller=voice_ctrl, initial_port=initial_port, initial_baud=args.baud)
    if initial_port:
        try:
            sess.connect(initial_port, args.baud)
        except Exception as exc:
            sess.log("ERR", f"自动连接失败: {exc}")
    win.show()
    return app.exec_() if hasattr(app, "exec_") else app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
