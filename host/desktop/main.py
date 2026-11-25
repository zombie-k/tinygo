"""上位机入口。

用法：
  ./host/desktop/run.sh
  python3 host/desktop/main.py
  python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200
  python3 host/desktop/main.py --list-ports
  python3 host/desktop/main.py --self-test
  python3 host/desktop/main.py --font-check

`--self-test` 只验证协议编解码，不打开 Tk 窗口，适合在无显示器环境做回归。
`--font-check` 打印实际 CJK 字体与测宽后退出，用于确认不再落到 fixed。
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import protocol as proto

_HERE = Path(__file__).resolve().parent
_PYDEPS = _HERE / "_pydeps"
_SYSTEM_PYTHON = Path("/usr/bin/python3")


def _bootstrap_sys_path() -> None:
    """优先使用 host/desktop/_pydeps（系统 Python 的 pip -t 依赖）。"""
    if _PYDEPS.is_dir():
        path = str(_PYDEPS)
        if path not in sys.path:
            sys.path.insert(0, path)


def _tk_noto_ok() -> bool:
    """当前解释器的 Tk 能否真正用上 Noto Sans CJK SC（而非静默回退到 fixed）。"""
    import tkinter as tk
    import tkinter.font as tkfont

    root = tk.Tk()
    root.withdraw()
    try:
        font = tkfont.Font(root=root, family="Noto Sans CJK SC", size=14)
        return font.actual("family") == "Noto Sans CJK SC"
    except tk.TclError:
        return False
    finally:
        root.destroy()


def _maybe_reexec_system_python() -> None:
    """conda Tk 未链 Xft/fontconfig 时，自动切到 /usr/bin/python3。"""
    if os.environ.get("TINYGO_UI_NO_REEXEC") or os.environ.get("TINYGO_UI_REEXECED"):
        return
    if not _SYSTEM_PYTHON.is_file():
        return
    if Path(sys.executable).resolve() == _SYSTEM_PYTHON.resolve():
        return
    if _tk_noto_ok():
        return

    env = os.environ.copy()
    env["TINYGO_UI_REEXECED"] = "1"
    if _PYDEPS.is_dir():
        pp = str(_PYDEPS)
        old = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = pp if not old else pp + os.pathsep + old
    print(
        "WARN: 当前 Python 的 Tk 看不到 Noto（conda 常见：libtk 未链 Xft）。"
        f"改用 {_SYSTEM_PYTHON} + {_PYDEPS.name}/",
        file=sys.stderr,
    )
    os.execve(str(_SYSTEM_PYTHON), [str(_SYSTEM_PYTHON), *sys.argv], env)


def font_check() -> int:
    """打印 Tk 实际中文字体，供人工/CI 确认。"""
    _bootstrap_sys_path()
    _maybe_reexec_system_python()
    import tkinter.font as tkfont

    from app import CarApp

    # 复用正式启动路径的字体选择（含 DPI / 字号），但不进入 mainloop。
    app = CarApp(initial_port="", initial_baud=115200)
    try:
        family = app._ui_font_family
        size = app._ui_font_size
        probe = tkfont.Font(root=app, family=family, size=size)
        zh_w = probe.measure("汉字测试")
        scaling = app.tk.call("tk", "scaling")
        print(f"python={sys.executable}")
        print(f"family={family}")
        print(f"size={size}")
        print(f"zh_measure={zh_w}")
        print(f"scaling={scaling}")
        ok = (
            family == "Noto Sans CJK SC"
            or "cjk" in family.lower()
            or family in (
                "song ti",
                "fangsong ti",
                "WenQuanYi Micro Hei",
                "WenQuanYi Zen Hei",
            )
        )
        print("FONT_CHECK", "PASS" if ok else "FAIL")
        return 0 if ok else 1
    finally:
        app.destroy()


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
    first = ping[:5]
    second = ping[5:]
    packets = parser.feed(first) + parser.feed(second)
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
        and t["distance"] == 1234
        and t["yaw"] == -9000
        and t["speed_l"] == 12
        and t["speed_r"] == -8,
    ))

    bad = bytearray(ping)
    bad[-2] ^= 0xFF  # 破坏 CRC
    parser = proto.Parser()
    bad_packets = parser.feed(bytes(bad))
    good_packets = parser.feed(ping)
    checks.append(("resync after bad CRC", len(bad_packets) == 0 and len(good_packets) == 1))

    checks.append(("SetReady/SetTelemetry numbers",
                   proto.CMD_SYSTEM_SET_READY == 0x11 and proto.CMD_SYSTEM_SET_TELEMETRY == 0x12))
    checks.append(("result 6 is UNSUPPORTED", proto.RESULT_NAMES[6] == "UNSUPPORTED"))
    steer = proto.encode_request(proto.DEV_STEERING, proto.CMD_STEERING_SET_ANGLE, 1, bytes([90]))
    parser = proto.Parser()
    sframes = parser.feed(steer)
    checks.append(("steering angle one-byte payload",
                   len(sframes) == 1 and sframes[0]["payload"] == bytes([90])))

    ok = True
    for name, passed in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")
        ok = ok and passed
    print("SELF-TEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="TinyGo STM32 双车上位机")
    parser.add_argument("--port", default="", help="串口，如 /dev/rfcomm0 或 COM3")
    parser.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    parser.add_argument("--list-ports", action="store_true", help="列出串口后退出")
    parser.add_argument("--self-test", action="store_true", help="运行协议自检后退出")
    parser.add_argument("--font-check", action="store_true", help="检查 CJK 字体后退出")
    args = parser.parse_args()

    if args.self_test:
        return self_test()

    _bootstrap_sys_path()

    if args.font_check:
        return font_check()

    if args.list_ports:
        from client import SerialClient
        for port in SerialClient.list_ports():
            print(port)
        return 0

    # GUI：必要时从 conda 切到系统 Python，再启动窗口。
    _maybe_reexec_system_python()
    from app import run_gui
    run_gui(args.port, args.baud)
    return 0


if __name__ == "__main__":
    sys.exit(main())
