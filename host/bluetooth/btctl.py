#!/usr/bin/env python3
"""host/bluetooth/btctl.py — HC-05/HC-06 蓝牙 AT 配置、rfcomm 绑定与 Protocol v2 链路测试工具。

子命令：
  ports       列出串口（pyserial 或 glob 退化）
  doctor      检查 pyserial / rfcomm / bluetoothctl / /dev/rfcomm0 与权限
  at-scan     扫描 AT 模式波特率与行结束符（只读）
  at-console  交互 AT 终端
  configure   写入 ROLE/UART/NAME/PSWD（默认 dry-run，--apply 才写入）
  bind        rfcomm 绑定（默认 dry-run，--apply 执行）
  unbind      释放 rfcomm 绑定（默认 dry-run）
  link-test   通过 SPP 发送 Protocol v2 System.Ping 验证链路
  --self-test 无硬件自检（Protocol v2 金帧、MAC 与命令计划）
"""
from __future__ import annotations

import argparse
import glob
import importlib.util
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
    HAS_PYSERIAL = hasattr(serial, "Serial")
except Exception:
    serial = None  # type: ignore[assignment]
    list_ports = None  # type: ignore[assignment]
    HAS_PYSERIAL = False

MAC_RE = re.compile(r"^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$")
DEFAULT_BAUDS = "38400,9600,115200,57600,19200,4800,2400,1200"
AT_ENDINGS = (("\r\n", "CRLF"), ("\r", "CR"), ("\n", "LF"), ("", "none"))


def normalize_mac(value: str) -> str:
    value = value.strip()
    if not MAC_RE.match(value):
        raise argparse.ArgumentTypeError("MAC 必须是 AA:BB:CC:DD:EE:FF")
    return value.upper()


def rfcomm_plan(mac: str, device: int = 0, channel: int = 1) -> list[list[str]]:
    if device < 0:
        raise ValueError("device 必须 >= 0")
    if not 1 <= channel <= 30:
        raise ValueError("channel 必须在 1..30")
    return [["rfcomm", "release", str(device)], ["rfcomm", "bind", str(device), mac, str(channel)]]


def rfcomm_unbind_plan(device: int = 0) -> list[list[str]]:
    if device < 0:
        raise ValueError("device 必须 >= 0")
    return [["rfcomm", "release", str(device)]]


def format_command(cmd: list[str]) -> str:
    return " ".join(cmd)


def load_protocol():
    """直接复用 host/desktop/protocol.py（Protocol v2 唯一 Python 实现，零重复代码）。"""
    desktop_dir = Path(__file__).resolve().parents[1] / "desktop"
    if str(desktop_dir) not in sys.path:
        sys.path.insert(0, str(desktop_dir))
    path = desktop_dir / "protocol.py"
    spec = importlib.util.spec_from_file_location("tinygo_host_protocol_v2", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载 {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def require_pyserial() -> None:
    if not HAS_PYSERIAL:
        raise RuntimeError("未安装 pyserial，请执行: python3 -m pip install pyserial")


def available_ports() -> list[str]:
    if HAS_PYSERIAL and list_ports is not None:
        ports = sorted(p.device for p in list_ports.comports())
    else:
        ports = []
        for pat in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/rfcomm*", "/dev/cu.*"):
            ports.extend(glob.glob(pat))
        ports = sorted(set(ports))
    if "/dev/rfcomm0" not in ports and os.path.exists("/dev/rfcomm0"):
        ports.append("/dev/rfcomm0")
    return ports


def open_serial(port: str, baud: int, timeout: float = 0.2):
    require_pyserial()
    try:
        return serial.Serial(port, baud, timeout=timeout)
    except Exception as exc:
        raise RuntimeError(f"打开 {port} @ {baud} 失败: {exc}") from exc


def read_for(ser, seconds: float) -> bytes:
    deadline = time.monotonic() + seconds
    chunks = bytearray()
    while time.monotonic() < deadline:
        try:
            n = ser.in_waiting
            if n:
                chunks.extend(ser.read(n))
            else:
                time.sleep(0.01)
        except Exception:
            break
    return bytes(chunks)


def at_send(ser, command: str, wait: float = 0.4, ending: str = "\r\n") -> str:
    ser.reset_input_buffer()
    ser.write((command + ending).encode("utf-8", errors="ignore"))
    time.sleep(wait)
    return read_for(ser, 0.05).decode("utf-8", errors="ignore").strip()


def cmd_ports(_args) -> int:
    ports = available_ports()
    if not ports:
        print("未发现串口。")
        return 1
    for p in ports:
        print(p)
    return 0


def cmd_doctor(_args) -> int:
    print(f"Python: {sys.version.split()[0]}")
    print(f"pyserial: {'OK' if HAS_PYSERIAL else 'MISSING'}")
    print("串口: " + (", ".join(available_ports()) or "无"))
    for name in ("rfcomm", "bluetoothctl", "hciconfig"):
        print(f"{name}: {shutil.which(name) or '未安装'}")
    rf = Path("/dev/rfcomm0")
    print(f"/dev/rfcomm0: {'存在' if rf.exists() else '不存在'}")
    return 0


def cmd_at_scan(args) -> int:
    require_pyserial()
    bauds = [int(x) for x in args.bauds.split(",") if x.strip()]
    found = []
    for baud in bauds:
        try:
            ser = serial.Serial(args.port, baud, timeout=args.timeout)
        except Exception as exc:
            print(f"[{baud}] 打开失败: {exc}")
            continue
        try:
            for ending, name in AT_ENDINGS:
                ser.reset_input_buffer()
                ser.write(("AT" + ending).encode())
                raw = read_for(ser, args.timeout)
                text = raw.decode("utf-8", errors="ignore").strip()
                if raw:
                    marker = "OK" if "OK" in text.upper() else "RESP"
                    print(f"[{baud} {name}] {marker}: {text!r}")
                    found.append((baud, name, marker))
                    if marker == "OK":
                        break
        finally:
            ser.close()
    return 0 if found else 1


def cmd_at_console(args) -> int:
    ser = open_serial(args.port, args.baud, timeout=0.1)

    def reader():
        while True:
            try:
                if ser.in_waiting:
                    print(ser.read(ser.in_waiting).decode("utf-8", errors="replace"), end="", flush=True)
                else:
                    time.sleep(0.02)
            except Exception:
                return

    threading.Thread(target=reader, daemon=True).start()
    try:
        while True:
            line = input("AT> ").strip()
            if line.lower() in ("exit", "quit"):
                break
            if line:
                ser.write((line + "\r\n").encode())
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        ser.close()
    return 0


def cmd_configure(args) -> int:
    if not args.name or len(args.name) > 32 or any(ord(c) < 32 or ord(c) > 126 for c in args.name):
        raise ValueError("--name 必须为 1..32 位可见 ASCII 字符")
    if not (len(args.pin) == 4 and args.pin.isdigit()):
        raise ValueError("--pin 必须为 4 位数字")
    if args.target_baud <= 0:
        raise ValueError("--target-baud 必须 > 0")
    at_cmds = (f"AT+ROLE={args.role}", f"AT+UART={args.target_baud},0,0", f"AT+NAME={args.name}", f"AT+PSWD={args.pin}")
    for item in ("AT", *at_cmds):
        print("  " + item)
    if not args.apply:
        print("dry-run：未写入（确认后加 --apply）。")
        return 0
    ser = open_serial(args.port, args.at_baud, timeout=0.5)
    ok = True
    try:
        if "OK" not in at_send(ser, "AT").upper():
            print("AT 握手失败")
            return 1
        for cmd in at_cmds:
            resp = at_send(ser, cmd)
            st = "OK" if "OK" in resp.upper() else "FAIL"
            print(f"{cmd} -> {st}: {resp!r}")
            ok = ok and st == "OK"
    finally:
        ser.close()
    return 0 if ok else 1


def run_rfcomm(commands: list[list[str]], apply: bool, ignore_first_failure: bool = False) -> int:
    for cmd in commands:
        print("$ sudo " + format_command(cmd))
    if not apply:
        print("dry-run：未执行（确认后加 --apply）。")
        return 0
    for idx, cmd in enumerate(commands):
        res = subprocess.run(["sudo", *cmd], check=False)
        if res.returncode != 0 and not (idx == 0 and ignore_first_failure):
            return 1
    return 0


def cmd_link_test(args) -> int:
    proto = load_protocol()
    ser = open_serial(args.port, args.baud, timeout=0.05)
    seq = args.seq & 0xFF
    frame = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, seq)
    parser = proto.Parser()
    deadline = time.monotonic() + args.timeout
    last_tx = 0.0
    try:
        ser.reset_input_buffer()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - last_tx >= 0.4:
                ser.write(frame)
                last_tx = now
            chunk = ser.read(64)
            if not chunk:
                continue
            for pkt in parser.feed(chunk):
                if (
                    pkt["type"] == proto.TYPE_RSP
                    and pkt["dev"] == proto.DEV_SYSTEM
                    and pkt["cmd"] == proto.CMD_SYSTEM_PING
                    and pkt["seq"] == seq
                ):
                    code = pkt["payload"][0] if pkt["payload"] else None
                    print(f"PING {proto.RESULT_NAMES.get(code, str(code))}")
                    return 0 if code == proto.RESULT_OK else 1
    finally:
        ser.close()
    print("超时：未收到 Protocol v2 Ping 响应。")
    return 1


def cmd_self_test(_args) -> int:
    proto = load_protocol()
    ping = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A)
    expected_body = bytes([proto.VERSION, proto.TYPE_REQ, proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A, 0x00])
    expected_ping = proto.SYNC + expected_body + bytes([proto.crc8(expected_body), proto.TAIL])
    checks = [
        ("CRC golden", proto.crc8(b"123456789") == 0xF4),
        ("Ping v2 golden", ping == expected_ping and ping[2] == 2),
        ("SetReady/SetTelemetry", proto.CMD_SYSTEM_SET_READY == 0x11 and proto.CMD_SYSTEM_SET_TELEMETRY == 0x12),
        ("MAC normalize", normalize_mac("aa:bb:cc:dd:ee:ff") == "AA:BB:CC:DD:EE:FF"),
        ("rfcomm plan", rfcomm_plan("AA:BB:CC:DD:EE:FF")[1] == ["rfcomm", "bind", "0", "AA:BB:CC:DD:EE:FF", "1"]),
    ]
    ok = True
    for name, passed in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")
        ok = ok and passed
    print("SELF-TEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="HC-05/HC-06 蓝牙运维工具 (Protocol v2)")
    parser.add_argument("--self-test", action="store_true", help="无硬件自检后退出")
    sub = parser.add_subparsers(dest="command")

    sub.add_parser("ports", help="列出串口").set_defaults(func=cmd_ports)
    sub.add_parser("doctor", help="检查依赖/设备/权限").set_defaults(func=cmd_doctor)

    p = sub.add_parser("at-scan", help="扫描 AT 模式波特率")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--bauds", default=DEFAULT_BAUDS)
    p.add_argument("--timeout", type=float, default=0.5)
    p.set_defaults(func=cmd_at_scan)

    p = sub.add_parser("at-console", help="交互 AT 终端")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=38400)
    p.set_defaults(func=cmd_at_console)

    p = sub.add_parser("configure", help="配置 HC-05")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--at-baud", type=int, default=38400)
    p.add_argument("--target-baud", type=int, default=115200)
    p.add_argument("--name", default="MySmartCar")
    p.add_argument("--pin", default="1234")
    p.add_argument("--role", type=int, choices=(0, 1), default=0)
    p.add_argument("--apply", action="store_true")
    p.set_defaults(func=cmd_configure)

    p = sub.add_parser("bind", help="rfcomm 绑定")
    p.add_argument("--mac", required=True, type=normalize_mac)
    p.add_argument("--device", type=int, default=0)
    p.add_argument("--channel", type=int, default=1)
    p.add_argument("--apply", action="store_true")
    p.set_defaults(func=lambda a: run_rfcomm(rfcomm_plan(a.mac, a.device, a.channel), a.apply, ignore_first_failure=True))

    p = sub.add_parser("unbind", help="释放 rfcomm 绑定")
    p.add_argument("--device", type=int, default=0)
    p.add_argument("--apply", action="store_true")
    p.set_defaults(func=lambda a: run_rfcomm(rfcomm_unbind_plan(a.device), a.apply))

    p = sub.add_parser("link-test", help="发送 Protocol v2 System.Ping")
    p.add_argument("--port", default="/dev/rfcomm0")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--timeout", type=float, default=1.5)
    p.add_argument("--seq", type=int, default=1)
    p.set_defaults(func=cmd_link_test)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return cmd_self_test(args)
    if not getattr(args, "command", None):
        parser.print_help()
        return 2
    try:
        return args.func(args)
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"错误: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
