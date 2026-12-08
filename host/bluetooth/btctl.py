#!/usr/bin/env python3
"""HC-05/HC-06 蓝牙工具：端口、AT 扫描、配置、rfcomm 绑定与协议链路测试。

设计目标（先看这里）
================================================================================
旧的 host/bluetooth 脚本各自硬编码端口、无参数校验、配置会直接写模块。
本工具把它们收敛为一个 argparse CLI，并统一“先展示计划、再执行”的安全边界：

    ports       列出串口（pyserial；缺失时 glob 退化）
    doctor      检查 pyserial、rfcomm/bluetoothctl、/dev/rfcomm0 与权限
    at-scan     扫描波特率/行结束符，找 AT 模式下的模块（只读）
    at-console  交互 AT 终端（USB-TTL 直连模块）
    configure   写入 ROLE/UART/NAME/PSWD，默认只打印计划，--apply 才写
    bind        用 MAC/通道生成 rfcomm 绑定命令，默认 dry-run，--apply 执行
    unbind      释放 rfcomm 绑定，默认 dry-run
    link-test   通过 /dev/rfcomm0 发 System.Ping，验证蓝牙 SPP + STM32 固件
    --self-test 无硬件自检（协议金帧、MAC/命令构造）

硬件/权限边界
--------------------------------------------------------------------------------
- AT 模式：HC-05 通常需要按住 KEY/EN 上电，LED 慢闪；AT 波特率常见 38400。
- 配置会持久化到模块，必须显式 --apply；写入后要断电、松开 KEY 再上电。
- rfcomm bind 需要 root；默认只打印命令，--apply 时调用 sudo，不自动改系统。
- link-test 只发送 Ping，不驱动电机；驱动仍需 host/desktop 显式 Link+Armed。
- 本工具不修改 host/desktop 的协议实现，link-test 直接复用其 protocol.py。
"""
from __future__ import annotations

import argparse
import glob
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
except Exception:  # 未安装 pyserial 时仍允许 ports/doctor/self-test
    serial = None  # type: ignore[assignment]
    list_ports = None  # type: ignore[assignment]
    HAS_PYSERIAL = False

MAC_RE = re.compile(r"^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$")
DEFAULT_BAUDS = "38400,9600,115200,57600,19200,4800,2400,1200"
AT_ENDINGS = (("\r\n", "CRLF"), ("\r", "CR"), ("\n", "LF"), ("", "none"))


# ============================================================================
# 纯函数：参数/命令构造（可 host 测试，不碰串口）
# ============================================================================
def normalize_mac(value: str) -> str:
    """校验并返回大写 MAC；非法时抛 argparse.ArgumentTypeError。"""
    value = value.strip()
    if not MAC_RE.match(value):
        raise argparse.ArgumentTypeError("MAC 必须是 AA:BB:CC:DD:EE:FF")
    return value.upper()


def rfcomm_plan(mac: str, device: int = 0, channel: int = 1) -> list[list[str]]:
    """构造 rfcomm release/bind 命令（不含 sudo，便于 dry-run 与测试）。

    HC-05 SPP 通常使用通道 1。先 release 再 bind，避免残留绑定报
    “Address already in use”。
    """
    if device < 0:
        raise ValueError("device 必须 >= 0")
    if not 1 <= channel <= 30:
        raise ValueError("channel 必须在 1..30")
    return [
        ["rfcomm", "release", str(device)],
        ["rfcomm", "bind", str(device), mac, str(channel)],
    ]


def rfcomm_unbind_plan(device: int = 0) -> list[list[str]]:
    """构造 rfcomm release 命令。"""
    if device < 0:
        raise ValueError("device 必须 >= 0")
    return [["rfcomm", "release", str(device)]]


def format_command(cmd: list[str]) -> str:
    """把命令列表渲染成可直接复制到 shell 的字符串（不执行）。"""
    return " ".join(cmd)


def desktop_protocol_path() -> Path:
    """返回 host/desktop/protocol.py 的路径；link-test 与自检共用。"""
    return Path(__file__).resolve().parent.parent / "desktop" / "protocol.py"


def load_protocol():
    """从 host/desktop 动态导入 protocol.py，避免复制一份协议实现。"""
    import importlib.util

    path = desktop_protocol_path()
    spec = importlib.util.spec_from_file_location("tinygo_host_protocol", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载 {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# ============================================================================
# 串口辅助
# ============================================================================
def require_pyserial() -> None:
    if not HAS_PYSERIAL:
        raise RuntimeError("未安装 pyserial，请执行: python3 -m pip install pyserial")


def available_ports() -> list[str]:
    """列出串口；pyserial 不可用时用 glob 退化到常见 Linux 设备。"""
    if HAS_PYSERIAL and list_ports is not None:
        ports = sorted(p.device for p in list_ports.comports())
    else:
        ports = []
        for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/rfcomm*", "/dev/cu.*"):
            ports.extend(glob.glob(pattern))
        ports = sorted(set(ports))
    if "/dev/rfcomm0" not in ports and os.path.exists("/dev/rfcomm0"):
        ports.append("/dev/rfcomm0")
    return ports


def open_serial(port: str, baud: int, timeout: float = 0.2):
    """打开串口；失败时抛出带操作提示的 RuntimeError。"""
    require_pyserial()
    try:
        return serial.Serial(port, baud, timeout=timeout)
    except Exception as exc:  # 权限/占用/不存在
        raise RuntimeError(f"打开 {port} @ {baud} 失败: {exc}") from exc


def read_for(ser, seconds: float) -> bytes:
    """在 seconds 内持续读取，返回拼起来的原始字节。"""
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
    """发送一条 AT 指令并返回模块回复（自动补行结束符）。"""
    ser.reset_input_buffer()
    ser.write((command + ending).encode("utf-8", errors="ignore"))
    time.sleep(wait)
    raw = read_for(ser, 0.05)
    return raw.decode("utf-8", errors="ignore").strip()


# ============================================================================
# 子命令实现
# ============================================================================
def cmd_ports(_args) -> int:
    ports = available_ports()
    if not ports:
        print("未发现串口。检查 USB-TTL/驱动；Linux 可看 /dev/ttyUSB*、/dev/ttyACM*。")
        return 1
    for port in ports:
        print(port)
    return 0


def cmd_doctor(_args) -> int:
    print(f"Python: {sys.version.split()[0]}")
    print(f"pyserial: {'OK' if HAS_PYSERIAL else 'MISSING（pip install pyserial）'}")
    ports = available_ports()
    print("串口: " + (", ".join(ports) if ports else "无"))
    for name in ("rfcomm", "bluetoothctl", "hciconfig"):
        path = shutil.which(name)
        print(f"{name}: {path or '未安装/不在 PATH'}")
    rf = Path("/dev/rfcomm0")
    print(f"/dev/rfcomm0: {'存在' if rf.exists() else '不存在'}；"
          f"可读写={'是' if rf.exists() and os.access(rf, os.R_OK | os.W_OK) else '否'}")
    if os.geteuid() == 0:
        print("当前用户: root")
    else:
        print("当前用户: 非 root；rfcomm bind 需要 sudo")
    print("提示：AT 模式需按住 KEY/EN 上电（慢闪）；正常 SPP 连接为快闪。")
    return 0


def cmd_at_scan(args) -> int:
    require_pyserial()
    bauds = [int(x) for x in args.bauds.split(",") if x.strip()]
    print(f"扫描 {args.port}，波特率 {bauds}，超时 {args.timeout}s …")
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
                    marker = "OK" if "OK" in text.upper() else ("ERROR" if "ERROR" in text.upper() else "有回显")
                    print(f"[{baud} {name}] {marker}: {raw.hex(' ')} | {text!r}")
                    found.append((baud, name, marker, text))
                    if "OK" in text.upper():
                        break
        finally:
            ser.close()
    if not found:
        print("没有响应。检查：TX/RX 交叉、KEY 拉高/按住、慢闪、5V 供电、端口。")
        return 1
    print("候选：")
    for baud, ending, marker, _ in found:
        print(f"  - {baud} baud，行结束符 {ending}，{marker}")
    print("下一步：python3 host/bluetooth/btctl.py at-console --port ... --baud 38400")
    return 0


def cmd_at_console(args) -> int:
    require_pyserial()
    try:
        ser = open_serial(args.port, args.baud, timeout=0.1)
    except RuntimeError as exc:
        print(f"错误: {exc}")
        return 1

    def reader():
        while True:
            try:
                if ser.in_waiting:
                    data = ser.read(ser.in_waiting)
                    print(data.decode("utf-8", errors="replace"), end="", flush=True)
                else:
                    time.sleep(0.02)
            except Exception:
                return

    threading.Thread(target=reader, daemon=True).start()
    print(f"已连接 {args.port} @ {args.baud}；输入 AT 指令，exit 退出。")
    try:
        while True:
            line = input("AT> ").strip()
            if line.lower() in ("exit", "quit"):
                break
            if not line:
                continue
            ser.write((line + "\r\n").encode())
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        ser.close()
    return 0


def cmd_configure(args) -> int:
    plan = [
        f"AT（握手）",
        f"AT+ROLE={args.role}",
        f"AT+UART={args.target_baud},0,0",
        f"AT+NAME={args.name}",
        f"AT+PSWD={args.pin}",
    ]
    # 先校验参数（含 dry-run），防止非法参数在打开串口后才报错泄漏句柄或注入 AT 命令
    if not args.name or len(args.name) > 32 or any(ord(c) < 32 or ord(c) > 126 for c in args.name):
        raise ValueError("--name 必须为 1..32 位可见 ASCII 字符且不含控制符")
    if not (len(args.pin) == 4 and args.pin.isdigit()):
        raise ValueError("--pin 必须为 4 位数字")
    if args.target_baud <= 0:
        raise ValueError("--target-baud 必须 > 0")

    print(f"端口 {args.port} @ AT 波特率 {args.at_baud}")
    print("将写入以下配置（持久化到模块）：")
    for item in plan:
        print("  " + item)
    if not args.apply:
        print("dry-run：未写入。确认后加 --apply。")
        return 0
    require_pyserial()
    try:
        ser = open_serial(args.port, args.at_baud, timeout=0.5)
    except RuntimeError as exc:
        print(f"错误: {exc}")
        return 1

    ok = True
    try:
        resp = at_send(ser, "AT")
        print(f"AT -> {resp!r}")
        if "OK" not in resp.upper():
            print("握手失败：确认 AT 模式（慢闪）、38400 波特率、TX/RX 交叉。")
            return 1
        for cmd in (f"AT+ROLE={args.role}", f"AT+UART={args.target_baud},0,0",
                    f"AT+NAME={args.name}", f"AT+PSWD={args.pin}"):
            resp = at_send(ser, cmd)
            status = "OK" if "OK" in resp.upper() else "FAIL"
            print(f"{cmd} -> {status}: {resp!r}")
            ok = ok and status == "OK"
        print("回读：")
        for query in ("AT+ROLE?", "AT+UART?", "AT+NAME?", "AT+PSWD?"):
            print(f"  {query} -> {at_send(ser, query)!r}")
    finally:
        ser.close()

    print("完成。" if ok else "部分写入失败，请检查模块固件/AT 指令差异。")
    print("请断电、松开 KEY/EN，再上电；正常 SPP 模式 LED 应快闪。")
    print("然后：python3 host/bluetooth/btctl.py bind --mac <MAC> --apply")
    return 0 if ok else 1


def run_rfcomm(commands: list[list[str]], apply: bool, ignore_first_failure: bool = False) -> int:
    for cmd in commands:
        print("$ sudo " + format_command(cmd))
    if not apply:
        print("dry-run：未执行。确认后加 --apply（需要 root/sudo）。")
        return 0
    for idx, cmd in enumerate(commands):
        try:
            res = subprocess.run(["sudo", *cmd], check=False)
            if res.returncode != 0:
                if idx == 0 and ignore_first_failure:
                    continue
                print(f"执行失败: exit {res.returncode}")
                return 1
        except Exception as exc:
            print(f"执行失败: {exc}")
            return 1
    print("完成。设备通常为 /dev/rfcomm0；用 btctl.py link-test 验证。")
    return 0


def cmd_bind(args) -> int:
    # 干净系统上预先 release 可能报 "No such device"，允许忽略后继续 bind
    return run_rfcomm(rfcomm_plan(args.mac, args.device, args.channel), args.apply, ignore_first_failure=True)


def cmd_unbind(args) -> int:
    return run_rfcomm(rfcomm_unbind_plan(args.device), args.apply)


def cmd_link_test(args) -> int:
    proto = load_protocol()
    require_pyserial()
    try:
        ser = open_serial(args.port, args.baud, timeout=0.05)
    except RuntimeError as exc:
        print(f"错误: {exc}")
        return 1
    seq = args.seq & 0xFF
    frame = proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, seq)
    print(f"TX {frame.hex(' ').upper()}")
    parser = proto.Parser()
    deadline = time.monotonic() + args.timeout
    raw_total = 0
    raw_sample = bytearray()
    last_tx = 0.0
    try:
        ser.reset_input_buffer()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - last_tx >= 0.4:
                try:
                    ser.write(frame)
                    last_tx = now
                except Exception:
                    time.sleep(0.1)
                    continue
            try:
                chunk = ser.read(64)
            except Exception as exc:
                if "readiness to read" in str(exc):
                    time.sleep(0.1)
                    continue
                raise
            if not chunk:
                continue
            raw_total += len(chunk)
            if len(raw_sample) < 128:
                raw_sample.extend(chunk[: 128 - len(raw_sample)])
            for packet in parser.feed(chunk):
                print(f"RX type={packet['type']} dev=0x{packet['dev']:02X} "
                      f"cmd=0x{packet['cmd']:02X} seq={packet['seq']} "
                      f"payload={packet['payload'].hex(' ').upper()}")
                if (packet["type"] == proto.TYPE_RSP
                        and packet["dev"] == proto.DEV_SYSTEM
                        and packet["cmd"] == proto.CMD_SYSTEM_PING
                        and packet["seq"] == seq):
                    result = packet["payload"][0] if packet["payload"] else None
                    name = proto.RESULT_NAMES.get(result, str(result))
                    print(f"PING {name}")
                    return 0 if result == proto.RESULT_OK else 1
    finally:
        ser.close()
    print("超时：没有匹配的 Ping 响应。检查 rfcomm 绑定、波特率、STM32 固件/接线。")
    if raw_total == 0:
        print("RX：0 字节 —— 多半 SPP 未真正连接，或 STM32 未上电/接线不对。")
        print("  试：bluetoothctl → trust/connect MAC；或 sudo rfcomm connect 0；")
        print("  车已上电后 timeout 5 sudo cat /dev/rfcomm0 | xxd")
    else:
        print(f"RX：{raw_total} 字节（有数据但无 Ping RSP，可能波特率/固件/线序）")
        print("  首段 hex:", raw_sample.hex(" ").upper())
    return 1


def cmd_self_test(_args) -> int:
    proto = load_protocol()
    checks: list[tuple[str, bool]] = []
    checks.append(("CRC golden", proto.crc8(b"123456789") == 0xF4))
    checks.append(("Ping golden",
                   proto.encode_request(proto.DEV_SYSTEM, proto.CMD_SYSTEM_PING, 0x2A).hex(" ").upper()
                   == "AA 55 01 01 00 01 2A 00 0C ED"))
    checks.append(("SetReady/SetTelemetry",
                   proto.CMD_SYSTEM_SET_READY == 0x11 and proto.CMD_SYSTEM_SET_TELEMETRY == 0x12))
    checks.append(("MAC normalize", normalize_mac("aa:bb:cc:dd:ee:ff") == "AA:BB:CC:DD:EE:FF"))
    checks.append(("rfcomm plan", rfcomm_plan("AA:BB:CC:DD:EE:FF")[1]
                   == ["rfcomm", "bind", "0", "AA:BB:CC:DD:EE:FF", "1"]))
    ok = True
    for name, passed in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")
        ok = ok and passed
    print("SELF-TEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


# ============================================================================
# CLI
# ============================================================================
def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="HC-05/HC-06 蓝牙工具（AT 配置 + rfcomm 绑定 + STM32 协议 Ping）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--self-test", action="store_true", help="无硬件自检后退出")
    sub = parser.add_subparsers(dest="command")

    p = sub.add_parser("ports", help="列出串口")
    p.set_defaults(func=cmd_ports)

    p = sub.add_parser("doctor", help="检查依赖/设备/权限")
    p.set_defaults(func=cmd_doctor)

    p = sub.add_parser("at-scan", help="扫描 AT 模式波特率与行结束符（只读）")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--bauds", default=DEFAULT_BAUDS)
    p.add_argument("--timeout", type=float, default=0.5)
    p.set_defaults(func=cmd_at_scan)

    p = sub.add_parser("at-console", help="交互 AT 终端")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=38400)
    p.set_defaults(func=cmd_at_console)

    p = sub.add_parser("configure", help="写入 HC-05 角色/波特率/名称/密码")
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--at-baud", type=int, default=38400)
    p.add_argument("--target-baud", type=int, default=115200)
    p.add_argument("--name", default="MySmartCar")
    p.add_argument("--pin", default="1234")
    p.add_argument("--role", type=int, choices=(0, 1), default=0)
    p.add_argument("--apply", action="store_true", help="真正写入模块（默认 dry-run）")
    p.set_defaults(func=cmd_configure)

    p = sub.add_parser("bind", help="rfcomm 绑定（默认 dry-run）")
    p.add_argument("--mac", required=True, type=normalize_mac)
    p.add_argument("--device", type=int, default=0)
    p.add_argument("--channel", type=int, default=1)
    p.add_argument("--apply", action="store_true")
    p.set_defaults(func=cmd_bind)

    p = sub.add_parser("unbind", help="释放 rfcomm 绑定（默认 dry-run）")
    p.add_argument("--device", type=int, default=0)
    p.add_argument("--apply", action="store_true")
    p.set_defaults(func=cmd_unbind)

    p = sub.add_parser("link-test", help="通过 SPP 发送 System.Ping")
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
    sys.exit(main())
