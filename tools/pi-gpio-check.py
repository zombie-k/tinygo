#!/usr/bin/env python3
"""tools/pi-gpio-check.py — 树莓派 40-pin GPIO 健康检查与串口回环诊断工具（零第三方依赖）。

用法（在树莓派上执行，拔掉外接杜邦线）：
  sudo python3 tools/pi-gpio-check.py
  sudo python3 tools/pi-gpio-check.py --pins 14,15
  sudo python3 tools/pi-gpio-check.py --uart-loopback /dev/serial0
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import time

GPIO_PINS = [
    (2, 3, "I2C1_SDA (板载1.8k上拉)", True),
    (3, 5, "I2C1_SCL (板载1.8k上拉)", True),
    (4, 7, "GPCLK0 / UART3_TX", False),
    (5, 29, "UART3_RX", False),
    (6, 31, "GPIO6", False),
    (7, 26, "SPI0_CE1", False),
    (8, 24, "SPI0_CE0 / UART4_TX", False),
    (9, 21, "SPI0_MISO / UART4_RX", False),
    (10, 19, "SPI0_MOSI", False),
    (11, 23, "SPI0_SCLK", False),
    (12, 32, "PWM0 / UART5_TX", False),
    (13, 33, "PWM1 / UART5_RX", False),
    (14, 8, "UART0_TX", False),
    (15, 10, "UART0_RX", False),
    (16, 36, "GPIO16", False),
    (17, 11, "GPIO17", False),
    (18, 12, "PCM_CLK / PWM0", False),
    (19, 35, "PCM_FS / PWM1", False),
    (20, 38, "PCM_DIN", False),
    (21, 40, "PCM_DOUT", False),
    (22, 15, "GPIO22", False),
    (23, 16, "GPIO23", False),
    (24, 18, "GPIO24", False),
    (25, 22, "GPIO25", False),
    (26, 37, "GPIO26", False),
    (27, 13, "GPIO27", False),
]


def run_cmd(cmd: list[str]) -> tuple[int, str, str]:
    res = subprocess.run(cmd, capture_output=True, text=True)
    return res.returncode, res.stdout.strip(), res.stderr.strip()


class _CliBackend:
    name = ""

    def restore(self, bcm: int, state) -> None:
        run_cmd([self.name, "set", str(bcm)] + (state if state else ["ip", "pn"]))

    def set_input(self, bcm: int, pull: str) -> None:
        rc, _, err = run_cmd([self.name, "set", str(bcm), "ip", pull])
        if rc != 0:
            raise RuntimeError(f"{self.name} set {bcm} ip {pull}: {err}")

    def set_output(self, bcm: int, high: bool) -> None:
        drv = "dh" if high else "dl"
        rc, _, err = run_cmd([self.name, "set", str(bcm), "op", "pn", drv])
        if rc != 0:
            raise RuntimeError(f"{self.name} set {bcm} op {drv}: {err}")


class PinCtrlBackend(_CliBackend):
    name = "pinctrl"

    def save(self, bcm: int):
        rc, out, _ = run_cmd(["pinctrl", "get", str(bcm)])
        m = re.search(r":\s+(\S+)\s+(\S+)\s+\|\s+(hi|lo)", out) if rc == 0 else None
        if not m:
            return None
        mode, pull, lvl = m.group(1), m.group(2), m.group(3)
        pull_arg = {"pu": "pu", "pd": "pd", "pn": "pn", "--": "pn"}.get(pull, "pn")
        if mode == "op":
            return [mode, "dh" if lvl == "hi" else "dl", pull_arg]
        return [mode if (mode in ("ip", "no") or re.match(r"^a[0-8]$", mode)) else "ip", pull_arg]

    def read(self, bcm: int) -> int:
        rc, out, err = run_cmd(["pinctrl", "lev", str(bcm)])
        if rc == 0 and out in ("0", "1"):
            return int(out)
        rc, out, err = run_cmd(["pinctrl", "get", str(bcm)])
        if rc == 0 and ("| hi" in out or "| lo" in out):
            return 1 if "| hi" in out else 0
        raise RuntimeError(f"pinctrl get {bcm}: {err or out}")


class RaspiGpioBackend(_CliBackend):
    name = "raspi-gpio"

    def save(self, bcm: int):
        rc, out, _ = run_cmd(["raspi-gpio", "get", str(bcm)])
        if rc != 0:
            return None
        m_alt = re.search(r"alt=(\d+)", out)
        m_func = re.search(r"func=(\S+)", out)
        m_lvl = re.search(r"level=([01])", out)
        m_pull = re.search(r"pull=(\S+)", out)
        pull_arg = {"UP": "pu", "DOWN": "pd", "NONE": "pn"}.get(m_pull.group(1), "pn") if m_pull else "pn"
        if m_alt:
            return [f"a{m_alt.group(1)}", pull_arg]
        if m_func and m_func.group(1) == "OUTPUT":
            return ["op", "dh" if (m_lvl and m_lvl.group(1) == "1") else "dl", pull_arg]
        return ["ip", pull_arg]

    def read(self, bcm: int) -> int:
        rc, out, err = run_cmd(["raspi-gpio", "get", str(bcm)])
        m = re.search(r"level=([01])", out) if rc == 0 else None
        if not m:
            raise RuntimeError(f"raspi-gpio get {bcm}: {err or out}")
        return int(m.group(1))


def detect_backend():
    if shutil.which("pinctrl"):
        return PinCtrlBackend()
    if shutil.which("raspi-gpio"):
        return RaspiGpioBackend()
    return None


def print_board_health() -> None:
    print("=== 树莓派主板状态 ===")
    if os.path.exists("/proc/device-tree/model"):
        try:
            with open("/proc/device-tree/model", "rb") as f:
                print("型号:", f.read().replace(b"\x00", b"").decode("utf-8", errors="ignore").strip())
        except OSError:
            pass
    if os.path.exists("/sys/class/thermal/thermal_zone0/temp"):
        try:
            with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as f:
                print(f"SoC 温度: {int(f.read().strip()) / 1000.0:.1f}°C")
        except (OSError, ValueError):
            pass
    if shutil.which("vcgencmd"):
        rc, out, _ = run_cmd(["vcgencmd", "get_throttled"])
        if rc == 0:
            print(f"电源/节流标志: {out}")
    print()


def test_one_pin(backend, bcm: int, has_hw_pullup: bool, settle_s: float = 0.01) -> dict:
    saved = backend.save(bcm)
    try:
        backend.set_input(bcm, "pu")
        time.sleep(settle_s)
        in_pu = backend.read(bcm)
        backend.set_input(bcm, "pd")
        time.sleep(settle_s)
        in_pd = backend.read(bcm)
        backend.set_output(bcm, True)
        time.sleep(settle_s)
        out_hi = backend.read(bcm)
        backend.set_output(bcm, False)
        time.sleep(settle_s)
        out_lo = backend.read(bcm)
    finally:
        backend.restore(bcm, saved)

    issues = []
    if in_pu != 1:
        issues.append("上拉读0")
    if not has_hw_pullup and in_pd != 0:
        issues.append("下拉读1")
    if out_hi != 1:
        issues.append("输出高回读0")
    if out_lo != 0:
        issues.append("输出低回读1")
    return {"in_pu": in_pu, "in_pd": in_pd, "out_hi": out_hi, "out_lo": out_lo, "ok": not issues, "issues": issues}


def run_uart_loopback(port: str, baud: int) -> int:
    try:
        import serial  # type: ignore
    except ImportError:
        print("未安装 pyserial")
        return 1
    payload = b"RPI-UART-LOOPBACK-TEST-0123456789\n"
    try:
        with serial.Serial(port, baud, timeout=0.5) as ser:
            ser.reset_input_buffer()
            ser.write(payload)
            ser.flush()
            rx = ser.read(len(payload))
    except Exception as exc:
        print(f"[FAIL] {port}: {exc}")
        return 1
    if rx == payload:
        print(f"[OK] {port} 回环一致 ({len(rx)} 字节)")
        return 0
    print(f"[FAIL] {port} 回环不一致: {rx!r}")
    return 1


def parse_pins(spec: str):
    if not spec:
        return GPIO_PINS
    wanted = {int(p.strip()) for p in spec.split(",") if p.strip()}
    selected = [p for p in GPIO_PINS if p[0] in wanted]
    if not selected:
        raise ValueError(f"未匹配有效 BCM 引脚: {spec}")
    return selected


def main() -> int:
    ap = argparse.ArgumentParser(description="树莓派 40-pin GPIO 体检与串口回环工具")
    ap.add_argument("--pins", default="")
    ap.add_argument("--yes", action="store_true")
    ap.add_argument("--uart-loopback", default="")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    print_board_health()
    if args.uart_loopback:
        return run_uart_loopback(args.uart_loopback, args.baud)
    if os.geteuid() != 0:
        print("请使用 root 权限运行: sudo python3 tools/pi-gpio-check.py", file=sys.stderr)
        return 2
    backend = detect_backend()
    if backend is None:
        print("未找到 pinctrl 或 raspi-gpio", file=sys.stderr)
        return 2
    pins = parse_pins(args.pins)
    if not args.yes and input("确认已拔掉 40-pin 外接线? [y/N]: ").strip().lower() not in ("y", "yes"):
        return 0

    failed = []
    for bcm, phys, desc, has_hw_pu in pins:
        try:
            r = test_one_pin(backend, bcm, has_hw_pu)
        except Exception as exc:
            failed.append((bcm, phys, desc, [str(exc)]))
            print(f"GPIO{bcm:>2} (Pin {phys:>2}) FAIL: {exc}")
            continue
        status = "OK" if r["ok"] else "FAIL"
        print(f"GPIO{bcm:>2} (Pin {phys:>2}) PU={r['in_pu']} PD={r['in_pd']} OH={r['out_hi']} OL={r['out_lo']} {status} {desc}")
        if not r["ok"]:
            failed.append((bcm, phys, desc, r["issues"]))
    return 0 if not failed else 1


if __name__ == "__main__":
    raise SystemExit(main())
