#!/usr/bin/env python3
"""
树莓派 40-pin GPIO 全引脚体检脚本（零第三方依赖，支持 Pi 3B/4B/5/Zero）。

使用前务必先拔掉树莓派 40-pin 排针上的所有杜邦线（保持全部引脚悬空）！
否则输出高低电平时可能与外接电路冲突。

测试项（逐脚遍历 BCM GPIO 2..27）：
  1. 内部上拉输入（INPUT + PULL-UP）读数应为 1；
  2. 内部下拉输入（INPUT + PULL-DOWN）读数应为 0（GPIO2/3 板载 1.8kΩ 物理上拉，读 1 属正常）；
  3. 推挽输出高（OUTPUT HIGH）回读应为 1；
  4. 推挽输出低（OUTPUT LOW）回读应为 0；
  5. 测完自动恢复该引脚原有模式与上下拉，并附带 SoC 温度与欠压/过热状态检查。

用法（在树莓派上执行）：
  sudo python3 scripts/pi-gpio-check.py
  sudo python3 scripts/pi-gpio-check.py --pins 14,15
  sudo python3 scripts/pi-gpio-check.py --uart-loopback /dev/serial0   # 需先短接 TX 与 RX
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import time

# 40-pin 排针全部用户可用 GPIO：(BCM编号, 物理脚号, 常见复用功能, 是否板载物理上拉)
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
    (14, 8, "UART0_TX (默认串口发送)", False),
    (15, 10, "UART0_RX (默认串口接收)", False),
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


def run_cmd(cmd):
    res = subprocess.run(cmd, capture_output=True, text=True)
    return res.returncode, res.stdout.strip(), res.stderr.strip()


class PinCtrlBackend:
    """Bookworm / Pi 4 / Pi 5 内置 pinctrl 后端。"""

    name = "pinctrl"

    def save(self, bcm):
        rc, out, _ = run_cmd(["pinctrl", "get", str(bcm)])
        if rc != 0:
            return None
        # 示例: "14: a0    pu | hi // GPIO14 = TXD0" 或 "17: ip    pd | lo // GPIO17 = input"
        m = re.search(r":\s+(\S+)\s+(\S+)\s+\|\s+(hi|lo)", out)
        if not m:
            return None
        mode, pull, lvl = m.group(1), m.group(2), m.group(3)
        pull_arg = {"pu": "pu", "pd": "pd", "pn": "pn", "--": "pn"}.get(pull, "pn")
        if mode == "op":
            return [mode, "dh" if lvl == "hi" else "dl", pull_arg]
        if mode in ("ip", "no") or re.match(r"^a[0-8]$", mode):
            return [mode, pull_arg]
        return ["ip", pull_arg]

    def restore(self, bcm, state):
        if state:
            run_cmd(["pinctrl", "set", str(bcm)] + state)
        else:
            run_cmd(["pinctrl", "set", str(bcm), "ip", "pn"])

    def set_input(self, bcm, pull):
        # pull: "pu", "pd", "pn"
        rc, _, err = run_cmd(["pinctrl", "set", str(bcm), "ip", pull])
        if rc != 0:
            raise RuntimeError(f"pinctrl set {bcm} ip {pull}: {err}")

    def set_output(self, bcm, high):
        drv = "dh" if high else "dl"
        rc, _, err = run_cmd(["pinctrl", "set", str(bcm), "op", "pn", drv])
        if rc != 0:
            raise RuntimeError(f"pinctrl set {bcm} op {drv}: {err}")

    def read(self, bcm):
        rc, out, err = run_cmd(["pinctrl", "lev", str(bcm)])
        if rc == 0 and out in ("0", "1"):
            return int(out)
        rc, out, err = run_cmd(["pinctrl", "get", str(bcm)])
        if rc != 0:
            raise RuntimeError(f"pinctrl get {bcm}: {err}")
        if "| hi" in out:
            return 1
        if "| lo" in out:
            return 0
        raise RuntimeError(f"无法解析 pinctrl 输出: {out}")


class RaspiGpioBackend:
    """Bullseye / Buster 内置 raspi-gpio 后端。"""

    name = "raspi-gpio"

    def save(self, bcm):
        rc, out, _ = run_cmd(["raspi-gpio", "get", str(bcm)])
        if rc != 0:
            return None
        # 示例: "GPIO 14: level=1 fsel=4 alt=0 func=TXD0 pull=NONE"
        m_alt = re.search(r"alt=(\d+)", out)
        m_func = re.search(r"func=(\S+)", out)
        m_lvl = re.search(r"level=([01])", out)
        m_pull = re.search(r"pull=(\S+)", out)
        pull_map = {"UP": "pu", "DOWN": "pd", "NONE": "pn"}
        pull_arg = pull_map.get(m_pull.group(1), "pn") if m_pull else "pn"
        if m_alt:
            return [f"a{m_alt.group(1)}", pull_arg]
        func = m_func.group(1) if m_func else "INPUT"
        if func == "OUTPUT":
            drv = "dh" if (m_lvl and m_lvl.group(1) == "1") else "dl"
            return ["op", drv, pull_arg]
        return ["ip", pull_arg]

    def restore(self, bcm, state):
        if state:
            run_cmd(["raspi-gpio", "set", str(bcm)] + state)
        else:
            run_cmd(["raspi-gpio", "set", str(bcm), "ip", "pn"])

    def set_input(self, bcm, pull):
        rc, _, err = run_cmd(["raspi-gpio", "set", str(bcm), "ip", pull])
        if rc != 0:
            raise RuntimeError(f"raspi-gpio set {bcm} ip {pull}: {err}")

    def set_output(self, bcm, high):
        drv = "dh" if high else "dl"
        rc, _, err = run_cmd(["raspi-gpio", "set", str(bcm), "op", "pn", drv])
        if rc != 0:
            raise RuntimeError(f"raspi-gpio set {bcm} op {drv}: {err}")

    def read(self, bcm):
        rc, out, err = run_cmd(["raspi-gpio", "get", str(bcm)])
        if rc != 0:
            raise RuntimeError(f"raspi-gpio get {bcm}: {err}")
        m = re.search(r"level=([01])", out)
        if not m:
            raise RuntimeError(f"无法解析 raspi-gpio 输出: {out}")
        return int(m.group(1))


def detect_backend():
    if shutil.which("pinctrl"):
        return PinCtrlBackend()
    if shutil.which("raspi-gpio"):
        return RaspiGpioBackend()
    return None


def print_board_health():
    print("=== 树莓派主板状态 ===")
    if os.path.exists("/proc/device-tree/model"):
        try:
            with open("/proc/device-tree/model", "rb") as f:
                model = f.read().replace(b"\x00", b"").decode("utf-8", errors="ignore").strip()
            print(f"型号: {model}")
        except OSError:
            pass
    if os.path.exists("/sys/class/thermal/thermal_zone0/temp"):
        try:
            with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as f:
                temp_c = int(f.read().strip()) / 1000.0
            warn = "  [警告: 温度偏高，请摸芯片确认是否有引脚内部短路]" if temp_c >= 70.0 else ""
            print(f"SoC 温度: {temp_c:.1f}°C{warn}")
        except (OSError, ValueError):
            pass
    if shutil.which("vcgencmd"):
        rc, out, _ = run_cmd(["vcgencmd", "get_throttled"])
        if rc == 0:
            print(f"电源/节流标志: {out}  (0x0 为正常)")
    print()


def test_one_pin(backend, bcm, has_hw_pullup, settle_s=0.01):
    saved = backend.save(bcm)
    try:
        # 1. 上拉输入
        backend.set_input(bcm, "pu")
        time.sleep(settle_s)
        in_pu = backend.read(bcm)

        # 2. 下拉输入
        backend.set_input(bcm, "pd")
        time.sleep(settle_s)
        in_pd = backend.read(bcm)

        # 3. 输出高并回读
        backend.set_output(bcm, True)
        time.sleep(settle_s)
        out_hi = backend.read(bcm)

        # 4. 输出低并回读
        backend.set_output(bcm, False)
        time.sleep(settle_s)
        out_lo = backend.read(bcm)
    finally:
        backend.restore(bcm, saved)

    issues = []
    if in_pu != 1:
        issues.append("上拉读0(疑对地短路或输入损毁)")
    if not has_hw_pullup and in_pd != 0:
        issues.append("下拉读1(疑对3.3V短路或外接未拔)")
    if out_hi != 1:
        issues.append("输出高回读0(高侧驱动损毁或对地短路)")
    if out_lo != 0:
        issues.append("输出低回读1(低侧驱动损毁或对3.3V短路)")

    return {
        "in_pu": in_pu,
        "in_pd": in_pd,
        "out_hi": out_hi,
        "out_lo": out_lo,
        "ok": len(issues) == 0,
        "issues": issues,
    }


def run_uart_loopback(port, baud):
    print(f"=== 串口回环测试: {port} @ {baud} ===")
    print("提示: 测试前请用一根杜邦线把该串口的 TX 和 RX 短接（例如默认串口短接 Pin 8 与 Pin 10）。")
    try:
        import serial  # type: ignore
    except ImportError:
        print("未安装 pyserial，可先执行: sudo apt install -y python3-serial")
        return 1
    payload = b"RPI-UART-LOOPBACK-TEST-0123456789\n"
    try:
        with serial.Serial(port, baud, timeout=0.5) as ser:
            ser.reset_input_buffer()
            ser.write(payload)
            ser.flush()
            rx = ser.read(len(payload))
    except Exception as e:
        print(f"[FAIL] 打开/读写 {port} 失败: {e}")
        return 1
    if rx == payload:
        print(f"[OK]   {port} 自发自收完全一致 ({len(rx)} 字节)，该串口 TX/RX 正常！")
        return 0
    print(f"[FAIL] {port} 回环失败: 发送 {len(payload)} 字节，收到 {rx!r}")
    print("       请确认已短接 TX↔RX、串口已在 raspi-config 开启且未被 serial-getty 占用。")
    return 1


def parse_pins(spec):
    if not spec:
        return GPIO_PINS
    wanted = set()
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        wanted.add(int(part))
    selected = [p for p in GPIO_PINS if p[0] in wanted]
    if not selected:
        raise ValueError(f"未匹配到有效 BCM 引脚（允许范围 2..27）: {spec}")
    return selected


def main():
    parser = argparse.ArgumentParser(description="树莓派 40-pin GPIO 全引脚健康检查")
    parser.add_argument("--pins", default="", help="仅检测指定 BCM 引脚，逗号分隔，例如 --pins 14,15")
    parser.add_argument("--yes", action="store_true", help="跳过拔线确认提示直接开始检测")
    parser.add_argument("--uart-loopback", default="", help="仅执行指定串口回环测试（如 /dev/serial0 或 /dev/ttyAMA2）")
    parser.add_argument("--baud", type=int, default=115200, help="串口回环测试波特率（默认 115200）")
    args = parser.parse_args()

    print_board_health()

    if args.uart_loopback:
        sys.exit(run_uart_loopback(args.uart_loopback, args.baud))

    if os.geteuid() != 0:
        print("请使用 root 权限运行，例如: sudo python3 scripts/pi-gpio-check.py", file=sys.stderr)
        sys.exit(2)

    backend = detect_backend()
    if backend is None:
        print("未找到 pinctrl 或 raspi-gpio，请确认是在树莓派 Raspberry Pi OS 上运行。", file=sys.stderr)
        sys.exit(2)

    pins = parse_pins(args.pins)

    if not args.yes:
        print("!!! 安全提醒: 开始前请务必拔掉 40-pin 排针上的所有外接杜邦线，让引脚保持悬空 !!!")
        ans = input("确认已拔掉所有外接线并继续? [y/N]: ").strip().lower()
        if ans not in ("y", "yes"):
            print("已取消。")
            sys.exit(0)

    print(f"使用后端: {backend.name}，共检测 {len(pins)} 个 GPIO 引脚...\n")
    print(f"{'BCM':>4} {'Pin':>4} {'PU':>3} {'PD':>3} {'OH':>3} {'OL':>3}  {'结果':<6}  说明 / 功能")
    print("-" * 78)

    failed = []
    for bcm, phys, desc, has_hw_pu in pins:
        try:
            r = test_one_pin(backend, bcm, has_hw_pu)
        except Exception as e:
            failed.append((bcm, phys, desc, [str(e)]))
            print(f"{bcm:>4} {phys:>4}   -   -   -   -  FAIL    {desc} -> 异常: {e}")
            continue
        status = "OK" if r["ok"] else "FAIL"
        pd_str = f"{r['in_pd']}*" if has_hw_pu else str(r["in_pd"])
        detail = desc if r["ok"] else f"{desc} -> {'; '.join(r['issues'])}"
        print(f"{bcm:>4} {phys:>4} {r['in_pu']:>3} {pd_str:>3} {r['out_hi']:>3} {r['out_lo']:>3}  {status:<6}  {detail}")
        if not r["ok"]:
            failed.append((bcm, phys, desc, r["issues"]))

    print("-" * 78)
    print("注: PD 列带 * 表示板载 1.8kΩ 物理上拉（GPIO2/3），下拉时读 1 属正常现象。")
    if not failed:
        print(f"\n全部 {len(pins)} 个 GPIO 引脚体检通过（未发现击穿或短路）！")
        sys.exit(0)

    print(f"\n共发现 {len(failed)} 个异常引脚:")
    for bcm, phys, desc, issues in failed:
        print(f"  - GPIO{bcm} (物理 Pin {phys}, {desc}): {'; '.join(issues)}")
    print("\n说明: 若其他引脚全部 OK 且 SoC 温度正常，主板仍可继续使用（避开异常脚或改用 USB-TTL）。")
    sys.exit(1)


if __name__ == "__main__":
    main()
