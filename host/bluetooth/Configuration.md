# HC-05 / HC-06 蓝牙配置与连接指南

本目录的 canonical 工具是 [`btctl.py`](btctl.py)；旧脚本已移到
[`legacy/`](legacy/) 仅作历史参考。`btctl.py` 覆盖：

```text
ports       列出串口
doctor      检查 pyserial / rfcomm / bluetoothctl / /dev/rfcomm0 / 权限
at-scan     USB-TTL 直连模块，扫描 AT 波特率与行结束符（只读）
at-console  交互 AT 终端
configure   写入 ROLE/UART/NAME/PSWD（默认 dry-run，--apply 才写）
bind        生成/执行 rfcomm 绑定（默认 dry-run，--apply 才执行 sudo）
unbind      释放 rfcomm 绑定
link-test   通过 /dev/rfcomm0 发 System.Ping，验证 SPP + STM32 固件
--self-test 无硬件自检
```

## 1. 目标参数

| 参数 | 建议值 | 说明 |
|------|--------|------|
| 角色 | Slave（0） | 手机/树莓派作为主机连接 |
| 通信波特率 | 115200 | 与 STM32 UART1 一致 |
| 名称 | `MySmartCar` | 可改，`configure --name` |
| 配对密码 | `1234` | 可改，`configure --pin` |
| AT 波特率 | 38400 | HC-05 AT 模式常见值；用 `at-scan` 确认 |
| 通道 | 1 | HC-05 SPP 通常为 channel 1 |

## 2. 接线

### 2.1 AT 模式（USB-TTL 直连模块）

```text
HC-05        USB-TTL
VCC    →     5V（模块板上若有 3.3V 稳压，按模块要求）
GND    →     GND
TXD    →     RXD
RXD    →     TXD
KEY/EN →     3.3V/5V（或按住模块按钮）
```

必须交叉 TX/RX、共地；KEY 拉高或按住按钮后**重新上电**，LED 慢闪
（约 2 秒一次）才表示进入 AT 模式。正常 SPP 模式是快闪。

### 2.2 上车（STM32）

```text
HC-05        STM32F103C8T6
VCC    →     5V（电源模块；不要从 MCU 3.3V 给舵机/蓝牙大电流）
GND    →     GND
TXD    →     PA10（UART1 RX）
RXD    →     PA9（UART1 TX）
```

HC-05 的 TX 接 MCU 的 RX，RX 接 MCU 的 TX；UART1 115200 8N1。

## 3. 先诊断

```bash
python3 -m pip install pyserial   # at-scan/at-console/configure/link-test 依赖
python3 host/bluetooth/btctl.py doctor
python3 host/bluetooth/btctl.py ports
```

`doctor` 会给出 pyserial、`rfcomm`、`bluetoothctl`、`/dev/rfcomm0` 和
权限状态。Linux 下 `rfcomm bind` 需要 root；AT 串口通常需要把用户加入
`dialout` 组（`sudo usermod -aG dialout "$USER"`，重新登录生效）。

## 4. 找到 AT 波特率

```bash
python3 host/bluetooth/btctl.py at-scan --port /dev/ttyUSB0
```

工具会依次尝试 38400/9600/115200/... 与 CRLF/CR/LF/无结束符，打印原始
Hex 和文本。只读，不修改模块。找到 `OK` 的波特率后：

```bash
python3 host/bluetooth/btctl.py at-console --port /dev/ttyUSB0 --baud 38400
```

在提示符输入 `AT`、`AT+VERSION?`、`AT+ROLE?` 等；`exit` 退出。

## 5. 写入配置（持久化，需显式 --apply）

先 dry-run 看计划：

```bash
python3 host/bluetooth/btctl.py configure --port /dev/ttyUSB0
```

确认后：

```bash
python3 host/bluetooth/btctl.py configure \
  --port /dev/ttyUSB0 \
  --at-baud 38400 \
  --target-baud 115200 \
  --name MySmartCar \
  --pin 1234 \
  --role 0 \
  --apply
```

工具会发 `AT` 握手，然后写 `AT+ROLE`、`AT+UART=115200,0,0`、`AT+NAME`、
`AT+PSWD`，并回读 `AT+ROLE?`/`AT+UART?`/`AT+NAME?`/`AT+PSWD?`。写入
会持久化到模块，必须断电、松开 KEY/EN 再上电；之后 LED 应为快闪。

> 若模块固件对 `AT+PSWD` 要求带引号（部分克隆），先用 `at-console`
> 手动确认命令格式，再按模块手册调整。

## 6. 绑定为 Linux 串口

正常上电（快闪）后，在 Linux 上绑定 SPP：

```bash
# 默认只打印命令，不执行
python3 host/bluetooth/btctl.py bind --mac AA:BB:CC:DD:EE:FF

# 真正执行（内部调用 sudo rfcomm release/bind）
python3 host/bluetooth/btctl.py bind --mac AA:BB:CC:DD:EE:FF --apply
```

默认设备为 `rfcomm0`、通道 1；可用 `--device 1 --channel 1`。释放：

```bash
python3 host/bluetooth/btctl.py unbind --device 0 --apply
```

绑定后串口通常是 `/dev/rfcomm0`。手机/树莓派首次连接需先配对；若改过
名称/密码，先在系统蓝牙设置里删除旧配对再重新配对。

## 7. 验证链路（不驱动电机）

```bash
python3 host/bluetooth/btctl.py link-test --port /dev/rfcomm0
```

它发送 `System.Ping`，等待固件 RSP，打印结果码。`PING OK` 表示
HC-05 → STM32 UART1 → 协议应答链路正常；不表示电机/安全功能已验证。

然后启动上位机：

```bash
python3 host/desktop/main.py --port /dev/rfcomm0
```

UART 驾驶仍需在界面显式“启用 UART 驾驶”（Link + Armed），每 150ms
续期；PS2 随时可接管。

## 8. 常见问题

| 现象 | 检查 |
|------|------|
| `at-scan` 无响应 | TX/RX 是否交叉；KEY 是否拉高并重新上电；是否慢闪；5V 供电；端口是否选对 |
| 有回显但不是 `OK` | 波特率/行结束符不对；用 `at-console` 手动发 `AT` 观察 |
| `configure` 某条 FAIL | 克隆固件指令差异；先 `AT+VERSION?` 查固件；用 `at-console` 逐条确认 |
| 改完手机搜不到 | 断电重启；删除旧配对；确认角色为 Slave、名称/密码已回读 |
| `rfcomm bind` 失败 | 需要 root；蓝牙服务是否运行；先 `unbind` 再 bind；MAC/通道是否正确 |
| `/dev/rfcomm0` 打开失败 | 是否绑定成功；用户是否在 `dialout` 组；是否被其他程序占用 |
| `link-test` 超时 | 波特率是否 115200；STM32 是否上电/烧录；TX/RX 是否交叉；固件是否响应 Ping |
| 数据乱码 | 模块/固件波特率不一致；AT 模式和 SPP 模式波特率不同，配置后必须重新上电 |

## 9. 安全边界

- `configure` 会持久化修改模块；默认 dry-run，只有 `--apply` 才写。
- `bind/unbind` 默认只打印命令；`--apply` 才调用 `sudo`，不自动改系统。
- `link-test` 只发 Ping，不发送驱动/调参命令；车辆运动仍由
  `host/desktop` 的显式 Link+Armed 控制。
- 旧脚本 `legacy/` 硬编码端口且会直接写模块，不再作为使用入口。
