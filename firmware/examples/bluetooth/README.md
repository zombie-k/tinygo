# examples/bluetooth — HC-05 ↔ UART1 链路冒烟

固件在 **UART1（PA9/PA10）** 上应答 `System.Ping`；状态显示在 OLED。  
**不占新引脚**：蓝牙模块占用的就是本来接 USB-TTL/上位机的那对串口线。

上位机工具：`host/bluetooth/btctl.py`（详见 `host/bluetooth/Configuration.md`）。

## 接线

| HC-05 | STM32 |
|-------|-------|
| TXD | PA10（UART1 RX） |
| RXD | PA9（UART1 TX） |
| GND | GND |
| VCC | 5V（按模块板；勿用 MCU 3.3V 灌大电流） |

OLED 仍为 I2C1 PB6/PB7 @0x3C（无 USB 串口时靠屏看状态）。

## 烧录

```bash
./scripts/flash.sh ./firmware/examples/bluetooth
```

## host/bluetooth 能不能配对？

**能协助完整链路，但「配对」本身是系统蓝牙栈的事**：

1. **模块首次 AT 配置**（改 115200 / Slave / 名/密码）通常要 USB-TTL 进 AT 模式  
   （`btctl.py at-scan` / `configure --apply`）。CH340 没到时：若模块出厂已是  
   115200+Slave，可跳过；否则先用手机/别的电脑配对试连，或等 CH340。
2. **手机/电脑配对**：系统蓝牙设置输入 PIN（默认常 `1234`），不是 `btctl` 代劳。
3. **Linux 绑定串口**：`btctl.py bind --mac AA:BB:CC:DD:EE:FF --apply` → `/dev/rfcomm0`
4. **验证到 MCU**：烧本例后  
   `python3 host/bluetooth/btctl.py link-test --port /dev/rfcomm0`  
   期望 `PING OK`；OLED 上 `ping=` 会增加。

之后可用 `host/desktop/main.py --port /dev/rfcomm0`（需烧生产固件才有完整驾驶）。

## 预期（本例）

| 现象 | 含义 |
|------|------|
| OLED `BT link` + `up=` 增加 | 固件在跑 |
| `link-test` 打印 `PING OK` | SPP + UART1 + 协议应答通 |
| OLED `ping=` 递增 | 收到并应答了 Ping |
| LED 随 RX 翻转 | 总线上有字节 |

## 常见坑

- TX/RX 未交叉、未共地、模块仍是 AT 慢闪（未松开 KEY 断电）
- 模块波特率 ≠ 115200
- `rfcomm bind` 未 sudo / 未配对 / MAC 错
- 只配对不 bind：没有 `/dev/rfcomm0`，桌面/link-test 打不开口
