# `firmware/examples/` — 核心外设带板硬件冒烟示例

## 1. 职责边界

- **负责**：提供 6 个最小化、相互独立的带板冒烟固件，用于新焊 PCB 首次上电、单外设硬件排障与接线方向核对。
- **不负责**：整车多模式控制或上位机协议联调（请使用 [firmware/app](../app/README.md) 生产固件 + [host/ioctl](../../host/ioctl/README.md)）。

## 2. 目录与示例图谱

| 子目录 | 目标外设与验证内容 | 使用引脚 / 总线 |
| :--- | :--- | :--- |
| `motor/main.go` | TB6612FNG 20 kHz PWM 正转/反转/刹车与编码器极性检查 | `TIM4` (PB8/PB9), PB12–PB15 |
| `servo/main.go` | PCA9685 50 Hz 通道扫描与 `ch0..ch3` 中位/限位验证 | `I2C1` (`0x40`) |
| `mpu6050/main.go` | MPU6050 探测、静止零偏校准与实时 CCW 偏航角串口打印 | `I2C1` (`0x68`) |
| `sonar/main.go` | HC-SR04 EXTI+DWT 非阻塞测距连续串口输出（mm） | `PB10` (Trig), `PB11` (Echo) |
| `ps2/main.go` | PS2 手柄四线软 SPI 握手与摇杆/按键边沿实时串口打印 | `PA2..PA5` + DWT |
| `oled/main.go` | SSD1306 129B 单页 DMA 刷新与 `.rodata` 5×7 字库显示自检 | `I2C1` (`0x3C`) + `DMA1_Ch6` |

## 3. 核心依赖与硬件安全归属

- 全部示例直接复用 `firmware/board.PCB` 与 `firmware/driver/*`，零重复引脚硬编码。
- 电机示例启动前同样先调用 `board.DisableJTAG()` 并拉低方向脚，防止上电微动。
- 示例采用标准 TinyGo `-target=bluepill` 编译（不依赖生产固件的 `bluepill-4k.json` 扩展栈）。

## 4. 硬件冒烟排查流

```mermaid
flowchart LR
  Weld["新板焊接完成"] --> OLED["1. oled / mpu6050 / servo (验 I2C1 总线)"]
  OLED --> Sens["2. sonar / ps2 (验 EXTI 与 DWT)"]
  Sens --> Mot["3. motor 架空验证方向与编码器"]
  Mot --> Prod["4. 烧录 akeman / arcade 生产固件"]
```

## 5. 对外接口与关键不变量

- 串口日志统一输出至 `USART1`（`PA9`/`PA10`，`115200 8N1`）。
- 运行 `motor` 示例前**务必先架空车轮**，确认正转/反转与左右轮极性匹配 `app/*/config.go`。

## 6. 构建、烧录与关联文档

```bash
# 一次编译双车固件 + 全部 6 个带板示例并校验 Flash/RAM 预算
./scripts/build.sh --examples

# 单独烧录指定冒烟示例
./scripts/flash.sh ./firmware/examples/oled
./scripts/flash.sh ./firmware/examples/mpu6050
```

- 硬件接线与排障指南：[docs/hardware.md](../../docs/hardware.md)
- 实车架空/落地验收清单：[docs/verification.md](../../docs/verification.md)
