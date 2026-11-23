# 双车固件

两辆 PCB V2 小车（STM32F103C8T6 / bluepill）共用 `firmware/internal` 的分层
实现：

- `firmware/internal/control` — 纯控制逻辑（模式、安全、PID、避障、权限、编码器速度环），可 host 测试。
- `firmware/internal/comm` — 协议请求 → 应答/动作（含速度环 0x05–0x07）。
- `firmware/internal/drivers` — TB6612 motor / tracking / encoder / dwt / ps2 / ultrasonic / mpu6050 / OLED DMA / servo。
- `pkg/protocol` — UART 帧编解码、遥测、mailbox；`pkg/textfmt` — 无依赖整数格式化。
- `firmware/examples/*` — 8 个可单独 `tinygo flash` 的单外设示例（见
  [`examples/README.md`](examples/README.md)），不参与两车生产构建。

## 构建 / 烧录

```bash
# AkeMan（完整车）
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo flash -target=bluepill ./firmware/akeman

# Arcade（简易车）
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
tinygo flash -target=bluepill ./firmware/arcade
```

串口均为 UART1 @ 115200。

最终实测尺寸（预算 Flash 63,000B / RAM 12,288B）：

| 固件 | Flash | RAM（bss） | Flash 余量 |
|------|------:|-----------:|-----------:|
| AkeMan | 37,368B | 4,316B | 25,632B |
| Arcade | 33,864B | 4,316B | 29,136B |

`-size short` 不计 TinyGo 堆上的 OLED `Device`（约 2.1KB）；实际 RAM 估算
约 6.4KB。

## 两车差异

| 项目 | AkeMan | Arcade |
|------|--------|--------|
| 转向 | 差速 + 转向舵机（PCA9685 ch0） | 纯 Arcade 混控，无转向舵机 |
| IMU | MPU6050（yaw） | 无 |
| 前向红外 | 有（左右） | 无 |
| 自动避障 | 支持（Auto 模式） | 关闭（`AllowAuto=false`） |
| 默认模式 | Manual | Tracker |
| Tracking5 | PC1 | PC14 |
| Link（上位机驾驶） | 可配置 | 启用（`AllowLink=true`） |
| 超声舵机 | PCA9685 ch1 | PCA9685 ch1 |

其余引脚、电机、编码器、超声、PS2、OLED 相同，详见
`firmware/internal/board`。

## 共同行为

- 单 10ms 主循环，两车都用 `time.Sleep` 截止时间网格；PS2/超声/编码器+
  速度环 50ms、遥测 100ms；OLED 250ms 重绘、50ms 最小整帧 DMA 间隔。
- 电机为 TB6612FNG（默认 20kHz、STBY 可选）；闭环默认开启，`MaxPulses`
  必须实车标定。
- 所有 I2C/UART 写都在主循环；UART RX goroutine 只解析并入 mailbox；
  OLED DMA 在途时其他 I2C 事务先查 `hw.i2cBusy()`。
- 上电未接 PS2 不算 failsafe，仅保持 disarmed；SELECT 始终急停，START 在
  非 Link 下 arm/disarm。
- Link 超时 `LinkTimeoutMs` 默认 500ms，配置 ≤0 仍回退 500ms；进入 Link
  只清 `PS2Lost`，`SetReady(true)` 清全部锁存并 arm。
- Arcade 无转向舵机/IMU：`Steering.*` 与 `IMU.ResetYaw` 返回
  `UNSUPPORTED`；PID 增益 `0..10000`；`SetPulse` 线上 µs 夹到标定范围。
