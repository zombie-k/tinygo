# 双车固件

两辆 PCB V2 小车（STM32F103C8T6 / bluepill）共用 `firmware/internal` 的分层
实现：

- `firmware/internal/control` — 纯控制逻辑（模式、安全、PID、避障、权限），可 host 测试。
- `firmware/internal/comm` — 协议请求 → 应答/动作。
- `firmware/internal/drivers` — motor / tracking / encoder / dwt / ps2 / ultrasonic / mpu6050 / oled / servo。
- `pkg/protocol` — UART 帧编解码、遥测、mailbox；`pkg/textfmt` — 无依赖整数格式化。
- `firmware/compilecheck` — 内部包编译检查（`go`/TinyGo 均可），不烧录。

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

- 单 10ms 主循环；PS2 50ms、超声 50ms、编码器 100ms、遥测 100ms；OLED
  250ms 重绘、20ms 最多刷一页。
- 所有 I2C/UART 写都在主循环；UART RX goroutine 只解析并入 mailbox。
- 上电未接 PS2 不算 failsafe，仅保持 disarmed；SELECT 始终急停，START 在
  非 Link 下 arm/disarm。
