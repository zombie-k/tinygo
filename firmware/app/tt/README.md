# TT 固件

与 AkeMan 同一自研 PCB（Tracking5=PC14）+ STM32F103C8T6。两轮 TT 马达、
无编码器、无前轮转向舵机：差速混控 + 开环 PWM；外设含五路循迹、HC-SR04
（扫描舵机）、前向 IR、MPU6050、PS2、OLED。上电默认 Manual，支持
Line / Auto / Link。

## 相对 AkeMan 的差异

| 项 | TT |
|----|-----|
| `Chassis` | `CHASSIS_ARCADE` |
| `HasSteeringServo` | false（不写 PCA9685 ch0） |
| `Speed.Enabled` | false（开环） |
| 编码器 | 不初始化 TIM2/TIM3 |
| 引脚 | `board.Akeman`（与 Arcade 相同） |

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 启动、单 10ms 循环、UART RX goroutine |
| `config.go` | `control.Config`、周期常量 |
| `io.go` | 外设构造、`ReadInputs`/`ApplyDrive`/遥测/显示 |
| `ui.go` | 8 行 OLED |
| `uart.go` | 收包 mailbox |

## 构建 / 烧录

```bash
./scripts/build-cars.sh
./scripts/flash-tt.sh
# 或
./scripts/flash.sh ./firmware/app/tt
```

## 手柄

与 AkeMan 相同：START arm/disarm，SELECT 急停，L1/L2 Manual/Line，
Square Auto，Triangle/Cross 调 level。左摇杆 X 差速转向，左摇杆 Y 扫超声舵机。
