# TinyGo STM32 车队（`cursor/tinygo_refactor`）

自研 PCB + STM32F103C8T6。扁平共享驱动 + 薄车入口；PS2 / OLED（DMA）/ DWT
等已板测路径保留在 `firmware/driver/*`。`board.Akeman` 与 `board.Arcade`
引脚相同（Tracking5=PC14）。

## 正式入口

| 入口 | 说明 |
|------|------|
| `firmware/app/akeman` | Manual/Line/Auto/Link；Ackermann+转向舵机；MPU；IR；编码器 |
| `firmware/app/arcade` | Manual/Line/Link；差速；无 MPU/转向舵机 |
| `firmware/app/tt` | Manual/Line/Auto/Link；差速 TT；开环；MPU；IR；无编码器/转向舵机 |
| `firmware/app/follow` | 行人跟随差速；俯仰云台；水平锁中 |

## 目录

```
firmware/app/{akeman,arcade,follow,tt}  装配 + 主循环（package main）
firmware/board               引脚 + DisableJTAG
firmware/control             混控/PID/安全/模式（纯包，可 go test）
firmware/comm                协议 → Action（纯包）
firmware/driver/*            motor ps2 oled dwt servo sonar line …
                             encoder mpu6050 i2cbus
firmware/examples/*          单外设实机冒烟（非生产入口）
pkg/protocol                 帧/CRC/遥测（固件+主机共用）
host/desktop                 canonical 上位机；host/ioctl 等 CLI
legacy/                      旧 app/pkg/sensor 快照
```

## 构建 / 烧录（TinyGo 0.44 + 清 CGO）

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/akeman
./scripts/flash.sh ./firmware/app/arcade
./scripts/flash.sh ./firmware/app/tt

# 冒烟示例（目录路径，不要指到 main.go）
./scripts/flash.sh ./firmware/examples/ps2
./scripts/flash.sh ./firmware/examples/oled
./scripts/flash.sh ./firmware/examples/servo_ps2
```

```bash
go test ./pkg/protocol ./pkg/textfmt ./firmware/control ./firmware/comm \
  ./firmware/driver/motor ./firmware/driver/ps2 ./firmware/driver/servo \
  ./firmware/driver/sonar ./firmware/driver/line ./firmware/driver/i2cbus
go run ./host/ioctl -port /dev/ttyUSB0 -ping -listen 3s
```

文档索引见 [`docs/README.md`](docs/README.md)。

## 相对来源

| 保留自 bak（`ps2-oled-example-184a`） | 参考自 tinygo-claude |
|--------------------------------------|----------------------|
| `driver/ps2`（原 `pkg/remote/playstation.go`） | 目录分层、`pkg/protocol`、TB6612、host 思路 |
| `driver/oled` + `i2cbus`（原 oleddma） | 遥测 16B 语义、命令表 |
| `driver/dwt` + `driver/sonar` DWT 测距 | — |
| AkeMan 避障状态机思路 | **未**照搬旧 `firmware/examples/*` 为生产入口 |

电机统一 **TB6612FNG**（默认 **1kHz** PWM，STBY 硬件上拉；板测 20kHz 会挂）。
OLED 仅 DMA 路径（`driver/oled`）；已删除会卡死的阻塞轮询实现。
