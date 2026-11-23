# TinyGo STM32 双车（`cursor/tinygo_refactor`）

PCB V2 + STM32F103C8T6。本分支按 **tinygo-claude 分层** 重写入口/协议/上位机，
同时**原样保留** bak 上已板测通过的 PS2、oleddma、DWT 实现。

## 正式入口

| 入口 | 说明 |
|------|------|
| `firmware/akeman` | Manual/Tracker/Auto/Link；Ackermann+转向舵机；MPU；IR；编码器 |
| `firmware/arcade` | Manual/Tracker/Link；差速；无 MPU/转向舵机 |

## 目录

```
firmware/{akeman,arcade}          装配 + 主循环
firmware/internal/board           引脚 + DisableJTAG
firmware/internal/control         混控/PID（纯包）
firmware/internal/comm            协议 → Action
firmware/internal/drivers/*       ps2 / oleddma / dwt / motor(TB6612) / …
pkg/protocol                      帧/CRC/遥测（固件+主机共用）
host/ioctl                        命令行上位机
firmware/examples/{ps2,oleddma}   已测驱动冒烟（不是生产入口）
legacy/                           旧 app/pkg/sensor 快照
```

## 构建 / 烧录（TinyGo 0.44 + 清 CGO）

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/akeman
./scripts/flash.sh ./firmware/arcade

# 冒烟
./scripts/flash.sh ./firmware/examples/ps2
./scripts/flash.sh ./firmware/examples/oleddma
```

```bash
go test ./pkg/protocol ./pkg/textfmt ./firmware/internal/control ./firmware/internal/comm ./firmware/internal/drivers/motor
go run ./host/ioctl -port /dev/ttyUSB0 -ping -listen 3s
```

## 相对来源

| 保留自 bak（`ps2-oled-example-184a`） | 参考自 tinygo-claude |
|--------------------------------------|----------------------|
| `drivers/ps2`（原 `pkg/remote/playstation.go`） | 目录分层、`pkg/protocol`、TB6612、host 思路 |
| `drivers/oleddma` + `i2cbus` | 遥测 16B 语义、命令表 |
| `drivers/dwt` + 超声 DWT 测距 | — |
| AkeMan 避障状态机思路 | **未**照搬 `firmware/examples/*` |

电机统一 **TB6612FNG**（20kHz，STBY 硬件上拉）。
