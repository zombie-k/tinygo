# TinyGo STM32 车队（`gemini/tinygo_refactor_v1`）

自研 PCB + STM32F103C8T6。扁平共享驱动 + 共享运行时（`firmware/internal/apprun`）+ 薄车入口；PS2 / OLED（DMA）/ DWT 等已板测路径保留在 `firmware/driver/*`。`board.Akeman` 与 `board.Arcade` 引脚相同（`Tracking5 = PC14`）。

## 正式入口

| 入口 | 说明 |
|------|------|
| `firmware/app/akeman` | Manual/Line/Auto/Link；Ackermann+转向舵机；MPU；IR；编码器；IWDG 1.5s |
| `firmware/app/arcade` | Manual/Line/Link；差速；无 MPU/转向舵机；IWDG 1.5s |
| `firmware/app/tt` | Manual/Line/Auto/Link；差速 TT；开环；MPU（航向保持 PI）；IR；无编码器/转向舵机；IWDG 1.5s |
| `firmware/app/follow` | 行人跟随差速；二维云台（Pitch ch15 / Yaw ch14）+ 声呐舵机（ch1）；350mm 超声+IR 门控；IWDG 1.5s |

## 目录

```text
firmware/app/{akeman,arcade,follow,tt}  装配 + 主循环（package main）
firmware/internal/apprun     四车共享启动序列、10ms 网格、UART 邮箱、OLED DMA 调度与超声中值滤波
firmware/board               引脚 + DisableJTAG + STM32 IWDG 硬件看门狗
firmware/control             混控/PID/速度环/安全/模式/避障（纯包，可 go test）
firmware/comm                协议 → Action（纯包）
firmware/driver/*            motor ps2 oled dwt servo sonar line encoder mpu6050 i2cbus
firmware/examples/*          单外设实机冒烟（含 watchdog_dma / motor_calib / speed_pid_tune）
pkg/{protocol,relay,transport} 跨端共享库：STM32 串口协议与帧构造（schema.json）、中继 UDP 协议、纯 Go 统一传输层
edge/agent                   树莓派边缘车端中枢（模式 C 独立运行 / 模式 B 中继 + 可选 `-tags ort` 视觉插件）
host/{desktop,ioctl,gamepad,bluetooth}  PC 上位机：唯一原生 Qt 地面站（dashboard_qt.py）、CLI、手柄与蓝牙工具
vision/follow                视觉跟踪算法库 + cmd/preview（PC 可视化调试）
vision/sim/{sim3d.py,sim3d.html}  Python 版 + 浏览器版 3D 闭环仿真器（均支持 -ws 实时桥接）
legacy/                      旧 app/pkg/sensor 快照
```

## 构建 / 烧录（TinyGo 0.44 + 清 CGO）

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/akeman
./scripts/flash.sh ./firmware/app/arcade
./scripts/flash.sh ./firmware/app/tt
./scripts/flash.sh ./firmware/app/follow

# 冒烟示例（目录路径，不要指到 main.go）
./scripts/build-examples.sh
./scripts/flash.sh ./firmware/examples/ps2
./scripts/flash.sh ./firmware/examples/oled
./scripts/flash.sh ./firmware/examples/watchdog_dma
```

## 主机测试、PC 视觉调试与仿真

```bash
# 全量纯 Go + Python 单测与协议一致性检查
./scripts/test.sh
python3 scripts/gen-protocol.py --check

# 上位机自动 PID 调参（支持离线仿真验证或实机串口联动）
python3 host/desktop/autotune.py --simulate

# Ubuntu PC 视觉跟踪可视化调试（不连串口；加 -ws :8765 可实时桥接到 3D 仿真）
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx -ws :8765

# Python 版 3D 闭环仿真（离线或 --bridge 实时联动）
python3 vision/sim/sim3d.py
python3 vision/sim/sim3d.py --bridge http://127.0.0.1:8765

# 浏览器 3D 闭环仿真（离线直接打开或访问 http://127.0.0.1:8765/）
xdg-open vision/sim/sim3d.html
```

文档索引见 [`docs/README.md`](docs/README.md)；STM32 固件可视化流程图导读见 [`docs/stm32-firmware-flow.md`](docs/stm32-firmware-flow.md)。

## 相对来源

| 保留自 bak（`ps2-oled-example-184a`） | 参考自 tinygo-claude |
|--------------------------------------|----------------------|
| `driver/ps2`（原 `pkg/remote/playstation.go`） | 目录分层、`pkg/protocol`、TB6612、host 思路 |
| `driver/oled` + `i2cbus`（原 oleddma） | 遥测 16B 语义、命令表 |
| `driver/dwt` + `driver/sonar` DWT 测距 | — |
| AkeMan 避障状态机思路 | **未**照搬旧 `firmware/examples/*` 为生产入口 |

电机统一 **TB6612FNG**（默认 **20kHz** PWM，STBY 硬件上拉；需先执行 `scripts/patch-tinygo-f103-tick.sh` 将 TinyGo 系统节拍从 TIM4 迁至 TIM1）。
OLED 仅 DMA 路径（`driver/oled`，带 100ms 墙钟卡死 abort 回退）；已删除会卡死的阻塞轮询实现。
