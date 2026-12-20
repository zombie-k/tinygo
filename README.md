# TinyGo STM32 车队（`gemini/tinygo_refactor_v1`）

自研 PCB + STM32F103C8T6。扁平共享驱动 + 编译期 `control.Caps` 裁剪单底座（`firmware/internal/apprun`）+ 薄车入口；PS2 / OLED（DMA）/ DWT 等已板测路径保留在 `firmware/driver/*`。全车共用 `board.PCB`（`Tracking5 = PC14`）。

## 正式入口

全仓收口为两套全功能固件（同一块 `board.PCB`，同一套 `apprun` 底座，唯一核心差异为是否启用前轮转向舵机 `CAP_STEER_SERVO`）；视觉跟随回归为任意车型的 `MODE_OFFBOARD + CAP_GIMBAL` 组合能力，不再维护独立 `follow` 固件：

| 入口 | 说明 |
|------|------|
| `firmware/app/akeman` | 全外设能力：阿克曼 + 前轮转向舵机 ch0（RC 静止可按 `R2` 切差速 `STEER_ARCADE`）+ 编码器闭环 + MPU6050 IMU + 五路循迹 + 自动避障 + 二维云台（ch2 Yaw / ch3 Pitch）+ 超声扫描舵机（ch1）+ Offboard 防撞门控；上电 `MODE_RC`；IWDG 2.5s |
| `firmware/app/arcade` | 除前轮转向舵机（`CAP_STEER_SERVO` 编译期 DCE 裁剪）外的全部外设能力：差速混控 + 编码器闭环（默认 `Enabled=true`，可经 `CMD_CHASSIS_SET_CLOSED_LOOP(0)` 动态切开环兼容无编码器底盘）+ MPU6050 IMU（含航向保持）+ 五路循迹 + 自动避障 + 二维云台（ch2/ch3）+ 超声扫描舵机（ch1）+ Offboard 防撞门控；上电 `MODE_RC`；IWDG 2.5s |

## 目录

```text
firmware/app/{akeman,arcade} 声明式薄车入口（仅 config.go + main.go，编译期常量 caps 传给 apprun.App.Run）
firmware/internal/apprun     双车共享运行时单底座：app.go(App/AppSpec/IWDG 2.5s)、peripherals.go、oled_ui.go(统一8行排版)、32B 有界 UART RX、DrainMailboxWithStop(5槽零覆写)、PS2 指数退避恢复、SonarServo、I2C1 SWRST 自愈
firmware/board               唯一引脚与 PCA9685 舵机通道表 board.PCB（ch0转向/ch1声呐/ch2云台Yaw/ch3云台Pitch）+ DisableJTAG + STM32 IWDG 硬件看门狗
firmware/control             正交转向策略/PID/速度环/二维云台/安全(Arm/Disarm/Stop)/模式/避障(32位硬件SDIV)/统一 Offboard 防撞门控（纯包，可 go test）
firmware/comm                按域拆分（batch.go/system.go/chassis.go/actuators.go），防武装劫持与 Stop-wins 批隔离
firmware/driver/*            motor ps2 oled dwt servo sonar line encoder mpu6050 i2cbus(EnterControl 硬件空闲等待与自愈)
firmware/examples/*          单外设实机冒烟（含 watchdog_dma / motor_calib / speed_pid_tune）
pkg/{protocol,relay,transport} 跨端共享库：schema.json 代码生成（commands_gen.go / protocol_gen.py）、中继 UDP（槽位复用平铺重组器）、纯 Go 统一传输层
edge/agent                   树莓派边缘车端中枢（模式 C 独立运行 / 模式 B 中继 + 白名单仲裁 + Fail-Closed 遥测看门狗 + 可选 `-tags ort` 视觉插件）
host/{desktop,ioctl,gamepad,bluetooth}  PC 上位机：唯一原生 Qt 地面站（dashboard_qt.py + demo_sim.py + ui/，异步写队列与急停优先通道）、CLI、手柄与蓝牙工具
vision/follow                视觉跟踪算法库 + cmd/preview（PC 可视化调试）+ cmd/simstep（纯 Go NDJSON 真相源步进器）
vision/sim/{sim3d.py,sim3d.html}  Python 版（直连 Go simstep，零重复控制律）+ 浏览器版 3D 闭环仿真器
legacy/                      旧 app/pkg/sensor 快照
```

## 构建 / 烧录（TinyGo 0.44 + 清 CGO）

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/akeman
./scripts/flash.sh ./firmware/app/arcade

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
| `driver/oled` + `i2cbus`（`EnterControl` 抢占 + 硬件 STOP/BUSY 等待与 SWRST 自愈） | 遥测 24B（兼容 16B v1）语义、命令表 |
| `driver/dwt` + `driver/sonar` DWT 测距 | — |
| AkeMan 避障状态机思路 | **未**照搬旧 `firmware/examples/*` 为生产入口 |

电机统一 **TB6612FNG**（默认 **20kHz** PWM，STBY 硬件上拉；需先执行 `scripts/patch-tinygo-f103-tick.sh` 将 TinyGo 系统节拍从 TIM4 迁至 TIM1）。两套固件统一使用 4KB 主栈 target（`targets/bluepill-4k.json`）。
OLED 仅 DMA 路径（`driver/oled`，带 100ms 墙钟卡死 abort 回退）；控制事务统一经 `i2cbus.EnterControl/LeaveControl` 抢占 OLED 并等待物理 STOP/BUSY 空闲，卡死自动触发 `I2C1.SWRST` + 9-clock 恢复。
