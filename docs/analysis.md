# STM32F103 双车项目代码分析报告

- 日期：2026-11-22（2026-11-23 补充驱动层重写：TB6612 + OLED DMA）
- 分析对象：重构前基线 `ab1ee67` 与重构后最终实现（final fix wave `ea600e2` + 2026-11-22 闭环/DWT/归档补充 + 2026-11-23 驱动层重写）
- 入口：`app/stm32/akeman`、`app/stm32/arcade`
- 目标硬件：STM32F103C8T6（Blue Pill，72MHz，64KB Flash / 20KB RAM）
- 验证状态：两车编译、73 项纯逻辑单元测试（drivers 17 + 原 56）、上位机语法检查与 `host/desktop --self-test` 已执行；**实车验证与 GUI 界面手动验证尚未执行**，见 `docs/verification.md` 与 `docs/known-limitations.md`。

本报告以“重构前的问题”和“最终代码的事实”两条线并行记录：第 4 节列出重构前问题及分级，第 8 节给出每条问题对应的任务编号与目标行为。文中描述的“当前实现”指重构后的活跃代码；重构基线之后又在 2026-11-22 增加了编码器闭环、arcade DWT 调度与 `archive/` 归档（见第 10 节），不引用旧计划中已废止的中间方案。

---

## 1. 系统概述

### 1.1 机械结构与控制链路

两台车共用同一块 STM32F103C8T6 主板、同一套 TB6612FNG 双路电机驱动、同一套 PCA9685 舵机驱动、5 路循迹、HC-SR04 超声波、PS2 手柄、SSD1306 OLED、UART1 与增量编码器，但底盘结构和传感器配置不同。硬件驱动统一在根目录 `drivers/`，旧 `sensor/*`、`pkg/remote`、`pkg/display` 已归档。

| 项目 | akeman（阿克曼） | arcade（差速） |
|---|---|---|
| 底盘结构 | 前轮转向 + 后轮左右双电机差速 | 左右轮独立驱动，无转向舵机 |
| 转向执行 | PCA9685 通道 0 驱动前轮舵机（1.166–1.833ms） | 仅靠左右轮差速 |
| 电机执行 | TB6612FNG 双路，TIM4 PWM，PB8/PB9，方向 PB15/PB14/PB13/PB12，20kHz，STBY 可选 GPIO | 同左 |
| 超声波舵机 | PCA9685 通道 1（0.5–2.5ms，0–180°） | 同左（通道 0 未使用） |
| 红外避障 | 2 路（PC15 左、PB1 右，上拉、低有效） | 无 |
| IMU | MPU6050（I2C 0x68，垂直安装使用 Y 轴） | 无 |
| 循迹 | 5 路（PA15/PB3/PB4/PB5/PC1） | 5 路（PA15/PB3/PB4/PB5/PC14，第 5 路不同） |
| 自动避障 | 支持（Square 进入） | 不支持 |
| 模式 | Manual / Tracker / Auto / Link | Manual / Tracker / Link |
| 调度实现 | DWT 周期计数器 10ms 节拍，1ms 轮询；DWT 失效保护 | 同左（2026-11-22 由 `time.NewTicker` 迁移） |
| 编码器闭环 | 50ms，默认开启（前馈 + 增量 PID + 斜率/死区 + 堵转） | 同左 |
| 当前 Flash / RAM | 43,580 / 7,000 字节 | 37,212 / 6,992 字节 |

控制链路：

```text
PS2 手柄 ──软件SPI──┐
UART1 主机命令 ─────┼─> 模式选择/安全联锁 ─> pkg/car 纯函数 ─> 速度目标
5 路循迹 ──GPIO─────┤                                      └─> 50ms 速度环（编码器）
2 路红外 ──中断─────┤                                            └─> TB6612 PWM+方向
HC-SR04 ──DWT 中断──┤                                            └─> PCA9685 舵机
MPU6050 ──I2C───────┤
编码器 TIM2/TIM3 ───┘
                         └─> SSD1306 OLED（250ms）
                         └─> UART1 遥测/响应（默认 100ms）
```

### 1.2 传感器与执行器参数

- 电机 PWM：`drivers/motor/tb6612.go` 默认 `PeriodNs=50,000`（20kHz），通过 `machine.TIM4` 输出；方向由 4 个 GPIO 控制；`Stop()`=滑行、`Brake()`=短路刹车。
- 舵机周期：`PeriodNs = 20,000,000ns`（50Hz，20ms），PCA9685 12 位分辨率（4096 tick）。
- 前轮转向脉宽：1.166–1.833ms，中心 1.5ms；`turn=-100` 对应左端，`turn=+100` 对应右端。
- 超声波舵机脉宽：0.5–2.5ms，角度 0–180°，中心 90°。
- 超声波：Trig 为 PB10，Echo 为 PB11，Echo 上升/下降沿中断中用 DWT 周期计数计算回波宽度；实现位于 `drivers/sonar/hcsr04.go`。
- 循迹与红外：上拉输入，低电平表示触发/压线；5 路循迹实现在 `drivers/tracking/digital.go`。
- PS2：软件 SPI（CLK PA5、SEL/ATT PA4、CMD PA3、DAT PA2），通信时序由 DWT 微秒延时保证；实现位于 `drivers/gamepad/ps2.go`。
- 编码器：左 TIM3（PA6/PA7）、右 TIM2（PA1/PA0），硬件正交 4 倍频；用于 50ms 编码器闭环（默认开启），遥测 `SpeedL/SpeedR` 读速度环缓存。

### 1.3 akeman 与 arcade 差异表

| 维度 | akeman | arcade |
|---|---|---|
| 转向混控 | `car.AckermannMix`（内侧轮降速） | `car.ArcadeMix`（左=油门+转向，右=油门-转向） |
| 前轮舵机控制 | 每 20ms 根据 `turn` 更新通道 0 | 无 |
| `ready=false` 动作 | 电机停 + 前轮回中 | 仅电机停 |
| 自动避障状态机 | 有（`pkg/car/avoid.go`） | 无 |
| 红外掩码遥测 | `SensorHub` 实际掩码 | 固定 0 |
| 偏航遥测 | MPU Y 轴积分，0.01° | 固定 0 |
| OLED 行数 | 8 行 | 7 行（第 8 行未用） |
| `SetMode(2)` | 进入 Auto | 返回 `ResultBadArg` |
| `DevIMU` 命令 | ReadYaw / ResetYaw | 返回 `ResultBadCmd` |
| 节拍实现 | DWT + 1ms 轮询 + 失效保护 | 同左（DWT + 1ms 轮询 + 失效保护） |
| 闭环 | 50ms 速度环，默认开启 | 同左 |
| 上电默认模式 | Manual | Manual（重构前为 Tracker） |

---

## 2. 当前架构（最终实现）

### 2.1 入口文件与直接依赖

| 入口 | 文件 | 直接依赖 |
|---|---|---|
| akeman | `app/stm32/akeman/main.go`、`config.go` | `machine`、`pkg/car`、`pkg/device`、`drivers/oled`、`pkg/dwt`、`pkg/encoder`、`pkg/pid`、`pkg/protocol`、`drivers/gamepad`、`pkg/tool`、`drivers/motor`、`drivers/imu`、`drivers/sonar`、`drivers/tracking`、`tinygo.org/x/drivers/pca9685` |
| arcade | `app/stm32/arcade/main.go`、`config.go` | 与 akeman 相同，但无 `pkg/device`、无 `drivers/imu` |

两车互不导入对方入口，均可用 `tinygo build -target=bluepill` 独立编译，无构建标签差异。

### 2.2 初始化顺序（逻辑顺序，两车略有差异）

以下为逻辑顺序；确切调用顺序以各车 `setup()` 为准（`app/stm32/akeman/main.go`、`app/stm32/arcade/main.go`）。两车差异：akeman 在 I2C 配置后等待 200ms 并初始化/校准 MPU6050（约 2s），随后初始化 TB6612/编码器，再初始化 PCA9685 与 OLED；arcade 无 MPU，先初始化 PCA9685 与 OLED，再初始化 TB6612/编码器。

两车公共步骤：

1. `time.Sleep(1s)`：等待电源与串口稳定。
2. `tool.DisableJTAG()`：释放 PA15/PB3/PB4 作为普通 GPIO，保留 SWD。
3. UART1 配置 115200 8N1；LED 配置为输出并置高。
4. `dwt.Enable()`：冷启动时置位 DEMCR.TRCENA、解锁 DWT、清零并启动 CYCCNT，循环自检最多 10 次，失败返回 false。
5. `oled.RecoverI2C(PB6, PB7)`：9 个时钟脉冲 + STOP 解除从机死锁，然后等待 50ms。
6. I2C1 配置 400kHz（PB6/PB7）。
7. PCA9685（0x40）配置 20ms 周期；SSD1306（0x3C）初始化并显示 `System Init...`（双缓冲 + DMA）。
8. TB6612（TIM4，默认 20kHz）初始化并立即 `Stop()`；左右硬件编码器（TIM3/TIM2）初始化。
9. `sonar.NewHCSR04`（Trig PB10 / Echo PB11）注册并触发一次。
10. `tracking.NewDigital` 5 路循迹与 PID 控制器初始化（Kp=300、Ki=0、Kd=800，积分限幅 100000）。
11. `gamepad.NewPS2` 初始化并握手，最多 6 次、每次间隔 500ms；失败时 OLED 显示 `No PS2`。
12. 模式置 Manual、`ready=false`、UART 命令通道（容量 4）、遥测分频 10（100ms）。
13. 启动 `uartReceiver` goroutine；主循环开始。

akeman 额外步骤：

- I2C 配置后等待 200ms，`imu.NewMPU6050` 创建驱动，设置 Y 轴偏航、符号 +1。
- 串口输出校准提示并等待 2s，执行 `Calibrate()`（256 次采样求陀螺零偏）。
- 初始化红外 `SensorHub` 并开启引脚中断（PC15/PB1，bit0/bit1，低有效）。
- 初始化避障状态机；把超声波舵机置 90°、前轮舵机置中。
- 检查 `dwt.Enable()` 返回值，失败直接进入失效保护。

arcade 额外说明：

- 不创建 MPU、红外和避障对象；
- 与 akeman 一样检查 `dwt.Enable()` 返回值并进入 `failSafe`；主循环由 `dwt.NewTicker(10_000)` 驱动并带停摆检测（2026-11-22 由 `time.NewTicker` 迁移）；
- 同样创建 `car.NewSpeedController(cfg.Speed)`，50ms 速度环写 TB6612。

### 2.3 运行时调度与并发单元

两车主循环共享同一任务划分（`app/stm32/akeman/main.go`、`app/stm32/arcade/main.go`）：

| 周期 | akeman | arcade |
|---|---|---|
| 10ms（DWT ticker） | 取一次 `time.Now()`，`handleUART` | 同左 |
| 50ms（tick%5） | `pollPS2`；读取超声波；`Trigger`；`speedTick`（闭环） | 同左（无 IMU/红外） |
| >150ms 无新距离 | `dist=-1` | 同左 |
| 20ms（tick%2） | `updateIMU`、`control`（只设置速度目标/舵机） | `control`（只设置速度目标） |
| 默认 100ms | `sendTelemetry`（轮速读速度环缓存） | 同左 |
| 250ms（tick%25） | `draw`（OLED） | 同左 |
| 1ms | DWT ticker 未到期时的轮询睡眠 | 同左 |

并发与中断单元：

| 单元 | 类型 | 说明 |
|---|---|---|
| `uartReceiver` | goroutine（每车 1 个） | 轮询 `uart.Buffered()`，逐字节解析；解析成功后向容量 4 的 `chan protocol.Packet` 非阻塞投递，队列满时丢弃新包 |
| 主循环 | goroutine | 唯一执行 I2C、UART 发送、电机/舵机写出的上下文 |
| HC-SR04 Echo | GPIO 中断 | 上升沿记录 DWT 周期，下降沿计算回波并原子发布 |
| 红外 PC15/PB1 | GPIO 中断（仅 akeman） | `SensorHub` 在 `PinToggle` 中断中更新原子掩码 |
| 编码器 TIM2/TIM3 | 硬件外设 | 4 倍频正交计数；50ms 速度环读取一次，遥测读缓存 |

DWT 失效保护（两车）：

- `dwt.Enable()` 失败：不构造 `time.Ticker`（避免 period=0 热循环），直接进入 `failSafe("DWT FAIL")`。
- 主循环连续 1000 次（约 1s）未得到 10ms tick：进入 `failSafe("DWT STALL")`。
- `failSafe` 不返回：停车、前轮回中（akeman）、`ready=false`、`conn=false`、距离无效；每 10ms 轮询 UART，只处理 Ping / Status / Stop / SetTelemetry（底盘 Stop 也允许），其余命令回 `ResultNotReady`；遥测继续按分频上报无效距离。恢复运行只能复位。

### 2.4 文件职责与固件构建关系

| 文件 / 目录 | 职责 | 是否进入固件构建 |
|---|---|---|
| `app/stm32/akeman/main.go` | 引脚表、初始化、调度、模式/避障执行、UART、OLED | 是（akeman） |
| `app/stm32/akeman/config.go` | akeman 可调参数 | 是（akeman） |
| `app/stm32/arcade/main.go` | 引脚表、初始化、调度、模式执行、UART、OLED | 是（arcade） |
| `app/stm32/arcade/config.go` | arcade 可调参数 | 是（arcade） |
| `pkg/car/motion.go` | 限幅、差速/阿克曼混控、轮速反解、舵机脉宽换算 | 是（两车） |
| `pkg/car/control.go` | 循迹转向、偏航转向、偏航到达判断 | 是（两车） |
| `pkg/car/mode.go` | Manual/Tracker/Link 输出纯函数 | 是（两车） |
| `pkg/car/speed.go` | 编码器闭环速度控制器（前馈 + 增量 PID + 斜率/死区/堵转） | 是（两车） |
| `pkg/car/avoid.go` | 避障选向与非阻塞状态机 | 是（akeman） |
| `pkg/car/*_test.go` | 纯逻辑测试（含 `speed_test.go` 7 项） | 否 |
| `pkg/protocol/protocol.go` | v1 帧编解码、CRC-8、遥测布局 | 是（两车） |
| `pkg/protocol/protocol_test.go` | 协议测试 | 否 |
| `pkg/dwt/dwt_fix_coldstart.go` | DWT 冷启动修复、延时、ticker、周期换算 | 是（两车） |
| `pkg/pid/pid.go` | 整数 PID，含积分限幅与 Reset | 是（两车） |
| `pkg/tool/tool.go` | 支持负数的 `Itoa`、`BoolStr` | 是（两车） |
| `pkg/tool/utils.go` | `DisableJTAG`，带 `//go:build tinygo` | 是（两车） |
| `drivers/oled/{screen,ssd1306,dma}.go` | `Screen` 接口、SSD1306、双缓冲 + DMA 刷屏、I2C 恢复 | 是（两车） |
| `archive/pkg/display/oled.go` | 旧 SSD1306 封装（已归档） | 否（历史参考） |
| `archive/pkg/display/lcd.go` | PCF8574 LCD1602 实验实现（已归档） | 否（历史参考） |
| `pkg/device/sensor_hub.go` | 数字量中断掩码、测量值原子存储 | 是（akeman） |
| `drivers/gamepad/{gamepad,decode,ps2}.go` | `Gamepad` 接口、纯解码、PS2 软件 SPI | 是（两车） |
| `archive/pkg/remote/playstation.go` | 旧 PS2 驱动（已归档） | 否（历史参考） |
| `archive/pkg/remote/ir.go`、`keyboard.go` | 其他输入实验（已归档） | 否（历史参考） |
| `pkg/encoder/hardware.go` | TIM2/TIM3 硬件编码器（驱动层重写未迁移） | 是（两车） |
| `archive/pkg/encoder/{encoder,optical,software}.go` | 旧编码器接口与实验实现（已归档） | 否（历史参考） |
| `drivers/motor/{driver,logic,tb6612}.go` | `Driver` 接口、纯 `Normalize`/`Duty`、TB6612FNG | 是（两车） |
| `archive/sensor/motor/l298n.go` | 旧 L298N 驱动（已归档） | 否（历史参考） |
| `archive/sensor/motor/{motor,spec}.go` | 旧编码器闭环控制器与电机规格（已归档；新闭环在 `pkg/car/speed.go`） | 否（历史参考） |
| `drivers/tracking/{sensor,calc,digital}.go` | `Sensor`/`Reading`、纯 `Compute`、5 路数字实现 | 是（两车） |
| `archive/sensor/tracking/track.go` | 旧 5 路循迹实现（已归档） | 否（历史参考） |
| `drivers/sonar/{sensor,distance,hcsr04}.go` | `Sensor`/`Reading`、纯距离换算、HC-SR04 中断计时 | 是（两车） |
| `archive/sensor/ultrasonic/hcsr04.go` | 旧 HC-SR04 实现（已归档） | 否（历史参考） |
| `drivers/imu/{sensor,yaw,mpu6050}.go` | `Sensor`/`Sample`、纯 `YawIntegrator`、MPU6050 驱动 | 是（akeman） |
| `archive/sensor/mpu6050/*.go` | 旧 MPU6050 驱动、四元数（已归档） | 否（历史参考） |
| `host/link`、`host/ioctrl` | 上位机串口客户端与 Go CLI | 否 |
| `host/desktop` | 规范 Tkinter 上位机：`protocol.py`（唯一 Python 协议实现）、`client.py`（串口/事件队列）、`app.py`（界面）、`main.py`（入口/自检） | 否 |
| `host/gui` | 旧版 Python GUI 与模拟器（legacy，复用 `host/desktop/protocol.py`） | 否 |
| `archive/host/pi4b`、`archive/host/gamepad` | 遗留上位机（旧 `pkg/ioctrl`） | 否，且与当前固件不兼容 |
| `archive/pkg/ioctrl`、`archive/pkg/uart`、`archive/pkg/dma` 等 | 旧协议与旧工具 | 否（独立 `archive/go.mod`） |
| `archive/test/`、`archive/terminal/`、`archive/stm32/`、`archive/xiangqian5/`、`archive/examples/`、`archive/sensor/*` | 实验与历史代码 | 否 |

### 2.5 分层与依赖规则

- `pkg/car`、`pkg/protocol` 与 `drivers/*` 的纯逻辑文件（无 `//go:build tinygo`）不导入 `machine`，可在电脑上直接 `go test`。
- 控制路径使用定长数组与值类型，不做动态分配；UART 命令通道传递 `protocol.Packet` 值。
- 硬件对象只存在于两个 `main.go`；`pkg/car` 只做数学和状态；`drivers/*` 提供接口 + 硬件实现，纯逻辑部分可主机测试。
- 两车各自维护 `main.go` + `config.go`，不引入共享 Board 抽象；驱动接口允许使用，但会带来 itab/反射元数据，Flash 开销按 `-size short` 实测（驱动层重写 +4.2KB/+3.1KB）。

---

## 3. 功能实现映射

### 3.1 功能到代码位置

| 功能 | 实现位置 | 调用链 |
|---|---|---|
| 手动模式 | `pkg/car/mode.go:ManualOutput` | `pollPS2` 更新摇杆/level → `control` → `ManualOutput` → `applyAckermann`（akeman）或 `ArcadeMix`（arcade） |
| 循迹模式 | `pkg/car/control.go:TrackerTurn`、`pkg/car/mode.go:TrackerOutput`、`drivers/tracking/calc.go:Compute` | `control` → `tracker.Read()` → `TrackerOutput` → 混控 |
| 自动避障 | `pkg/car/avoid.go`、`app/stm32/akeman/main.go:controlAuto` | `control` → `Avoider.Update` → 舵机角度/转向输出 → `applyAckermann` 或 `doTankTurn` |
| Link 模式 | `pkg/car/mode.go:LinkOutput`、两车 `execute` | `execute(SetMode 3)` → `control` 使用 `linkThrottle/linkTurn` → 混控；仅 `ready=true` 时评估 500ms 超时，超时回 Manual |
| OLED | `drivers/oled/{screen,ssd1306,dma}.go`、两车 `draw` | 主循环 250ms → 后台缓冲 `Clear` + 8/7 行 `ShowLine` → `Flush`（DMA 非阻塞，忙则丢帧） |
| UART 协议 | `pkg/protocol/protocol.go`、两车 `uartReceiver`/`handleUART`/`execute` | UART 字节 → `Parser.Feed` → `chan Packet` → 10ms `handleUART` → `execute` → `sendResponse` |
| PS2 | `drivers/gamepad/{decode,ps2}.go`、两车 `pollPS2` | 50ms → `Read()` → 按键/摇杆 → 模式、ready、level、摇杆值 |
| 超声波 | `drivers/sonar/hcsr04.go`、两车主循环 | 50ms `Trigger`；Echo 中断 → `Read()`（`Valid`）→ `dist`/`distSeq` → 150ms 过期 |
| 红外 | `pkg/device/sensor_hub.go`、`app/stm32/akeman/main.go:irState` | 引脚中断 → 原子掩码 → `irState()` → 手动限速/避障触发 |
| MPU | `drivers/imu/{yaw,mpu6050}.go`、`app/stm32/akeman/main.go:updateIMU` | 20ms `Update` → `yawCenti` → 避障偏航闭环与遥测 |
| 编码器闭环 | `pkg/car/speed.go`、两车 `main.go:speedTick` | 20ms `control` 设目标 → 50ms 读编码器 → 前馈 + 增量 PID → TB6612；遥测读缓存 |
| 安全联锁 | 两车 `control`、`pollPS2`、`execute` | `ready` 检查 → `stop`/`SetSpeed(0,0)`；模式未知回 Manual |
| 失效保护 | `app/stm32/akeman/main.go:failSafe` | DWT 失败/停摆 → 停车回中 → 最小 UART 命令集 |

### 3.2 手动模式

1. `pollPS2` 每 50ms 读取手柄；`ButtonPressed(L1)` 切 Manual，`ButtonPressed(L2)` 切 Tracker，`ButtonPressed(SQUARE)` 切 Auto（仅 akeman）。
2. `START` 切换 `ready`；`SELECT` 置 `ready=false`、油门/转向清零并 `clearLink`。
3. 三角/叉每次调整 `level ±10`，范围 0–90；R1/R2 按住时 `level=0`。
4. 摇杆：`stickY=-ps2.Stick(AxisRY)`、`stickX=ps2.Stick(AxisLX)`；死区 118–138，线性映射到约 ±90。
5. `ManualOutput`：`throttle=stickY*level/100`，`turn=stickX*SteeringGainPct/100`；若任一红外触发且油门大于 `ManualObstacleThrottleCap`（30），把油门压到 30；倒车不受限。
6. akeman 通过 `applyAckermann` 同时写前轮舵机与左右轮；arcade 通过 `ArcadeMix` 写左右轮。

### 3.3 循迹模式

1. 进入时 `trackerPID.Reset()`（两车），akeman 额外 `avoider.Reset()`。
2. 每 20ms 读 5 路 GPIO，误差为触发路的平均值，权重 `[200, 100, 0, -100, -200]`；全部未触发时误差 0。
3. `TrackerTurn`：`turn=PID(0, err)/1000`，限幅 `clamp(level*2, 30, 100)`；`throttle=level`。
4. 丢线时误差 0，车辆按 `level` 直行（“丢线停车”未实现，列为可选改进）。
5. PS2 失联时按 `StopOnLinkLoss`（默认 true）置 `ready=false` 停车。

### 3.4 自动避障（仅 akeman）

1. 进入 Auto 时 `avoider.Reset()`；`ready` 由 START/SetReady 独立控制。
2. `Avoider.Update` 在 Idle 下输出 `throttle=level`、舵机 90°；当 `0 <= dist < 350mm` 或任一红外触发时进入 Stop。
3. 扫描方向为左 90 / 左 45 / 右 45 / 右 90，对应 PCA9685 角度 180/135/45/0；每个方向等待 `SettleMs=300ms`，再用 `SampleSeq` 等待一次新样本，最多 `MeasureTimeoutMs=150ms`，超时按 999mm 处理。
4. `ChooseDirection` 把红外触发侧的两个方向距离置 0；四向最大距离小于 350mm 时选择 180° 调头；否则选最大距离方向，若 45° 与最优 90° 差距不超过 100mm 则优先 45°。
5. 默认 `TurnArc`：输出 `throttle=ArcThrottle(60)`、`turn=±100`，由 `applyAckermann` 执行弧线；`TurnTank` 时 app 调用 `doTankTurn` 原地转向。
6. 转向结束条件：`UseYaw && HasIMU` 时偏航增量达到目标 ±5°；否则按 45°/90°/180° 分别 2.5s/3s/4s 超时；两者任一满足即结束。
7. 转向后 `SettleAfterTurn=300ms` 停车，再进入 `Cooldown=300ms` 按 `level` 直行，最后回 Idle。

### 3.5 Link 模式

1. 仅由 UART `System.SetMode(3)` 进入（无 PS2 按键）；进入即 `ready=true`、`lastLink=now`、下发值清零。
2. `Chassis.SetDrive` / `SetWheel` 仅在 Link 下生效，并刷新 `lastLink`；`SetWheel` 用 `WheelToArcade` 反解为油门/转向。
3. 仅在 `ready=true` 时评估超时：超过 500ms 没有新的 SetDrive/SetWheel（`time.Now` 实时判断）时自动回 Manual、`ready=false`、停车；akeman 同时 `clearLink()`，arcade 只切换模式（不清 `lastLink`）。
4. SELECT / `System.Stop` / `Chassis.Stop` 置 `ready=false`、油门/转向清零并 `clearLink()`。由于 `control()` 在 `!ready` 时提前返回，Link 超时分支不会被评估：模式保持 Link，遥测 `mode=3`、`FlagLink=1`、`FlagReady=0`，直到 START/SetReady 重新使能或 SetMode 切换。此时 `lastLink` 已被清零，仅 START/SetReady 重新使能后，且最后一次 SetDrive/SetWheel 距使能不超过 500ms 时，下一个控制周期才会继续执行；否则按超时回 Manual；`SetMode(3)` 则重新进入 Link（`ready=true`、`lastLink=now`）。`SetMode(0/1/2)` 主动退出 Link：akeman 在离开 Link 时 `clearLink()`，arcade 直接切换模式、不清 `lastLink`。
5. `host/desktop` 必须由用户显式“启用 UART 驾驶”（`SetMode(3)` + `SetReady(1)`），之后每 150ms 仅发送 `SetDrive`/`SetWheel` 续期；收到 `ResultNotReady`、遥测离开 Link、断线或急停时停止续期并发 `Chassis.Stop`，不覆盖 PS2 接管。旧 `host/gui`（legacy）行为不同：`ui.py`、`pid.py` 仅在 `target_speed != 0` 时每 200ms 重发 `SetMode(3)` + `SetWheel`；速度为 0 时停止重发，若此时 `ready=true`，车辆在 500ms 后因超时退出 Link（急停会先 `Chassis.Stop` 置 `ready=false`，之后超时不评估，保持 Link/ready=false）。`simulator.py` 连接时只发送一次 `SetMode(3)`，之后每 50ms 发送 `SetDrive` 续期。

### 3.6 UART 与遥测

1. `uartReceiver` goroutine 仅做解析，不写 I2C/UART。
2. 主循环每 10ms 排空命令通道并执行；响应在同一节拍内发送，不等待 100ms 遥测。
3. 默认每 10 个 tick（100ms）发送一次 `EVT System.Telemetry`；`SetTelemetry` 载荷为毫秒，固件除以 10 后夹到 1–100，即有效 10–1000ms。
4. 遥测 16 字节大端；距离无效 `0xFFFF`；`GetStatus` 响应为结果码 + 同一 16 字节载荷。

### 3.7 OLED

- 每 250ms 在后台缓冲 `Clear` 并写 8/7 行，随后 `Flush`；DMA1_Channel6/I2C1_TX 双缓冲非阻塞发送，DMA 忙时丢帧，不可用时回退阻塞 I2C。
- akeman：模式、连接/ready、距离/左右红外、油门/转向、偏航/level、循迹误差/避障状态、5 路循迹电平、左右轮速（50ms 速度环缓存）。
- arcade：模式、连接/ready、距离、油门/转向、level、循迹误差、5 路循迹电平。
- 行宽按 128px / 6px 约 21 个半角字符设计；极端数值（如较长布尔串）可能被 SSD1306 裁剪，见第 7 节风险。

### 3.8 PS2、超声波、MPU、编码器

- PS2：`drivers/gamepad.PS2.Read` 有 1.5s 重配置与 5 次重试；读取间隔最小 1ms；失败时 `conn=false`、LED 高。
- 超声波：`Trigger` 输出约 2µs 低 + 10µs 高；Echo 中断只在 DWT 可用时注册；`Read()` 用原子交换消费新样本，`Valid=false` 表示无新数据。
- MPU：上电静止 2s 校准 256 次；默认死区 1.5°/s；每 20ms `Update`；偏航轴 Y、符号 +1 由 `config.go` 配置；`Healthy()` 反映 `Configure()` 结果（app 的 `HasIMU` 仍只判非 nil）。
- 编码器：`pkg/encoder.HardwareEncoder.Get()` 返回自上次调用以来的 16 位有符号增量；50ms 速度环读取一次（每周期），遥测复用缓存，不做单位换算；本次驱动层重写未迁移编码器。

---

## 4. 问题清单

### 4.1 P0（功能/安全）

| ID | 问题 | 重构前证据 | 后果 | 最终状态 |
|---|---|---|---|---|
| P0-01 | akeman 油门 `level` 二次缩放 | 旧 `car.go` 手动先算 `throttle=摇杆×level/100`（约 389 行），`UpdateCarState` 再算 `baseSpeed=throttle×level/100`（497 行）；循迹 `throttle=level`（435 行）后同样再乘一次 | 实际等效 `level²`，低速档位几乎不可用；level 越高非线性越明显 | 已修复：`ManualOutput`/`TrackerOutput` 只缩放一次，底盘混控不再乘 level（Task 5/9/10） |
| P0-02 | 串口协议三端不一致 | 固件 `pkg/ioctrl` 为 22 字节 `0x55 0xAA` 帧（XOR 校验、0xED 尾）；`host/pi4b/main.go` 发送 8 字节简化帧（首字节 `Magic1=0xAA`）；旧 GUI 模拟器使用 `AA 55 ... CC`；akeman 用 `Uint32(payload[0:4])` 解析舵机通道/值，arcade 用 `Uint16(payload[4:8])` | 上位机无法与固件互通，且两车对同一载荷的解释不同；旧文档与实现脱节 | 已修复：统一 `pkg/protocol` v1（`AA 55 ... CRC8 ED`），`host/link`、`host/ioctrl`、`host/desktop` 同步迁移；旧 `host/gui` 复用 `host/desktop/protocol.py`；`host/pi4b`、`host/gamepad` 标记为遗留（Task 8/11/12） |
| P0-03 | akeman I2C 100kHz + OLED 每 100ms 全屏刷新阻塞控制环 | 旧 `car.go` I2C 配置 `Frequency: 100_000`（约 193 行）；100ms telemetry ticker 内 `oled.Clear()` + 8 行 + `Display()`（约 281–309 行），全屏 1024 字节约 90ms | 50ms 避障环与 10ms 循迹环被拉长，超声/PS2 采样抖动，控制响应变慢 | 已修复：I2C 400kHz，OLED 250ms，控制/显示顺序固定（Task 10） |
| P0-04 | PS2 失联后循迹模式继续行驶 | 旧两车 `handleModeTracker`/tracker ticker 不检查 `conn`；只有手动/自动分支在失联时停车 | 手柄断连后车辆按最后 level 持续直行，存在失控风险 | 已修复：默认 `StopOnLinkLoss=true`，非 Link 模式失联即 `ready=false`；手动模式始终停车（Task 9/10） |
| P0-05 | 两车 ready 按键语义不一致 | akeman `START` 切换（`ready=!ready`，旧 350 行）；arcade `START` 只置 true、`SELECT` 置 false（旧 246–251 行） | 同一按键在两车行为不同，操作员易误判 | 已修复：两车均为 START 切换、SELECT 强制停车（Task 9/10） |

### 4.2 P1（正确性/可维护性）

| ID | 问题 | 重构前证据 | 后果 | 最终状态 |
|---|---|---|---|---|
| P1-01 | 避障不可达状态与 `isTriggered` 耦合 | 旧状态常量 `avoidScanTrigger`、`avoidScanWaitMeas` 从未被赋值进入；主循环用全局 `isTriggered` 在 50ms 环与 100ms 环之间传递“已预触发” | 状态机不可达分支成为死代码；预触发与测量时序耦合，难以测试和调整 | 已修复：`pkg/car/avoid.go` 用 `SampleSeq` 等待新样本，扫描/超时显式建模，无不可达状态（Task 6/10） |
| P1-02 | L298N `uint16(speed)==0xFFFF` 哨兵忽略 -1 | 旧 `sensor/motor/l298n.go:SetSingleMotor` 开头 `if 0xFFFF == uint16(speed) { return }` | 目标速度 -1 被静默忽略，极低速/反向微调异常 | 已修复：`drivers/motor.Normalize` 拆分方向与幅值，-1 输出反向 1%（Task 7，2026-11-23 迁移到 `drivers/motor`；旧实现已归档） |
| P1-03 | `tool.Itoa` 不支持负数 | 旧实现只处理 `val > 0`，负数返回空串 | OLED 上偏航、误差、距离等负值显示为空，调试信息缺失 | 已修复：支持负数并新增 `BoolStr`（Task 3） |
| P1-04 | `pkg/dwt/dwt.go` 除包声明外全部为注释；`stm32/stm32_ioctrlv2.go` 大段注释 | `pkg/dwt/dwt.go` 3–203 行整体注释；`stm32/stm32_ioctrlv2.go` 含大段注释代码 | 阅读者误以为 DWT 实现缺失或存在两套；维护成本高 | 部分处理：DWT 实际实现为 `dwt_fix_coldstart.go`，旧文件已于 Task 16 删除；`stm32/` 属实验目录，本次不处理 |
| P1-05 | 多套重复实现 | `sensor/display`（836 行）与 `pkg/display`、`pkg/oled-display`（1,739 行）；`pkg/playstation`（722 行）与 `pkg/remote/playstation.go`（385 行）；`sensor/motor/motor.go`+`spec.go`（384 行）与 `l298n.go`；`sensor/ir` 与 `sensor/ir_remote` | 修改点分散，易改错分支；仓库体积与认知负担增加 | 已处理：旧驱动统一归档，活跃实现收敛到 `drivers/*`；`pkg/dwt/dwt.go` 已删除（Task 16） |
| P1-06 | `pkg/uart/serial.go` 引用不存在的包 | `import "github.com/zombie-k/tinygo/protocol"`，该目录不存在 | `host/uart` 无法编译，且与新的 `pkg/protocol` API 不兼容 | 未处理：标记为遗留；新上位机使用 `host/link` + `pkg/protocol` |
| P1-07 | 根目录可执行文件、备份文件、缺少仓库卫生文件 | `cmd`（2.93MB）、`uart`（2.90MB）为已提交 ELF；`app/stm32/akeman/car.go.bak`、`car.go.bak2`；无 `.gitignore`/README | 仓库膨胀、构建产物混入版本库、新人无入口说明 | 部分处理：Task 1 新增 README/.gitignore；Task 10 删除 bak 文件；根目录二进制仍未清理（遗留） |
| P1-08 | 超声波无效距离被当作障碍 | 旧 akeman `handleModeAuto` 用 `dist < 350` 判断，`dist=-1` 也成立；同时预触发/读取时序不确定 | 上电或回波丢失时可能误触发避障 | 已修复：只有 `0 <= dist < threshold` 才触发；超过 150ms 无新样本置 -1（Task 9/10） |
| P1-09 | arcade 转向脉宽计算为死代码，且上电默认 Tracker | 旧 arcade `UpdateCarState` 计算 `pulseNs/val` 后 `SetPhased` 被注释（325 行）；`operateMode = ModeTracker`（102 行） | 无意义的计算；上电即按 level=0 循迹，不符合“默认安全停车” | 已修复：删除死计算；上电 Manual、`ready=false`（Task 9） |
| P1-10 | 命令处理缺少参数校验与状态清理 | 旧 UART 只处理舵机角度，未校验通道；重构初版评审发现：舵机通道 >15 未拒绝、声呐距离无过期、Link Stop 未清 lastLink、SetPID 未 Reset | 越界写 PCA9685、陈旧距离驱动避障、参数切换后积分残留 | 已修复：通道 ≤15、150ms 过期、Stop 清理 `lastLink`、Reset 清下发值（akeman 亦 `clearLink`）、SetPID Reset（Task 9 修复提交 5969b71、Task 10 相关修复） |

### 4.3 P2（一致性/整洁度）

| ID | 问题 | 重构前证据 | 后果 | 最终状态 |
|---|---|---|---|---|
| P2-01 | 注释写 TB6612FNG，实际使用 L298N | 旧两车启动日志 `TB6612FNG Loaded.`，对象类型为 `motor.L298N` | 误导接线与选型 | 已修复：新入口不再输出该日志；2026-11-23 起硬件与代码均为 TB6612FNG（`drivers/motor/tb6612.go`），L298N 已归档 |
| P2-02 | `ModeConfig`、`bluetooth` 等定义后未使用 | 旧两车 `ModeConfig=3` 无对应实现；arcade `bluetooth=false` 未使用 | 死常量/变量，误导模式表 | 已修复：新入口删除未使用常量/变量（Task 9/10） |
| P2-03 | 格式与 import 分组混乱、中英文混排 | 旧 `car.go` import 分组不规范；部分文件未 gofmt | 阅读与 diff 噪声 | 部分处理：新文件已 gofmt；遗留目录未清理（Task 16 全量检查确认不在范围） |

---

## 5. 重复与死代码清单

| 文件 / 目录 | 行数/大小 | 内容 | 是否可删 | 本次是否处理 |
|---|---:|---|---|---|
| `app/stm32/akeman/car.go.bak`、`car.go.bak2` | 1,098 行 | 重构前备份 | 可删 | 已删除（Task 10） |
| `pkg/dwt/dwt.go` | 203 行 | 除包声明外全部为注释的旧 DWT 实现 | 可删 | 已删除（Task 16） |
| `archive/pkg/playstation/playstation.go` | 363 行 | 整体注释的 PS2 实现 | 可删 | 已归档（2026-11-22） |
| `archive/pkg/playstation/playstation2.go` | 359 行 | 与 `pkg/remote/playstation.go` 重复的实现 | 可删或合并 | 已归档（2026-11-22） |
| `archive/sensor/display/` | 836 行 | SSD1306/字体/图形重复实现，且 `font.go` 引用缺失的 `font5x7.bin` | 可删 | 已归档（2026-11-22） |
| `archive/pkg/oled-display/` | 1,739 行 | 另一套 OLED 栈（含 `package main` 的 `main.go`） | 可删 | 已归档（2026-11-22） |
| `archive/sensor/motor/{motor,spec}.go` | 384 行 | 旧编码器闭环电机控制器与规格；新闭环已由 `pkg/car/speed.go` 实现 | 可保留作参考，也可删 | 已归档（2026-11-22） |
| `archive/sensor/ir/` | 179 行 | 红外驱动重复实现 | 可删 | 已归档（2026-11-22） |
| `archive/sensor/ir_remote/ir.go` | 124 行 | 另一套红外实现 | 可删 | 已归档（2026-11-22） |
| `archive/pkg/uart/serial.go`、`archive/host/uart` | 97 行 | 引用不存在的 `github.com/zombie-k/tinygo/protocol` | 可删 | 已归档（2026-11-22） |
| `archive/pkg/ioctrl/` | 249 行 | 旧 22 字节协议，被 `archive/host/pi4b`、`archive/host/gamepad` 引用 | 保留作历史参考 | 已归档（2026-11-22） |
| `archive/cmd`、`archive/uart` | 各约 2.9MB | 已提交的 x86-64 ELF 二进制 | 可删 | 已归档（2026-11-22） |
| `archive/stm32/` | — | 大段注释的历史协议/实验实现 | 可删 | 已归档（2026-11-22） |
| `archive/test/`、`archive/terminal/`、`archive/xiangqian5/`、`archive/examples/`、`archive/sensor/{sound,mpu6050dmp}`、`archive/host/test` | — | 实验与历史工程 | 可整理 | 已归档（2026-11-22） |

> 结论：两个入口及其直接依赖保持清晰、可测；未使用的历史工程与原混合包遗留文件已全部移入 `archive/`（保留原相对路径、独立 `archive/go.mod`，不参与构建/测试）。活跃包只保留入口实际使用的文件，完整清单见 `archive/README.md` 与 `docs/known-limitations.md`。

---

## 6. 资源占用

### 6.1 重构前基线（`ab1ee67`）

| 固件 | code | data | bss | Flash | RAM |
|---|---:|---:|---:|---:|---:|
| akeman | 56,580 | 6,224 | 2,632 | 62,804 / 65,536（96%） | 8,856 / 20,480 |
| arcade | 51,796 | 6,204 | 2,584 | 58,000 / 65,536（89%） | 8,788 / 20,480 |

### 6.2 重构后最终（2026-11-23，驱动层重写）

| 固件 | code | data | bss | Flash | RAM | 约束 | 余量 |
|---|---:|---:|---:|---:|---:|---:|---:|
| akeman | 39,092 | 4,488 | 2,512 | **43,580 / 65,536** | **7,000 / 20,480** | ≤63,000 | 19,420 字节（约 30.8%） |
| arcade | 32,732 | 4,480 | 2,512 | **37,212 / 65,536** | **6,992 / 20,480** | ≤62,000 | 24,788 字节（约 40.0%） |

构建命令：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman_drivers.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade_drivers.elf ./app/stm32/arcade
```

关键结论：

- akeman：DWT 节拍把 Flash 从基线 62,804 降到 37,356；编码器闭环 +2KB → 39,420；驱动层重写（TB6612、OLED DMA、接口 itab）+4,160 → 43,580。
- arcade：2026-11-22 由 `time.NewTicker` 迁移到 DWT 后 Flash 34,092（消除 `time.Now → Local → tzdata`、`reflect`、`sync` 链）；驱动层重写 +3,120 → 37,212，余量约 24.8KB。
- RAM 均低于 12,288 字节目标；闭环与驱动状态均为定长结构，未引入动态分配（OLED 双缓冲 2×1025 字节计入 bss/data）。
- 历史基线（`ab1ee67`）：akeman 62,804 / 8,856，arcade 58,000 / 8,788；这些数字仅用于对比，不是当前值。

---

## 7. 风险

| 风险 | 影响 | 当前缓解 | 状态 |
|---|---|---|---|
| akeman Flash 余量 | 中：驱动层重写后余量约 19.4KB（43,580 / 63,000）；若恢复 `time.NewTicker`/`strconv` 会迅速超限 | DWT 节拍、`tool.Itoa`、定长协议；接口/反射依赖需实测；构建时检查尺寸 | 已验证编译尺寸 |
| arcade Flash 余量 | 中：驱动层重写后约 24.8KB（37,212 / 62,000） | 已移除 `strconv`/`time.NewTicker`；接口与 DMA 有固定开销；仍按 `-size short` 持续监控 | 当前余量充足 |
| I2C 400kHz 线长/干扰 | 中：OLED（含 DMA TX）/MPU/PCA9685 同总线，长线或上拉不足会 NACK/死锁 | 启动 I2C 恢复；OLED 可 `SetDMA(false)` 回退阻塞；仍可在 `config.go` 回退 100kHz 并把 OLED 调到 500ms | 实车待验证 |
| TB6612 STBY 接线 | 中：STBY 悬空/接 GPIO 未配置时电机不转；默认按硬件上拉 | `HasSTBY`/`STBY` 可配；文档与 HW-18 检查 | 实车待验证 |
| TB6612 20kHz 变化 | 中：较旧 L298N 100Hz 改变电流纹波、噪声与发热 | 示波器验证周期；异常时改 `MotorPeriodNs`（需评估噪声） | 实车待验证 |
| OLED DMA 未实车验证 | 中：DMA 忙时丢帧；与其他 I2C 设备共用总线，长线可能 NACK/花屏 | 非阻塞 Flush + 双缓冲；`SetDMA(false)`/`Wait` 回退；HW-20 | 实车待验证 |
| 驱动接口 Flash 开销 | 低：接口 itab/反射元数据有固定成本，重写增加约 3–4KB | 每次 `-size short` 对比；避免 `time.Time` 字段进入接口元数据 | 已量化（43,580/37,212） |
| PS2 兼容性/供电 | 中：不同副厂接收器时序差异，3.3V 供电不稳 | 6 次握手重试、1.5s 自动重配置、读取延迟自适应；OLED 提示 `No PS2` | 实车待验证 |
| 超声波回波串扰/盲区 | 中：连续 50ms Ping 可能收到上一次回波；软障碍吸收声波 | `SampleSeq` 只接受新样本，150ms 无新数据判无效，测量超时按 999mm | 实车待验证 |
| MPU 偏航漂移/安装方向 | 中：积分漂移、Y 轴符号或垂直安装误差导致转向结束不准 | 上电 2s 静止校准、1.5°/s 死区、`YawAxis/Sign` 可配；无 IMU 时按时间兜底 | 实车待验证；运行时无法识别 MPU 缺失 |
| 默认弧线转向未实车调参 | 中：ArcThrottle=60、转向 ±100、超时参数可能不适合地面/轮胎 | `TurnMode` 可切回坦克式；参数集中在 `config.go` | 实车待验证 |
| 失联停车策略误伤循迹 | 低：`StopOnLinkLoss=true` 时手柄短暂掉线会中断循迹 | 可配置为 false（手动模式仍强制停车） | 需按使用场景确认 |
| 新协议与旧上位机不兼容 | 中：`archive/host/pi4b`、`archive/host/gamepad` 仍使用旧 `pkg/ioctrl` | 已归档并标记遗留；新工具为 `host/ioctrl`、`host/desktop`（`host/gui` 为 legacy） | 已知限制 |
| DWT 依赖 | 低：两车均依赖 DWT 10ms 节拍；DWT 失败时传感器时序也异常 | 两车均有 `failSafe`（停车、最小 UART 命令集）；`DWT FAIL`/`DWT STALL` 只能复位恢复 | 已实现，实车待验证 |
| 无看门狗 | 高：主循环若因 I2C/PS2 阻塞卡死，PWM 保持最后值 | 两车只有 DWT 停摆检测；未启用独立看门狗 | 已知限制 |
| 闭环参数未标定 | 中：`MaxPulsesL/R=370`、`speedpid=500/800/0` 为估算；方向/满速错误会导致速度不稳或堵转锁定 | 默认值可关闭闭环；按 HW-13..HW-16 标定并写回 `config.go` | 实车待验证 |
| 闭环默认开启 | 中：首次烧录未架起车轮时可能因参数未标定突然转动 | 文档要求首次架空或先 `closedloop 0` | 已知限制 |
| 归档代码不可构建 | 低：`archive/` 保留历史工程与旧驱动，不保证编译 | 独立 `archive/go.mod`；旧驱动路径已在 README/限制文档标注；活跃代码不导入 `sensor/*`、`pkg/remote`、`pkg/display` | 已知限制 |
| OLED 行宽 | 低：极端数值可能超过 21 个半角字符被裁剪 | 缩短字段名/数值范围；重新设计时可固定列宽 | 已知限制 |

---

## 8. 重构映射

| 问题 ID | 对应任务 | 目标行为 / 需求 ID | 结果 |
|---|---|---|---|
| P0-01 | Task 5、Task 9、Task 10 | level 只在模式层缩放一次（MAN-004、TRK-004） | 已实现并单测 |
| P0-02 | Task 8、Task 11、Task 12 | 统一 v1 协议与上位机（IF-002–IF-006、SAFE-005） | 已实现并单测/语法检查；`host/desktop --self-test` PASS |
| P0-03 | Task 10 | I2C 400kHz，OLED 250ms（NFR-004、UI-001） | 已实现，实车待验证 |
| P0-04 | Task 9、Task 10 | PS2 失联默认停车（SAFE-002） | 已实现，实车待验证 |
| P0-05 | Task 9、Task 10 | START 切换、SELECT 停车（MAN-006） | 已实现 |
| P1-01 | Task 6、Task 10 | 非阻塞避障状态机、无不可达状态、超时兜底（AUTO-003、SAFE-007） | 已实现并单测 |
| P1-02 | Task 7 | -1 速度不再被哨兵忽略（SAFE-003） | 已实现并单测 |
| P1-03 | Task 3 | Itoa 支持负数（UI-002、UI-003） | 已实现并单测 |
| P1-04 | Task 16 | 删除 `pkg/dwt/dwt.go`；`stm32/` 不处理（NFR-008） | 已完成（Task 16） |
| P1-05 | Task 9、Task 10（部分） | 入口只依赖保留实现；实验重复目录不在范围（NFR-008） | 部分处理 |
| P1-06 | 无任务 | 文档标记 `pkg/uart`/`host/uart` 遗留（NFR-008） | 遗留 |
| P1-07 | Task 1、Task 10；根二进制待清理 | README/.gitignore、删除 bak（NFR-008） | 部分处理 |
| P1-08 | Task 9、Task 10 | 距离有效才触发，150ms 过期（AUTO-002、TELEM-004） | 已实现 |
| P1-09 | Task 9 | 删除死计算，上电 Manual + 未 ready（SAFE-001） | 已实现 |
| P1-10 | Task 9 修复、Task 10 | 舵机通道 ≤15、Link Stop 清理、SetPID Reset（IF-003、SAFE-003、LINK-003） | 已实现 |
| P2-01 | Task 9、Task 10；2026-11-23 驱动层重写 | 注释/日志与硬件一致；现已全面切换 TB6612（NFR-008） | 已实现 |
| P2-02 | Task 9、Task 10 | 删除未使用常量/变量（NFR-008） | 已实现 |
| P2-03 | Task 16 | gofmt 与整洁度（NFR-008） | 已检查（Task 16） |

---

## 9. 结论

1. 重构把两车从“多个 `time.Ticker` + 重复实现 + 三端不一致协议”收敛为“单 10ms DWT 节拍 + `pkg/car` 纯逻辑 + `pkg/protocol` v1 + 明确安全联锁”。
2. P0 功能/安全问题均已落地修复；P1 大部分修复，遗留项集中在混合包旧文件与 `archive/` 历史工程。
3. 资源方面 akeman 43,580 / 7,000、arcade 37,212 / 6,992，余量均充足；驱动层接口与 DMA 有固定开销，新增功能仍必须先测 Flash/RAM。
4. **所有控制效果（level 缩放后的车速、转向增益、弧线转向、扫描 300ms、失联停车、协议端到端、编码器闭环）仍需实车验证；本报告不声称已通过硬件测试。**
5. 闭环默认开启但参数未标定；在完成 `docs/known-limitations.md` 的 HW-13..HW-16 前，只能声称“代码与单测完成”，不能声称“速度稳定”。

---

## 10. 重构后补充（2026-11-22）

以下四项是在重构基线（`ea600e2`）之后新增的内容，已并入当前文档与代码：

| 补充 | 内容 | 影响 | 文档 |
|---|---|---|---|
| 编码器闭环 | `pkg/car/speed.go`；两车 50ms 速度环；默认开启；协议 `0x05/0x06/0x07`；遥测读缓存 | akeman Flash +2,064；轮速可控（待标定）；堵转保护 | `docs/requirements.md` 第 13 节、`docs/implementation.md` 3.5、`docs/protocol.md` 5.20–5.22 |
| arcade DWT | arcade 改用 `pkg/dwt.NewTicker(10_000)` + 1ms 轮询 + 失效保护；`time.NewTicker` 从 `app/stm32` 移除 | arcade Flash 34,092（−25,020）；两车调度一致 | `docs/implementation.md` 3.2/3.3、`docs/hardware.md` 第 9 节 |
| 代码归档 | 未使用工程移入 `archive/`（保留路径、独立 `go.mod`）；混合包遗留文件保留 | 活跃树清晰；归档不参与构建 | `archive/README.md`、`docs/known-limitations.md` |
| 驱动层重写 | 根目录 `drivers/*`：接口 + 纯逻辑 + `//go:build tinygo` 实现；TB6612（20kHz，STBY 可选）、OLED 双缓冲 DMA、5 路循迹/超声波/IMU/PS2 接口化；旧驱动归档 | akeman 43,580 / 7,000、arcade 37,212 / 6,992；新增 17 项纯逻辑测试（共 73） | `docs/implementation.md` 3.6、`docs/requirements.md` HR-013..015/IF-012..013、`docs/verification.md` HW-18..HW-21 |

未完成项（实车验证、闭环标定、看门狗、参数持久化等）以 `docs/known-limitations.md` 为权威清单；本报告的历史基线与各阶段尺寸仍保留在第 6 节，便于对照。
