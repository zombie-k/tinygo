# 实现说明（四车统一架构）

- 日期：2026-12-09（全栈架构重构后同步：`apprun.RunLoop` 收口、统一 4KB 栈 target、`i2cbus.EnterControl` 硬件空闲等待与自愈、统一 Offboard 门控、桌面/中继并发加固）
- 适用代码：`firmware/app/{akeman,arcade,follow,tt}`、`firmware/{board,control,comm,driver,internal/apprun,examples}`、`pkg/{protocol,relay,transport,textfmt}`、`edge/agent`、`host/*`、`vision/{capture,detect,follow,sim}`
- 状态：与当前工作树核对；**未实车验证**（见 [`verification.md`](verification.md)）
- 目标硬件：STM32F103C8T6（Blue Pill，64KB Flash / 20KB RAM）
- 工具链：TinyGo 0.44.0 / Go 1.25.1 / 统一 `-target=./targets/bluepill-4k.json`（勿用默认 2KB 的 `-target=bluepill`）

> 本文讲“代码怎么跑、为什么这样写、怎么调”。**建议先配合可视化流程图导读 [`stm32-firmware-flow.md`](stm32-firmware-flow.md) 一起看**，能快速串联启动、10ms 主循环、安全门、UART 邮箱与 OLED DMA。需求编号与验收标准见
> [`requirements.md`](requirements.md)；线序与接线见 [`hardware.md`](hardware.md)；
> 帧格式见 [`protocol.md`](protocol.md)。历史设计动机见
> [`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md)，
> 但**以本文和当前代码为准**。

---

## 1. 目录职责

### 1.1 固件入口

| 路径 | 职责 | 为什么这样分层 |
|------|------|----------------|
| `firmware/app/{akeman,arcade}/main.go` | 声明编译期 `caps` 与 `apprun.AppSpec` 并委托 `apprun.App.Run` 统一启动与 10ms 主循环 | 两套全功能固件消除主循环与外设样板重复，统一 2500ms IWDG 与 `control.Caps` DCE 裁剪 |
| `firmware/app/{akeman,arcade}/config.go` | `control.Caps`、`control.Config` 参数、板级引脚、周期/通道与电机校准常量 | 参数集中且是纯值；实车调参只改这里；两车均默认启用 `CAP_GIMBAL` 与 `OffboardObstacleGate=true` |
| `firmware/internal/apprun/{app,peripherals,oled_ui,runtime}.go` | 两车共享运行时单底座：外设构造（`InitI2C1`/`SonarServo`/`ApplyMotor`/`OverrideGuard`）、传感器采样、执行器写入、8 行 OLED framebuffer 渲染与 10ms 主循环 | **唯一硬件所有者**：I2C/UART 写只在主循环进入本包，各车不再各自维护重复的 `io.go`/`ui.go`/`uart.go` |
| `edge/agent` | 树莓派车端中枢（模式 C 独立运行 / 模式 B UDP 中继 + 可选 `-tags ort` 视觉插件） | 白名单控制权仲裁 + Fail-Closed 遥测看门狗 + 串口连错退出 |
| `vision/follow` | 跟随库 `package follow`：连续时间 PD、三层防抖滤波、二维云台串级、NaN/时间回跳防护 | 与 `host` 平级。`go test` 不链接 OpenCV / ONNX Runtime |
| `vision/follow/cmd/preview` | Ubuntu PC 纯本地离线可视化调试入口 | 仅支持本地相机/录像离线预览与 `-ws :8765` 3D 实时桥接（实车统一走 `edge/agent` + `host/desktop`） |
| `vision/follow/cmd/simstep` | 纯 Go NDJSON 步进 CLI | 向 Python/HTML 仿真器暴露 `Tracker.UpdateDebug` 单一真相源 |
| `vision/sim/{sim3d.py,sim3d.html}` | Python 版 + 浏览器版 3D 闭环仿真器 | 默认参数与 `vision/follow/params.go` 对齐（`VFOV=33.1°`），支持桥接反投影 |
| `firmware/internal/apprun` | 两车共享运行时单底座 | `EarlyInit`/`InitI2C1`(SWRST+9-clock)/`CalibrateMPU`/`App.Run`(IWDG 2500ms)/32B 有界 UART RX/PS2 指数退避恢复/`SonarServo`/`ApplyMotor`/`OverrideGuard`/OLED DMA 调度/24B 遥测 |
| `firmware/control` | 模式仲裁、安全状态机（`Arm`/`Stop`）、Manual/Line/Auto/Link（含统一 `OffboardObstacleGate` 30mm 滞回 + `FLAG_BRAKE`）、避障 FSM、PID、混控 | **纯包**：不导入 `machine`、驱动或 `time`；可 `go test` |
| `firmware/comm` | 协议请求 → 状态修改 + 应答 + 延迟动作；防本地武装劫持 + Stop-wins 批隔离 | 纯包，只依赖 `control` 与 `pkg/protocol` |
| `firmware/board` | PCB V2 引脚表（`Akeman`/`Arcade`，均 `Tracking5=PC14`）、`DisableJTAG`、IWDG 硬件看门狗 | 引脚与看门狗真相只有一份 |
| `firmware/driver/motor` | TB6612FNG 双 H 桥，20kHz、STBY 可选、Stop/Brake | 纯 `Direction/Duty` 可 host 测试 |
| `firmware/driver/line` | 5 路循迹原始电平 | 驱动只读 GPIO；误差在 `control` |
| `firmware/driver/sonar` | HC-SR04 触发、DWT 中断测宽、`TryRead()` 单次消费 | 中断只记录脉宽；主环消费一次 |
| `firmware/driver/mpu6050` | MPU6050 读取（复用 `Dev.buf [14]byte` 零堆逃逸）、int64 偏航积分、`Healthy()` | 无零偏校准时不让控制层误信 yaw |
| `firmware/driver/encoder` | TIM2/TIM3 四倍频编码器 | 硬件计数与“速度”语义分离 |
| `firmware/driver/ps2` | PS2 读/配置；嵌入 `ButtonState`（`Down`/`Pressed`/`Released`） | 已测时序保持不动；`apprun` 负责非 Offboard 指数退避恢复与喂狗 |
| `firmware/driver/oled` | SSD1306 双缓冲 + 整帧 DMA；`Flush`/`FlushAsync`/`WaitIdle` | 控制路径经 `i2cbus.EnterControl` 可抢占显示 |
| `firmware/driver/i2cbus` | I2C 总线控制优先锁（`EnterControl`/`LeaveControl`）+ 硬件 STOP/BUSY 等待与 `busRecover` 自愈 | 杜绝 STM32F103 STOP→START 竞态与从机拉死 SDA |
| `firmware/driver/servo` | PCA9685 通道校验、脉宽→tick | 通道越界直接忽略 |
| `firmware/driver/dwt` | Cortex-M DWT 周期计数 | PS2/超声依赖 µs 级延时 |
| `pkg/protocol` | 帧编解码、CRC-8、命令常量、24B 遥测（兼容 16B v1）、带外急停保留 `Dev/Seq` 的 SPSC mailbox、`schema.json` 单一真相源 | 固件与上位机唯一共享协议（`scripts/gen-protocol.py --check` 覆盖遥测与 `pkg/relay`） |
| `pkg/textfmt` | `Itoa`（支持负数）、`HexString`、`Clamp16` | 避免 `strconv`/`fmt` 进固件 Flash |
| `host/ioctl` | 单条命令 CLI | 支持 `serial://` 与 `udp://` |
| `pkg/transport` | Go 侧统一传输层（`serial://` 与 `udp://`） | `edge/agent`、`host/{ioctl,gamepad}` 共用 |
| `host/desktop` | 唯一原生 Qt 桌面上位机（`dashboard_qt.py`）+ `autotune.py` | 拆分 `_tx_lock` + `_conn_gen`；异步建链/断连；UDP 整定自动抢占 `pc` 控制权 |
| `host/bluetooth` | `btctl.py`：扫描/配置/rfcomm/`link-test` | 配置默认 dry-run，`--apply` 才写 |
| `firmware/examples` | 单外设实机示例（含 `watchdog_dma`/`oled`/`oled_demo`/`bluetooth`/`servo_ps2` 等） | 不是生产入口；`scripts/build-examples.sh` |
| `host/gamepad` | 蓝牙手柄，20Hz 发 `Chassis.SetDrive` | 支持 `serial://` 与 `udp://`，只在 Link + armed 时驱动 |
| `legacy/` | 历史快照（含归档的 `legacy/host/{gui,pi4b,desktop_old_ui}`） | **生产固件不导入** |

**依赖方向（单向）**

```
host/* ───────────────> pkg/protocol, pkg/textfmt
firmware/app/* ─> board / control / comm / driver ─> machine
                              ├─ control  (纯)
                              ├─ comm  (纯) ─> control, pkg/protocol
                              └─ driver (machine)
```

`firmware/control`、`firmware/comm`、`pkg/protocol`、`pkg/textfmt`
都不导入 `machine` 或 `time`；时间以 `nowMs int64` 注入。

### 1.2 两车差异（实现层，基于编译期 `control.Caps`）

| 项目 | AkeMan (`0x01FF`) | Arcade (`0x01FE`) |
|------|-------------------|-------------------|
| 默认转向策略 | `STEER_ACKERMANN`（外侧轮保持、内侧轮减速 + ch0 转向舵机；未武装/静止可按 `R2` 或 `0x09 SetSteer` 切差速） | `STEER_ARCADE`（左右轮差速；超 100 同步缩放；无 ch0 舵机，DCE 裁剪 `TurnPulseNs`） |
| 默认模式 | `MODE_RC` | `MODE_RC` |
| 避障 / 循迹 / Offboard | 均置位 `CAP_AUTO_AVOID`、`CAP_LINE`、`CAP_OFFBOARD`（含 `OffboardObstacleGate=true`） | 同左 |
| 前向 IR / MPU6050 / 编码器 | 均置位 `CAP_IR`、`CAP_IMU`、`CAP_ENCODERS`（无编码器底盘可经 `SetClosedLoop(0)` 切开环） | 同左（含 `HeadingHold` 航向保持） |
| 转向舵机 (ch0) | `CAP_STEER_SERVO=1`，带 trim 与写入缓存 | `CAP_STEER_SERVO=0`，不使用 ch0，`Steering 0x01..0x03` 返回 `UNSUPPORTED` |
| 声呐 (ch1) 与二维云台 (ch2/ch3) | 均置位 `CAP_SONAR_SERVO` + `CAP_GIMBAL`，四路执行器缓存严格分离 | 同左 |
| 循环实现 | `time.Sleep` 固定 10ms 网格（`apprun.TickGrid`） | 同左 |
| Tracking5 | PC14 | PC14 |

### 1.3 资源基线（统一 4KB 栈 `targets/bluepill-4k.json`）

两车最新实测 `code / data / bss / Flash / RAM` 与预算余量统一记录在单一真相源 [`verification.md`](verification.md) §3（预算 Flash ≤63,000B、静态 RAM ≤12,288B；另 OLED `Device` 在 TinyGo 堆上占约 2.1KB，`TestDeviceSizeBudget` 锁定 ≤2100B）。两车均用 `time.Sleep` 10ms 网格；OI-10 已关闭。资源数字只代表编译产物，未包含实车电源/I2C 抖动、栈深度与中断嵌套。

---

## 2. 启动顺序

两车共同路径（AkeMan 额外做 MPU 校准）：

| 步骤 | 代码位置 | 做什么 | 为什么 |
|---:|---|---|---|
| 1 | `firmware/*/main.go` `init()` | `board.DisableJTAG()` | PA15/PB3/PB4 默认是 JTAG 引脚；不关 JTAG 就无法读 Tracking1/2/3。保留 SWD（PA13/PA14）用于烧录调试 |
| 2 | `init()` | UART1 115200、LED 输出并置高 | 先让日志可用；LED 给无串口时一个上电信号 |
| 3 | `main()` | 等待 1s，LED 翻转 6 次（约 600ms） | 给电源/接收器稳定时间，肉眼确认固件在跑 |
| 4 | `main()` | 打印 `[STM32] <car> firmware booting` | 区分两车固件；无 `fmt`/`strconv`，只用 `uart.Write` 字面量 |
| 5 | `main()` | `dwt.Enable()`；失败只打印 | DWT 是 PS2 软件 SPI 和超声回波测宽的时基；失败时这些外设退化，但主环仍要跑 |
| 6 | `newHardware()` | TB6612 PWM（20kHz）/方向脚/STBY 先 `Stop()`；循迹、编码器、超声、IR 上拉、PS2 对象 | 上电先保证电机不转；传感器/执行器对象一次构造完 |
| 7 | `newHardware()` | I2C1 400kHz（PB6/PB7），PCA9685 0x40 配 50Hz，舵机回安全位 | I2C 只在主循环使用；先把舵机放到中位/90°，避免上电乱跳 |
| 8 | `newHardware()` | OLED 0x3C 初始化 | 失败只关闭显示，不阻塞控制 |
| 9 | `main()` | `configurePS2()`：一次 `ConfigGamepad(false,false)` | 手柄缺失不致命；失败保持 disarmed，之后慢路径重试 |
| 10 | `main()`（AkeMan） | `calibrateMPU()`：先 `Update()` 探测，健康则提示并**阻塞 2s**，再 `Calibrate()` | 零偏必须在静止时标定；只有校准成功才锁存 `mpuCalibrated`，之后 `IMUOK = 存在 && 已校准 && Healthy` |
| 11 | `main()` | `control.NewState(cfg)` | 状态：`DefaultMode`、level 0、disarmed、遥测开启、循迹 PID 与速度环标定载入 |
| 12 | `main()` | 创建 `protocol.Mailbox`、`comm.NewHandler()`，启动唯一 UART RX goroutine | 硬件已构造完成，RX 线程只解析字节；不会 nil panic，也不碰 I2C |
| 13 | `apprun.RunLoop()` | 启用 `board.EnableWatchdog(2500)`（2.5s IWDG）并进入 10ms 主循环，每拍调用 `board.FeedWatchdog()` | 启动校准完成后开启硬件看门狗，覆盖最坏 PS2 `Reconfigure` 耗时，主循环卡死自动复位 |

启动失败策略：

- 无 PS2：不算 failsafe，只显示 `DISARMED`；`servicePS2Recovery` 在
  `Armed=false` 时最多每秒 `Reconfigure()` 一次。
- 无 MPU（AkeMan）：`IMUOK=false`，Auto 转弯只用时间兜底；OLED 行 6
  （0 起，物理第 7 行）的 `I:0`、遥测 bit4 为 0。
- 无 OLED：`displayOK=false`，主环继续；已有显示页连续失败 5 次也关闭。
- DWT 失败：PS2/超声时序不可靠，但主环仍运行（超声 `Trigger()` 在
  `!dwt.IsEnabled()` 时直接返回，`TryRead()` 不会产生新数据）。

---

## 3. 执行模型：单 10ms 节拍

### 3.1 固定 10ms 截止时间网格（两车一致）

两车都用 `time.Sleep` 截止时间网格（`firmware/app/akeman/main.go`、
`firmware/app/arcade/main.go`）：

```go
start := time.Now()
period := 10 * time.Millisecond
next := start
for {
    next = next.Add(period)
    if d := next.Sub(time.Now()); d > 0 {
        time.Sleep(d)                 // 还没到下一格：睡到网格
    } else if d <= -period {
        next = time.Now().Add(period) // 落后超过一拍：跳到新网格
    }
    nowMs := time.Now().Sub(start).Milliseconds()
    // ... 一个控制拍 ...
}
```

为什么不用 `time.Ticker`：TinyGo 的 ticker 通道发送 `time.Time`，会把
zoneinfo/时间格式化等运行时拉进 Flash；在本目标上评估约多占 **33KB**。
Arcade 曾因此逼近 63KB 上限（余量不足 100B，OI-10）；改用固定网格后
Flash 始终留出充裕余量（最新实测见 [`verification.md`](verification.md) §3）。固定网格的语义与
“通道容量 1 的 ticker”一致：落后不超过一拍就立即执行；落后超过一拍就
跳过错过的节拍，绝不连续补跑。

两车共享同一套**节拍约定**：`tick` 从 0 开始，每拍末尾自增；固定分频采样
任务用 `tick % N == 0` 触发，遥测/显示/PS2 恢复用 `nowMs` 时间比较。

### 3.2 周期表（与代码常量一致）

| 任务 | 周期 | 触发 | 代码/常量 | 说明与单拍代价 |
|------|-----:|------|-----------|----------------|
| 控制 + 循迹 | 10ms | 每拍 | `ReadInputs` 每拍读 5 路 GPIO | 控制决策永远最先于显示 |
| UART 命令 drain | 10ms | 每拍最多 4 帧 | `main.go` 的 `frames [4]Frame` | 防止命令风暴饿死控制 |
| PS2 快速读 | 50ms | `tick%5==0` | `ps2ReadTicks` | 单次 0x42，不重试、不 reconfig；目标 ≤5ms |
| 前向 IR（AkeMan） | 50ms | `tick%5==0` | `irReadTicks` | 直接轮询 2 路 GPIO；低有效 |
| 超声 | 50ms | `tick%5==0` | `sonarTriggerTicks` | 先 `TryRead()` 上次结果，再 `Trigger()` 下一次；4m 回波约 23ms |
| MPU（AkeMan） | 20ms | `tick%2==0` | `mpuUpdateTicks` | 一次 14B I2C 读；OLED DMA 在途时跳过本拍 |
| 编码器 + 速度环 | 50ms | `tick%5==0` | `encoderReadTicks` | 16 位增量**只读一次**：供闭环与 counts/s 遥测；`EncValid` 标记新样本 |
| PS2 慢速重连 | ≤1 次/秒 | 时间比较 | `ps2ReconfigIntervalMs` | **仅 `Armed=false`**；armed 时绝不 reconfig |
| 遥测 | 100ms | 时间比较 | `telemetryIntervalMs` | 主环写 26B EVT（10 字节帧头+CRC/Tail+16B 载荷） |
| OLED 重绘 | 250ms | 时间比较 | `drawIntervalMs` | 只写 framebuffer；整帧刷新覆盖全屏 |
| OLED 整帧刷新 | 50ms 最小间隔 | 时间比较 | `flushIntervalMs` | `0x40+1024B` DMA（约 23ms@400k）；忙时丢帧，失败回退阻塞 |
| MPU 启动校准 | 一次性 2s | 启动 | `mpuCalibrateDelayMs` | 只在校准成功时锁存 IMU 可信 |

### 3.3 超时与超拍行为

- 控制顺序固定：输入 → 命令 → 安全/控制 → 执行器 → 应答 → 慢路径 PS2 →
  遥测 → 显示。显示永远在最后。
- 若某拍超过 10ms：两车都在落后 ≤1 拍时立即跑下一拍；落后 >1 拍时跳到
  新网格。都**不补跑**，避免控制振荡或“追帧”。
- 单拍最坏预算（设计目标）：PS2 ≤5ms + MPU ≈0.4ms + OLED DMA **启动**
  开销很小，但 1025B 传输在后台约 23ms；DMA 未完成时显示不清 dirty、不
  重复启动。DMA 在途时 MPU/舵机 I2C 事务被跳过，保证总线不被抢。
  若 DMA 回退阻塞（23ms），显示在控制之后，本拍控制决策已经输出；持续
  超时则调大 `flushIntervalMs` 或降低重绘频率。
- UART 写是阻塞的：4 条应答 + 1 条遥测在 115200 下也可能占数毫秒。主环
  用 `maxBatch=4` 限制每拍工作量；不要增大。
- 所有 I2C 事务有界：OLED 整帧 1025B（DMA 或阻塞回退）、PCA 4B、MPU 14B；
  DMA 在途时其他事务必须跳过。

---

## 4. 每拍数据流

实际主循环（两车一致，命令在控制之前）：

```
PS2 / 循迹 / IR / 超声 / MPU / 编码器
              │
              ▼
        hw.ReadInputs(tick, nowMs) ──> control.Inputs
                                          │
UART RX goroutine                         │
  uart.Buffered/ReadByte                  │
  Decoder.Feed                            │
  Mailbox.Push(帧)                        │
        │                                 │
        ▼                                 │
主环 Pop 最多 4 帧                         │
        │                                 │
        ▼                                 │
comm.HandleBatch(frames, &st, cfg, nowMs) │
  ├─ 修改 control.State（模式/arm/PID/level）
  ├─ 生成 Replies（应答帧）
  ├─ 生成 Actions（舵机/MPU 延迟动作）
  └─ 返回 HostInput 快照
        │                                 │
        └──────────────┬──────────────────┘
                       ▼
        control.Update(&st, in, cfg, nowMs)
          1. UpdateSafety      （失联/超时/arm 门）
          2. handleButtons    （SELECT/START/模式/level）
          3. 当前模式算法      （Manual/Line/Auto/Link）
          4. ApplySafety      （最终输出门：目标/舵机/声呐归零）
          5. 速度环            （EncValid 时推进 PID，输出 PWML/PWMR）
          6. 堵转锁存           （FailsafeStall + 再次 ApplySafety）
                       │
                       ▼ DriveFrame（Left/Right 为目标，PWML/PWMR 为电机占空比）
        hw.ApplyDrive(&st, frame)
          ├─ 电机：Armed && !Failsafe 才 SetSpeed(PWML,PWMR)，否则 Stop
          ├─ 转向舵机 / 声呐舵机（DMA 忙时跳过）
          └─ AkeMan：主机舵机覆盖与缓存
                       │
                       ▼
        for Actions: hw.ApplyAction(action)
          （仅当本拍未 disarm/未切模式；主机舵机/声呐/ResetYaw
            在本拍驱动帧之后生效）
                       │
                       ▼
        for Replies: hw.writeFrame(reply)   （唯一 UART 写者）
                       │
                       ▼
        servicePS2Recovery（仅 disarmed、≤1/s）
                       │
                       ▼
        每 100ms：SendTelemetry → writeFrame
                       │
                       ▼
        ServiceDisplay（250ms 重绘；50ms 最小间隔整帧 DMA）
```

**为什么命令在控制之前**：主机 `SetMode`/`SetReady`/`SetDrive` 必须在同一控制拍
进入 `State`/`in.Host`，否则安全层会用上一拍的 arm 状态或链路时间戳做判断，
导致模式切换慢一拍、Link 保活抖动。真正的“安全先于控制”发生在
`control.Update` 内部：`UpdateSafety` 永远先跑，然后才是按键与模式算法；
最后再经过 `ApplySafety` 和 `hw.ApplyDrive` 双重门。

**为什么动作在驱动帧之后**：主机 `Steering.SetAngle`/`Sonar.SetServoAngle`
是显式定位，应该覆盖本拍安全帧写入的中位，否则 disarm 时主机无法把舵机
调到校准位置。AkeMan 还把动作写成持久覆盖（见 §8），在后续拍继续生效，
直到主机失去调参权限或切换模式。

---

## 5. 安全模型与模式仲裁

### 5.1 状态与锁存

`control.Safety` 只有 `Armed`、`Failsafe`、`Reason`、`PS2OK`、`HostOK`；
代码中没有独立的安全枚举。派生状态：

| 状态 | 条件 | 执行器 |
|------|------|--------|
| `FAILSAFE` | `Failsafe=true`（无论 Armed） | 电机 0、转向中位、声呐 90° |
| `READY` | `Armed && !Failsafe` | 输出控制帧 |
| `DISARMED` | `!Armed && !Failsafe` | 电机 0、转向中位、声呐 90° |

`FailsafeReason`：`None`、`Disarmed`、`PS2Lost`、`LinkLost`、`ModeChange`、
`Protocol`。当前实际锁存的是 `Disarmed`（SELECT/Stop）、`PS2Lost`、
`LinkLost`、`ModeChange`（非法模式号 >3）；`Protocol` 仍预留（OI-20）。

**上电不是 failsafe**：`NewState` 的 `Failsafe=false`、`Reason=None`、
`Armed=false`。没接 PS2 只意味着“未连接”，UI 显示 `DISARMED`。

### 5.2 `UpdateSafety`（`firmware/control/safety.go`）

- **Link 模式**：完全忽略 PS2 健康，但每 tick 用 `in.PS2.Present` 刷新
  `PS2OK` 在线位；`HostOK=true`。链路超时按
  `max(in.Host.LastDriveMs, st.LinkStartMs)` 计算；超过 `LinkTimeoutMs`
  （默认 500ms；配置 ≤0 也回退 500ms，超时永不关闭）→ 停车、`Armed=false`、
  `Failsafe=true`、`Reason=LinkLost`、退回 `Manual`、复位 PID/Line/Avoid。
- **非 Link**：只在 `PS2.Attempted` 的拍更新失败计数。若 `Present=true`：
  清 `PS2FailCount`、`PS2OK=true`、`PS2EverConnected=true`；如果当前锁存
  的正是 `PS2Lost`，清 `Failsafe`/`Reason`（但**不自动 arm**）。
  若 `Present=false`：累计失败；只有“曾经成功连接过”且连续 3 次失败
  （约 150ms）才锁存 `FailsafePS2Lost`；`StopOnLinkLoss=true`（默认）时
  同时 `Armed=false`。
- 从未成功连接过的手柄不会触发 failsafe，只保持 disarmed；慢路径每秒重试
  配置。
- Arcade 硬件层把 PS2 状态拆成 `ps2Present`（握手成功）、`ps2OK`（最近
  一次快读）和 `ps2FailCount`：快读失败立即清 `ps2OK`（安全层开始累计），
  连续 3 次失败才清 `ps2Present`，之后才允许 ≤1 次/秒 `Reconfigure()`；
  AkeMan 同样按 3 次失败拆本地 presence。

### 5.3 按键（`control/mode.go` `handleButtons`）

| 输入 | 非 Link | Link |
|------|---------|------|
| SELECT（电平触发，最高优先级） | 立即 `Stop`：disarm、`FailsafeDisarmed` | `Stop` 后 `SetMode(Manual)`：退出 Link 并 disarm |
| START（边沿） | 切换 arm：未 armed → arm 并清所有锁存；已 armed → 只 disarm | **忽略**（arm 由主机 `SetReady` 决定） |
| L1 / L2 / R1（边沿） | 切 `RC` / `AutoLine`（需 `CAP_LINE`）/ `AutoAvoid`（需 `CAP_AUTO_AVOID`）；切换一律 disarm、PID/Line/Avoid 复位 | 退出 Offboard 并切到对应模式；无对应能力位时直接忽略 |
| R2（边沿） | `RC` 未武装或静止（`\|LY\|<5`）切换 `STEER_ACKERMANN` ↔ `STEER_ARCADE`（仅 `CAP_STEER_SERVO` 生效，切差速时前轮回中） | 忽略 |
| △ / × / □（边沿） | `level` +10 / -10（钳位 `0..MaxLevel(90)`）/ `□` 一键归零（`Level=0`） | 同左（通常无意义） |
| ○（边沿） | `RC(!Failsafe)` 外设舵机一键回中（云台 + 声呐 + 清上位机覆盖） | 忽略 |
| 十字键 ↑↓←→ | `RC(!Failsafe)` 控制二维云台微调（需 `CAP_GIMBAL`，10ms 分频；`SELECT` 拍压过） | 忽略 |

按键只在 `in.PS2.Present` 时处理；`Pressed` 是读包那一拍的脉冲，驱动在
非读拍会清零，所以按住不会连续触发。按键处理在 START 之后运行模式键，
“同时按 START + 模式键”时模式切换胜出并 disarm。应用层把本拍已受理的
主机 `Stop` 写入 `in.SuppressStart`：同一 tick 内非 Link 的 START 被视为
无效，防止 `[Stop, START]` 又立刻重新武装。

### 5.4 `SetMode` 与主机路径

`control.SetMode(st, cfg, mode, nowMs)` 是唯一的“模式回退”路径：

- 非法模式号（>3）→ 回退 `Manual` 并锁存 `FailsafeModeChange`；合法但
  `Auto` 且 `AllowAuto=false`、`Link` 且 `AllowLink=false` → 只回退
  `Manual`，不额外锁存。`FailsafeModeChange` 只经控制 API/测试兜底可达：
  生产主机 `SetMode` 对 >3 返回 `BAD_PARAM` 且不改状态，PS2 只产生合法
  模式，因此它不是正常生产回退。`FailsafeProtocol` 仍预留（OI-20）。
- 任何切换都 `Armed=false`、`PID.Reset()`、`Line=LineState{}`、
  `Avoid=AvoidState{}`。
- 进入 Link：清 `PS2FailCount`，**只清 `PS2Lost` 锁存**（`Disarmed`/
  `LinkLost`/`Protocol` 等保留），记录 `LinkStartMs=nowMs`，`HostOK=true`；
  保持 disarmed，等 `SetReady(true)`。`SetReady(true)` 清全部锁存并 arm。
- 退出 Link：`HostOK=false`、`LinkStartMs=0`；不清已锁存的 failsafe。

主机 `comm` 路径不调用“回退”：非法值返回 `BAD_PARAM`，不支持的模式返回
`UNSUPPORTED`，非 Link armed 的 `SetMode(0/1/2)` 返回 `BUSY`，均不改变
`control.State`。详见 [`protocol.md`](protocol.md) 的权限矩阵。

### 5.5 最终安全门

1. `control.ApplySafety(st, frame)`：若 `!Armed || Failsafe`，强制
   `Throttle/Turn/Left/Right/PWML/PWMR/Steering=0`、`SonarAngle=90`；
   保留 `Mode`、`Flags` 供 UI/遥测。
2. 速度环在安全门之后运行：目标为已门控的 `Left/Right`，只有 50ms 新
   编码器样本推进；堵转锁存时控制层撤销武装、置 `FailsafeStall`，再执行
   一次 `ApplySafety` 清零 PWM。
3. `hw.ApplyDrive`：再次检查 `st.Armed && !st.Failsafe`，满足才
   `motor.SetSpeed(PWML,PWMR)`，否则 `motor.Stop()`。**任何模式/FSM/坦克
   转向都不直接写电机**，因此无法绕过。
4. 避障 FSM 自己也会在 `!Armed` 时立即 `ResetAvoid` 并返回 0（不等超时）；
   执行器层仍是最终兜底。

### 5.6 主机舵机覆盖（AkeMan 特有）

`ApplyAction` 写入的转向/声呐位置会保存为 `hostSteerActive` /
`hostSonarActive` 覆盖。`control.HostAllows(st, PermTune)` 为真的拍
（`!Armed` 或 Link）覆盖优先于驱动帧；`ApplyDrive` 在以下状态转换的
那一拍清除覆盖一次：

- 模式变化（`st.Mode != lastMode`，含进出 Link）；
- 非 Link 下从 disarmed 变为 armed（`st.Mode != ModeLink && Armed && !lastArmed`）；
- 进入 `Disarmed` failsafe：`st.Failsafe && st.Reason==FailsafeDisarmed`，
  且上一拍不在该状态（`!lastFailsafe || lastReason != FailsafeDisarmed`）；
  由 SELECT/主机 `Stop` 触发。

清除后控制帧（含安全中位）重新接管。Arcade 没有转向舵机，`ApplyAction`
只处理 `SonarAngle`；主机声呐位置同样写为持久覆盖，在 `!Armed 或 Link`
期间跨拍保持。Arcade 的 `setSonarAngle` 也按角度缓存（相同则跳过 I2C），
OI-19 已关闭。SELECT 经 `FlagStopped`、主机 Stop 经 `Batch.Stop` 都会在
主环触发 `clearHostOverrides`，重复 Stop/重复 SELECT 也会清覆盖。

---

## 6. 控制算法

### 6.1 坐标与混控

- `throttle`：-100 后退，+100 前进。
- `turn`：-100 左转，+100 右转；`Steering` 与 `turn` 同号供转向舵机。
- 所有输出先 `Clamp100`。

**ArcadeMix（差速车）**

```
left  = throttle + turn
right = throttle - turn
若 max(|left|,|right|) > 100：左右同比例缩放到 100
```

同比例缩放而不是单独截断，避免一侧饱和导致转向比例失真；倒车同样适用。

**AckermannMix（AkeMan）**

```
turn > 0（右）：left = throttle;              right = throttle*(100-turn)/100
turn < 0（左）：left = throttle*(100+turn)/100; right = throttle
turn = 0      ：left = right = throttle
```

外侧轮保持油门、内侧轮按转向幅度减速；倒车时按幅值同样减速。AkeMan 的
转向舵机由 `Steering=turn` 单独驱动（`TurnPulseNs`）。

**正交差速原地转（`STEER_ARCADE`, `throttle=0`）**

```
左转：ArcadeMix(0, -speed) -> left = -speed, right = +speed, Steering = 0
右转：ArcadeMix(0, +speed) -> left = +speed, right = -speed, Steering = 0
```

前轮舵机强制回中 90°（`Steering=0`），用于所有车型的 AutoAvoid 原地转向及 `akeman` 切换至 `STEER_ARCADE` 后的静止原地转（旧 `TankMix` / `AVOID_TURN_ARC` 已合并删除）。

### 6.2 Manual

`firmware/control/manual.go`

```go
throttle = LY * level / 100
turn     = LX * SteeringGainPct / 100       // 不再乘 level
sonar    = (100 - RX) * 180 / 200           // 钳位 0..180（左推 180°..居中 90°..右推 0°，需 CAP_SONAR_SERVO）
若 IRLeft || IRRight 且 throttle > IRThrottleLimit(30)：
    throttle = 30                           // 只限前进，倒车不受限
```

- `LY` 已在 `apprun.PS2Reader` 硬件层取反，前推为正；`LX`/`RX` 右推为正；`RY`/`L3`/`R3` 安全 no-op。
- 转向不乘 level：低速也能打满方向；`SteeringGainPct` 默认 100。
- Manual 也经过 `ApplySafety`；未 arm/失联时无输出。
- `akeman` 在 `STEER_ACKERMANN` 下输出 `Steering=turn` 给 ch0，切 `STEER_ARCADE` 后自动回中；差速车型不写转向舵机。

### 6.3 Line（循迹）

**符号契约**（先定死，避免“测试通过但车反向”）：

- `LineError > 0` 表示线在右侧，`< 0` 表示线在左侧；正 `turn` 右转。
- 驱动只返回原始电平；硬件层取反为逻辑有效（`true`=看到线）。
- 权重默认 `Tracking1Leftmost`：`[-200,-100,0,100,200]`；若 Tracking1
  实际在最右，配置 `LineTracking1Rightmost`，权重整体取反。
- 多路同时有效时取平均；`active=0` 表示丢线，`active>0` 且 `err=0` 表示
  线在正中。

**丢线策略（默认 `SearchThenStop`）**：

- 丢线 ≤ `LineLostMs(200ms)`：沿上次误差符号外推 ±300；上次误差
  为 0 时保持 0；油门降为 `level/2`，慢速搜索。
- 丢线 >200ms：停车；重新看到线后恢复。
- `LostLineContinue`：一直半速搜索；`LostLineStop`：一丢线立即停车。

**PID 与转向**（`line.go`、`pid.go`）：

```
raw     = pid.ComputeErrorDt(err, dtMs) / 1000
maxTurn = clamp(level*2, 30, 100)
turn    = clamp(raw, ±maxTurn)
throttle = level
```

- 默认 AkeMan `Kp=300, Ki=0, Kd=800`；Arcade `Kp=300, Ki=0, Kd=0`；增益
  与输出均按 ×1000 约定。
- `ComputeError` 直接接收“目标-当前”误差，正误差 → 正输出；不再用
  `Compute(0, err)` 的隐式取反。
- `maxTurn` 随速度增长但最低 30，保证慢车也能修正。
- 切模式、Link 超时退出时 `PID.Reset()`；丢线停车本身不额外 Reset
  （开放问题 OI-17）。
- 声呐舵机在 Line 下保持 90°。

**标定**：把线放在 Tracking1 下方，OLED 行 4（0 起，物理第 5 行）的
`E:`（AkeMan）/`Trk:`（Arcade）应为负且车向左修正；
若相反，先切换 `LineOrder`，不要改 PID 符号。

### 6.4 Auto / 避障（仅 AkeMan）

触发：`SonarValid && 0 ≤ dist < ObstacleDistThresholdMM(350)` 或左/右 IR
任一触发。`UpdateAvoid` 是非阻塞 FSM，每拍只推进一个状态：

```
Idle ──障碍──> Stopping(100ms) ──> ScanSet(i=0)
ScanSet ──命令角度──> ScanSettle(250ms) ──> ScanSample(记录/下一角)
ScanSample ──i<4──> ScanSet；i=4 ──> Choose
Choose ──IR 融合/选最大/45° 优先/全阻塞 180°──> Turn
Turn ──yaw 达标或超时──> Cooldown(300ms) ──> Idle
任意状态 ──!Armed/失联──> Idle + 输出 0 + 声呐 90°
```

关键实现：

- **扫描角**：`[180,135,45,0]`（左 90/左 45/右 45/右 90），中心 90°。
  每角 `ScanSet` 一拍命令角度，再等 `ScanSettleMs=250ms` 采样。
- **采样**：`DistValid=false` 或 `dist<0` 记 `999mm`；有效值来自硬件保存的
  最近一次有效距离（150ms 有效窗），不会被 `-1` 覆盖。
- **IR 融合**：左 IR 把扇区 0/1（左 90/左 45）置 0；右 IR 把扇区 2/3
  （右 45/右 90）置 0。IR 否决整侧，防止声呐锥角漏掉低矮/窄障碍。
- **选向**：取最大距离。若最优是外侧 90° 扇区且相邻 45° 与它相差
  ≤`AvoidPrefer45HysteresisMM(100mm)`，优先 45°，减少过转。
- **全阻塞**（四个方向都 <350mm）：180° 调头；默认向左；若仅左侧 IR
  触发则向右（远离障碍侧）。
- **转向**：
  - `Tank`（默认）：前轮中位，左右轮反向，`TankTurnSpeedPct=50`；
  - `Arc`：前轮打向目标方向，`ArcTurnThrottlePct=60`，Ackermann 混控。
  - 目标 45/90/180°，容差 `TurnToleranceCentiDeg=500`（5°）；
    超时 2.5/3/4s。
  - `avoidTurnDone` 在 `IMUOK && YawSign!=0` 时按
    `delta=(yaw-start)*YawSign` 判断；否则只用超时。`YawSign=0` 等价于
    禁用 yaw 判断。无 IMU 或未校准（`IMUOK=false`）不会无限旋转。
- **冷却**：300ms 内不动轮，防止障碍仍在阈值内时立刻重复触发。
- **超时边界**：已实现整次避障硬上限 `AvoidMaxTotalMs=10000`（10s，OI-11 已关闭），超时自动退出回 `Idle`；45° 滞后优先仅在相邻 45° 扇区本身未阻塞（≥ 350mm）时生效。

### 6.5 Link（UART 控制）

`firmware/control/link.go`

- 只有主机 `System.SetMode(Link)` + `System.SetReady(true)` 才能进入并 arm；
  不要求 PS2 在线。进入 Link 只清 `PS2Lost`；`SetReady(true)` 清全部锁存
  并 arm，`SetReady(false)` 只清 `Armed`。
- `Chassis.SetDrive(throttle,turn)` 或 `SetWheel(left,right)` 仅在
  Link + armed 时接受；同一批只保留最后一条被接受的驱动命令（Drive 清除
  先前的 Wheel，Wheel 清除先前的 Drive）。
- **最后一条被接受的驱动命令在 `comm.Handler` 中锁存**，armed Link 期间
  每拍回放到 `Batch.Host`（`DriveSet`/`WheelSet` 带原值）。因此 20Hz 主机
  不再产生“10ms 驱动 + 40ms 停车”的脉冲；主机停止发送后车保持最后速度，
  直到超过 `LinkTimeoutMs`（默认 500ms）。锁存在更新的驱动命令、`Stop`、`SetReady`、模式切换/
  退出 Link（含超时退出）时清除；被拒绝的驱动不更新锁存。`updateLink`
  本身仍只消费 `Host.DriveSet/WheelSet`，未改。
- 超过 `LinkTimeoutMs`（默认 500ms；配置 ≤0 仍回退 500ms，永不关闭）无
  有效驱动（从 `max(最后驱动, 进入 Link)` 起；回放不刷新时间戳）→ 停车、
  disarm、`LinkLost`、退回 Manual、复位 PID/Line/Avoid。
- **Link 心跳刷新条件**：只有格式正确的 `SetDrive/SetWheel`（即使被权限
  拒绝也会刷新）、`SetMode(Link)`、`SetReady(true)`。`Ping/Status/
  SetTelemetry` 和调参帧不带心跳；因此 disarmed Link 也会超时，host 应在
  进入 Link 后 500ms 内 arm（GUI 的 Link+Arm 一键完成）。
- PS2 模式键（`L1`/`L2`/`R1`/`Square`，受车型 `DisallowLine`/`AllowAuto` 约束）退出 Link 并 disarm；SELECT 急停并退出到
  Manual；START 在 Link 中被忽略。
- 主机 `Stop` 停车/disarm/`Reason=Disarmed`，清主机舵机覆盖，但**留在
  Link** 并重启 `LinkTimeoutMs` grace，主机可再 `SetReady(true)`。
- PS2 SELECT 同样停车/disarm 并清覆盖（经 `FlagStopped`），在 Link 下
  退出到 Manual。
- 退出 Link 一律 `Armed=false`；Link 模式不写入 Flash。

### 6.6 模式选择小结

| 入口 | 行为 |
|------|------|
| PS2 按键 | 调 `control.SetMode`，会回退 Manual、清 PID/Line/Avoid/速度环、disarm |
| 主机 `System.SetMode` | 先校验权限/配置；拒绝时状态不变；接受时调 `control.SetMode` |
| 未知/损坏 mode | `control.Update` 兜底 `SetMode(Manual)` 并 disarm |

### 6.7 编码器闭环速度环（`control/speed.go`）

```
target = DriveFrame.Left/Right（安全门之后）
setpoint = target × MaxPulses / 100         每 50ms 期望脉冲
actual   = rawDelta × EncoderSign
e        = setpoint - actual
Δu       = Kp(e-e₁) + Ki e + Kd(e-2e₁+e₂)   （×1000）
corr    += Δu/1000                          （累计闭环修正量并抗饱和钳位）
u        = target + corr
         → Clamp ±100 → SlewLimit → MinPWM 死区 → 堵转判定（开环模式同样经过 SlewLimit）
```

- 50ms 周期：低速时脉冲窗口太短会量化抖动；20Hz 仍远快于机械响应。
- 前馈 `target` 让响应快；增量 PID 天然抗积分饱和；`Ki` 消除静差。
- `EncValid` 只在硬件读取增量的 tick 为真；其余 tick 保持上周期 PWM。
  目标为 0 时 `SetTarget(0,0)` 清 PID/堵转/PWM；换向也清对应轮历史。
- 堵转：`|u|≥StallPWM` 且 `|actual|<MaxPulses/10` 连续超过 `StallCycles`
  → 双轮锁 0；控制层撤销武装并锁存 `FailsafeStall`，必须 START/SetReady
  清除。锁存后下一拍目标清零会复位 `SpeedState`，但 failsafe 保持。
- `SetSpeedPID/SetClosedLoop/SetMaxPulses` 直接修改 `st.Speed`；硬件在下一个
  50ms 样本使用，不需要 Action。
- 默认 `MaxPulses=370` 是 JBG520 估算值，**必须实车标定**；未标定前不得
  声称速度稳定。

---

## 7. 协议 / comm 调用链

### 7.1 接收链（唯一 goroutine）

```
UART1 RX 中断/缓冲
  → uart.Buffered() / uart.ReadByte()      （firmware/*/main.go uartReceiverTask）
  → protocol.Decoder.Feed(b)               （逐字节状态机，失败回找 AA 55）
  → mailbox.Push(frame)                    （8 槽 SPSC 环，满则丢新帧并置 overflow）
```

RX goroutine **只做字节解析**：不写 UART、不碰 I2C、不读写 `control.State`。
这是为了避免旧版 Arcade 的“RX goroutine 直接写 PCA9685”竞态和 nil panic。

### 7.2 主环处理链

```
主环每拍 Pop 最多 4 帧
  → comm.Handler.HandleBatch(frames, &st, cfg, nowMs)
       ├─ 只处理 TypeReq；RSP/EVT 忽略
       ├─ 按 DEV 分发 System/Chassis/Steering/Sonar/Line/IMU
       ├─ 修改 State（Stop/SetMode/SetReady/SetPID/SetLevel）
       ├─ 生成 Reply（RSP，DEV/CMD/SEQ 回填，载荷首字节结果码）
       ├─ 生成 Action（舵机/声呐/ResetYaw 的延迟硬件动作）
       └─ 返回 Batch.Host（本拍 HostInput + 持久 LastDriveMs）
  → in.Host = batch.Host
  → control.Update(...)  使用本拍 HostInput 做安全/Link 判断
  → hw.ApplyDrive(...)
  → 执行 Actions
  → 写 Replies（主环是唯一 UART 写者）
```

- `maxBatch=4`：每拍最多处理 4 帧、4 条应答、4 个动作。超过的帧留在
  mailbox 里等下一拍；mailbox 满时丢新帧。
- `Batch.Host.LastDriveMs` 由 `comm.Handler` 跨拍保存。armed Link 期间，
  Handler 锁存最后一条被接受的 Drive/Wheel 并每拍回放；更新的驱动覆盖旧
  值，`Stop`/`SetReady`/模式切换/退出 Link 清空锁存。`DriveSet`/`WheelSet`
  表示本拍回放或本批接受的驱动：Drive 清除先前的 Wheel，Wheel 清除先前
  的 Drive。`Stop`/`SetReady`/模式/arm 转换会清掉本批更早接受的
  Drive/Wheel（之后接受的驱动帧仍可重新设置）；动作则按 stop-wins 处理
  （见下一条）。
- 主环在 `comm.HandleBatch` **之前**保存 `prevArmed/prevMode`，因此同批
  主机 `SetMode`/`SetReady` 与 PS2 状态变化都算“本拍状态迁移”。只要本拍
  武装状态或模式发生变化（任一方向：SELECT/模式键/Link 超时或 host 命令
  导致的 disarm，START/SetReady 导致的 arm，模式切换），整批 `Actions`
  跳过；含被接受的 Stop（含重复 Stop/SELECT，即使无状态迁移）同样整批
  跳过。这样 `ApplyDrive` 已输出安全中位后，先前接受的舵机动作不会再次
  转动舵机或重新锁存主机覆盖。comm 在 `Stop`/`SetReady`/模式转换时清空
  已排队动作，`HandleBatch` 末尾在 Stop 时再统一清一次：Stop 赢过整批，
  本批全部动作作废（包括 Stop 之后到达帧追加的动作，不限于更早帧）。
  主机 Stop 还经 `in.SuppressStart` 抑制同拍 PS2 START 重新武装。
- 只读命令（`Sonar.Read`、`Line.Read`、`IMU.ReadYaw`）当前只回
  `OK`，不携带测量数据；实时数据走 100ms 遥测 EVT 或 OLED。
- `System.GetStatus` 是例外，当前固件返回 7 字节载荷：
  `[result, mode, armed, level, flags, caps_hi, caps_lo]`（上位机向下兼容旧版 5B）。
  `flags` bit4 与遥测同口径，表示实时 `st.IMUOK`；静态硬件能力统一由尾部 2B 大端 `caps`
  （`control.Caps`）上报，bit3（障碍）恒 0；`Line.Active` 每 tick 刷新，Link 中 `PS2OK`
  每 tick 按最近读取刷新。
- 车型能力检查先于权限/武装：基于 `cfg.Caps` 位掩码，`arcade`（无 `CAP_STEER_SERVO`）的
  `Steering.SetAngle/SetPulse/Center`（ch0）与 `Chassis.SetSteer` 直接返回
  `UNSUPPORTED`，不会回 `OK` 假成功。
- 坏帧/CRC 错/截断不会产生 `BAD_FRAME` 应答；解码器直接丢弃并重同步。
  `ResultBadFrame` 预留给将来显式校验。
- host 侧 `Conn.Poll/Request` 会把同一次串口 Read 解出的多余帧放入 pending
  队列（上限 32，满时丢最旧），下次 `Poll`/`Request` 先取队列；避免一次
  读带出遥测 + 响应时丢掉非匹配帧。

### 7.3 动作执行

| Action | AkeMan | Arcade |
|--------|--------|--------|
| `ActionSetPID` | 无硬件动作（comm 已改 `st.PID`） | 同左 |
| `ActionSetLevel` | 无硬件动作（comm 已改 `st.Level`） | 同左 |
| `ActionSteeringAngle` | 0..180 → turn → `TurnPulseNs` → ch0；持久覆盖 | 忽略 |
| `ActionSteeringPulse` | 线单位 µs 已在 comm 换算 ns；夹到 `MinPulseNs..MaxPulseNs` → ch0；持久覆盖 | 忽略 |
| `ActionSteeringCenter` | `TurnPulseNs(0)`（含 trim）→ ch0；清除覆盖 | 忽略 |
| `ActionSonarAngle` | 0..180 → ch1；持久覆盖 | 0..180 → ch1；持久覆盖（override + 写缓存） |
| `ActionResetYaw` | 仅当 MPU 存在、已校准且 Healthy 时 `ResetYaw` | 忽略 |

动作在 `ApplyDrive` 之后执行，因此主机定位覆盖本拍安全中位；两车的持久
覆盖都在后续拍继续生效（见 §5.6）。**stop-wins 动作契约**：本批一旦含被
接受的 host Stop，整批动作全部丢弃（包括 Stop 之后到达帧追加的动作）；
重复 Stop/重复 SELECT（无状态迁移）同样跳过动作批；本拍任一方向的 arm/
模式变化也丢弃整批动作；host Stop 另经 `SuppressStart` 阻止同拍 PS2 START
重新武装。这样 `[SteeringAngle, Stop]` 不会在安全中位之后移动舵机。

---

## 8. 执行器映射

### 8.1 电机（TB6612FNG）

`firmware/driver/motor/{logic,tb6612}.go`

- `SetSpeed(left,right)`，范围 -100..100；`Direction` 按真值表给出
  `IN1/IN2`：正转 1/0、反转 0/1、零速 0/0（滑行）。`Duty(mag,top)` 做
  `mag*top/100`。
- **没有 `-1` 哨兵**：`-1` 是合法 1% 倒车。
- PWM TIM4，默认 `Period20kHz=50µs`；`Stop()`=滑行，`Brake()`=IN1=IN2=1
  短路刹车。
- STBY 高有效：PCB 默认硬件上拉（`motorHasSTBY=false`，不配置 PB0）；
  若模块接 GPIO，置 true 并由 PB0 驱动。
- 构造时 PWM `Configure` 或 `Channel` 失败立即 panic（引脚接错/不属于
  TIM4 不能静默驱动错误通道）。
- `hw.ApplyDrive` 只写 `frame.PWML/PWMR`；目标 `Left/Right` 由控制层保留
  给 UI/遥测，闭环关闭时两者相等。
- 旧 L298N 实现已归档到
  `legacy/firmware/driver/motor/l298n.go`，不得在生产引用。

### 8.2 转向舵机（AkeMan ch0）

`control.TurnPulseNs(turn, cfg.Servo)`：

```
center = MidPulseNs + TrimNs
turn<0: pulse = center + turn*(center-MinPulseNs)/100
turn>0: pulse = center + turn*(MaxPulseNs-center)/100
turn=0: pulse = center
最终夹到 [MinPulseNs, MaxPulseNs]
```

- AkeMan 默认 `Min/Mid/Max = 1_166_666 / 1_500_000 / 1_833_333 ns`，
  `TrimNs=50_000`，因此**实际中位 1.55ms**；turn=0 与 Stop/安全帧使用
  同一中位。
- `Min/Max` 是机械端点，trim 不会把脉宽推出端点。
- `SetAngle(0..180)` 主机命令映射到 turn `(angle-90)*100/90`，再走
  `TurnPulseNs`；90° 是中位。`SetPulse` 直接使用 µs×1000，并夹到
  `Min..Max`。
- AkeMan 缓存上次脉宽，相同则跳过 I2C；Arcade 不写 ch0。

### 8.3 声呐舵机（两车 ch1）

- `servo.SetAngle(ch1, 0..180)`：线性映射到驱动器的 0.5–2.5ms，90°=1.5ms。
- `ApplySafety` 在未 arm/failsafe 时强制 90°。
- Automatic 扫描角 `[180,135,45,0]`；Manual 由 RY 控制；Line 保持 90°。
- 两车都缓存角度（相同则跳过 I2C）。Arcade 在 `!Armed 或 Link` 下把主机
  `SetServoAngle` 写成持久覆盖；Link 下 `updateLink` 返回 `SonarAngle=-1`
  表示保持不动（disarm/failsafe 时安全帧仍写 90°）。

### 8.4 编码器

- 左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7）（以 `firmware/board/board.go` 为准），4 倍频，16 位 ARR=0xFFFF。
- 驱动构造时校验定时器与引脚：TIM1=PA8/PA9、TIM2=PA0/PA1（顺序可交换，
  只改变计数方向）、TIM3=PA6/PA7、TIM4=PB6/PB7；不匹配启动 panic，避免
  运行期静默读到 0。
- `Get()` 返回距上次调用的增量；`GetTotal()` 为累计。
- 两车每 **50ms** 读一次增量：原始 delta 交给 `SpeedState`，同时换算
  `counts/s = delta * 1000 / 50 = delta * 20` 并饱和 int16，供 UI/遥测。
  遥测读取缓存，**不得再调用 `Get()`**，否则会吞掉速度环的脉冲。
- 两车都丢弃启动后第一个 50ms 增量（定时器使能前的配置毛刺/不完整窗口）。
- 闭环默认开启；`MaxPulses`/`EncoderSign` 未标定时先 `closedloop 0`。

### 8.5 其他驱动加固

- **MPU6050**：yaw 用 int64 累加，输出时饱和到 int32（不按补码回绕）；
  `ResetYaw` 同时把 `lastTime` 重置为当前时刻，避免下一次 Update 把重置前
  的时间间隔乘到新 yaw；采样复用 `Dev.reg [1]byte` 与固定 14B 缓冲，不再
  每样本新建切片。
- **DWT**：解锁写 `DWT_LAR=0xE0001FB0`（Cortex-M3 通常未实现该寄存器，
  写入被忽略属正常）；`dwt.Enable()` 失败只降级 PS2/超声时序。
- **PS2**：0x45 查询得到的手柄类型按 `DS2_*` 原始编码映射
  （`0x03` DualShock2、`0x01` DualShock、`0x02` GuitarHero、
  `0x0C` legacy DualShock）。
- **超声**：`TryRead()` 在 `interrupt.Disable()` 临界区内读取并清除新数据标志，
  保证每份回波恰好消费一次；ISR 只记录脉宽。
- **编码器/电机**：构造期校验引脚/定时器并在错误时 panic（见 §8.1/§8.4）。

---

## 9. OLED 显示

### 9.1 驱动与刷新

`firmware/driver/oled`、`driver/oled`

- 上电前 `oled.RecoverI2C(PB6, PB7)` 用 9 个 SCL 时钟 + STOP 解除从机
  SDA 死锁；两车 `newHardware` 在 I2C1 Configure 前调用。
- 显存 1024B：8 页 ×128B，字节索引 `page*128+x`，bit `y&7`。
- `fb.Buffer` 有每页 dirty 标记；`Draw` 只写 framebuffer，不碰 I2C。每行在
  复用的 64B 栈缓冲中用 `append` + `textfmt.AppendItoa` 组装，再经
  `ShowLineBytes` 写入；250ms 重绘零堆分配。
- 初始化切**水平寻址**（`0x20 0x00`）、列 0..127、页 0..7；整帧发送
  `0x40 + 1024B`，控制器自动跨页。
- `Flush()` 先用 `0x00` 控制字节发 `0x21/0x22` 全屏窗口，再把
  `stage`（含 0x40）交给 DMA1_Channel6 → I2C1_TX；整帧均由 DMA 发送。
  `Busy()` 轮询 TC、等 BTF、发 STOP；DMA 不可用/启动失败/启动超过 100ms
  墙钟未完成时 abort 并回退阻塞 `Tx`（约 23ms）。
- DMA 忙时新的 Flush 丢帧；成功（含 DMA 已启动）清全部 dirty。连续 5 次
  发送失败 → `displayOK=false`，主环继续。
- 每 250ms 重绘；`flushIntervalMs=50` 为整帧最小间隔。`FlushPage` 保留为
  调试/回退（阻塞两笔事务：命令窗口 7B + 数据窗口 129B）。
- **I2C 互斥**：DMA 在途时 PCA9685 写与 MPU 采样先查 `hw.i2cBusy()`，
  忙则跳过本拍；不得在控制路径 `Wait()`。

### 9.2 8 行布局

行号从 0 开始（物理第 N+1 行，屏幕最顶行是行 0）。

AkeMan：

| 行（0 起） | 内容 |
|---:|------|
| 0 | `AkeMan <MODE> ARMED/DISARMED` |
| 1 | 距离、左/右 IR、yaw（整度） |
| 2 | 油门、转向 |
| 3 | level、5 路循迹逻辑位 |
| 4 | 上次线误差 `E:`、PID 修正后的 `Raw:` |
| 5 | 左右编码器 counts/s |
| 6 | 避障相位、PS2、IMU 可信、Link |
| 7 | 版本 `v2.0`、failsafe 原因、`CL:` 闭环开关 |

Arcade 行 0/1/2/3/5/6（0 起）对应简化内容；行 4（0 起，物理第 5 行）为
`Trk:` + line active；行 6（0 起，物理第 7 行）为
`PS2:<present> Link:<0/1> FS:<0/1>`。

---

## 10. 关键代码路径（带“为什么”）

| 路径/函数 | 作用 | 为什么在这里/这样写 |
|-----------|------|---------------------|
| `firmware/app/akeman/main.go:76-95`、`arcade/main.go:73-100` | `time.Sleep` 固定 10ms 网格 | 避免 `time.Ticker` 的 zoneinfo/格式化运行时（约 33KB Flash）；落后超一拍跳网格，不补跑。两车一致，OI-10 关闭 |
| `firmware/*/main.go` 主循环 | 输入→命令→控制→执行→应答→遥测→显示 | 固定顺序；控制先于显示；命令先于控制以保证同拍生效 |
| `control/mode.go:28-57` `Update` | 安全→按键→模式→`ApplySafety` | 唯一控制入口；任何模式都不能绕过最终门 |
| `control/safety.go:25-75` `UpdateSafety` | PS2 失联/Link 超时/arm 锁存 | 安全状态集中；不在各模式里散落 `if Ready` |
| `control/safety.go:97-124` `SetMode` | 模式切换统一复位 | 防止旧 PID/丢线/避障状态跨模式污染 |
| `control/safety.go:147-158` `ApplySafety` | 最终输出门 | 未 arm/failsafe 时强制停车/中位；执行器层再兜底 |
| `control/avoid.go:67-169` `UpdateAvoid` | 非阻塞避障 FSM | 每拍只推进一个状态，不阻塞主环；`!Armed` 立即复位 |
| `control/avoid.go:211-267` `avoidChoose` | IR 融合/选向/45° 优先/180° | 传感器否决与转向选择集中，可单元测试 |
| `control/avoid.go:273-293` `avoidTurnDone` | yaw/超时结束 | 无 IMU 时必须靠时间兜底，避免无限旋转 |
| `control/line.go:17-35` `LineError` | 5 路权重/顺序/平均 | 符号契约可测试；驱动只读电平 |
| `control/line.go:43-72` `UpdateLine` | 丢线符号与时间 | 修复旧版“反方向搜索”bug |
| `control/actuator.go:17-58` 混控 | Arcade/Ackermann | 两车算法不同，纯函数共享但不合并策略 |
| `control/actuator.go:73-94` `TurnPulseNs` | trim/端点/钳位 | 统一 turn=0、Stop、安全帧的中位 |
| `control/actuator.go:62-68` `TankMix` | 坦克转向 | 只输出轮速，仍经安全门 |
| `pkg/protocol/frame.go:70-91` `Encode` | 固定缓冲编码 | 不分配；写调用方数组 |
| `pkg/protocol/frame.go:148-234` `Feed` | 逐字节解码/重同步 | 噪声/截断不 panic；失败回找 `AA 55` |
| `pkg/protocol/mailbox.go:34-56` | SPSC 8 槽 | RX 不阻塞控制；主环不阻塞 RX |
| `firmware/comm/batch.go` `HandleBatchWithStopInto` | 请求→状态/应答/动作 + 锁存驱动回放 | 权限与命令语义集中；四车共用 |
| `firmware/comm/chassis.go` `chassis` | Drive/Wheel/PID/Level/SpeedPID/HeadingPI 权限与载荷 | 驱动只在 Link+armed；参数只在可调时 |
| `firmware/internal/apprun/peripherals.go` `ReadInputs` | 周期采样/有效窗/摇杆 `LY`/`RY` 取反 | 所有硬件读在主循环；PS2/超声/IR/MPU 分频 |
| `firmware/internal/apprun/peripherals.go` `ApplyDrive` | 唯一电机驱动写入点；同时写安全/控制舵机帧 | 安全门 + 主机覆盖 + 写入缓存；主机动作由 `ApplyAction`、初始化由构造写舵机 |
| `firmware/internal/apprun/peripherals.go` `ApplyAction` | 主机舵机/云台/MPU 动作 | 动作在驱动帧后生效，定位覆盖安全中位 |
| `firmware/internal/apprun/oled_ui.go` `Draw` & `apprun/runtime.go` `DisplayRunner` | 250ms 重绘/50ms DMA 启动/100ms 强断/5 次失败关闭 | 显示让位控制；缺失面板不拖垮主环 |
| `firmware/comm/actuators.go` `steering`/`imu` | 车型能力检查（`HasSteeringServo`/`HasGimbal`/`HasIMU`） | 无对应外设先返回 `UNSUPPORTED`；`SetPID` 增益 `0..10000`；`SetPulse` µs 夹到标定范围 |
| `pkg/transport` | 统一串口/UDP 传输层与请求匹配（供 `edge/agent`、`host/{ioctl,gamepad}` 共用） | 透明支持 `serial://` 与 `udp://` 端点 |
| `driver/motor/logic.go` `Direction/Duty` | TB6612 真值表/占空比 | `-1` 合法 1% 反转；越界 clamp；纯逻辑 host 测试 |
| `driver/ps2/playstation.go` `ReadGamepadFast`/`ReadGamepad` | 单次 0x42 / 最多 5 次重试+重配 | 50ms 快路径不拖垮 10ms 环；示例/自检用稳健路径 |
| `driver/sonar/hcsr04.go` `TryRead` | 单次消费回波 | 未就绪返回 false，不覆盖历史有效值 |
| `driver/oled/device.go` `Flush`/`Busy` | 整帧 DMA 非阻塞刷新 | `0x40+1024B`；DMA1_Channel6/I2C1_TX；忙丢帧、超时回退阻塞；`FlushPage` 仅调试 |
| `driver/servo/servo.go:38-50` `pulseToTick` | 脉宽→PCA tick | 夹到 0.5–2.5ms；12 位 off tick |

---

## 11. 调参指南

> 所有参数都是**默认值，未实车验证**。每次只改一项，把结果写入
> [`verification.md`](verification.md)；不要用“改控制符号”修方向。

### 11.1 参数位置

- 车型参数：`firmware/app/akeman/config.go`、`firmware/app/arcade/config.go` 的
  `var cfg = control.Config{...}`。
- 周期/通道常量：同文件底部 `const`。
- 运行时可通过主机改 `PID`、`level`、舵机位置；只在 `!Armed` 或 Link 时
  允许；**不写 Flash**，重启回默认值。

### 11.2 编码器速度环

| 参数 | 默认 | 调法 |
|------|-----:|------|
| `Speed.Enabled` | true | 首次可 `closedloop 0` 开环验证方向/接线 |
| `MaxPulsesL/R` | AkeMan 422/418；Arcade/Follow 370/370 | **实测满速直行 50ms 脉冲数**；两轮分开 |
| `EncoderSignL/R` | 1 | 前进计数递增为 1，递减为 -1 |
| `MinPWM` | 5 | 电机死区补偿；太小不转，太大低速抖动 |
| `Kp/Ki/Kd` | AkeMan 180/50/0；Arcade/Follow 150/50/0 | 实测 `Kp=100–250` 最稳（`≥500` 易振荡），`Ki` 消静差，`Kd` 通常 0 |
| `SlewLimit` | AkeMan 25；Arcade/Follow 30 | 每 50ms PWM 最大变化；冲击大时降低 |
| `StallPWM/StallCycles` | 60/20 | 1s 无脉冲判堵转；误锁时先查编码器/机械 |

流程：架起车轮 → `closedloop 0` 验证方向/PWM → 开环满速实测脉冲数 →
`maxpulses` → `speedpid` → `closedloop 1`。任何 `EncoderSign/MaxPulses/
speedpid` 变更后重做 A7–A9（旧称 HW-13..HW-16）。未标定前不得声称速度稳定。

### 11.3 PID（Line）

| 参数 | AkeMan | Arcade | 调法 |
|------|-------:|-------:|------|
| `LineKp` | 300 | 300 | 先调 Kp：从小 level 开始，直到能跟随弯道且不明显左右摆；过大振荡 |
| `LineKi` | 0 | 0 | 一般保持 0；有恒定偏置且 Kp 不够时再加，注意 `LineMaxIntegral=100000` |
| `LineKd` | 800 | 0 | 抑制过冲；噪声大/抖动时降低或保持 0 |
| `LineMaxIntegral` | 100000 | 100000 | 抗饱和；Ki=0 时无效果 |
| `LineLostMs` | 200 | 200 | 丢线搜索窗；越大搜索越久才停车 |
| `LostLinePolicy` | SearchThenStop | SearchThenStop | 可选 Continue/Stop |
| `LineOrder` | Tracking1Leftmost | Tracking1Leftmost | **先标定这个，再调 PID** |

增益按 ×1000：`300` 表示 0.300。主机 `pid 300 0 800` 与代码同单位。
`maxTurn=clamp(level*2,30,100)` 是硬约束；若转向不足，先确认 level 和
机械转向，不要盲目加 Kp。

### 11.4 转向中位 trim

- `Servo.TrimNs`：AkeMan 默认 `50_000`（+50µs），即实际中位 1.55ms；
  Arcade 未用。
- 标定：disarm 下让 `turn=0`（或主机 `servo 0 90`），观察前轮是否正前；
  偏左/偏右时以 10–20µs 为步长改 `TrimNs`，直到直行不跑偏。
- `MinPulseNs/MaxPulseNs` 是机械端点；不要为了“多打一点”去改端点，
  先把舵机臂/连杆装正。`TurnPulseNs` 会夹紧，trim 不会越界。
- 注意 `Steering.SetPulse` 的线单位是 **µs**，`TurnPulseNs`/`TrimNs` 是
  **ns**；不要把 1500 填进 ns 参数。

### 11.5 YawSign（AkeMan Auto）

- 默认 `YawSign=1`。它只在 `avoidTurnDone` 里应用一次；MPU 驱动本身固定
  `SetYawAxis(YawAxisY, 1)`，不会二次取反。
- 标定：手动让车右转，观察 OLED 行 1（0 起，物理第 2 行）的 yaw（整度）
  或遥测 yaw：
  - 右转 yaw 增大 → `YawSign=1`；
  - 右转 yaw 减小 → `YawSign=-1`；
  - 不想用 yaw 结束 → `YawSign=0`，只用 2.5/3/4s 超时。
- 若符号错，Auto 会一直转到超时（表现为每次转向都比目标大）；先修
  `YawSign`，不要改目标角。

### 11.6 阈值与避障

| 参数 | 默认 | 影响 |
|------|-----:|------|
| `ObstacleDistThresholdMM` | 350 | 触发/全阻塞判定；也用于遥测 obstacle flag |
| `SonarValidWindowMs` | 150 | 最近有效距离的保鲜期（3×50ms）；太小会频繁 `--` |
| `ScanSettleMs` | 250 | 每角等待；太小舵机未到位、距离失真；太慢反应迟 |
| `AvoidCooldownMs` | 300 | 防止同一障碍重复触发 |
| `AvoidPrefer45HysteresisMM` | 100 | 45° 优先的容差；越大越倾向小角度 |
| `TankTurnSpeedPct` | 50 | Tank 转向轮速；打滑/过冲时降低 |
| `ArcTurnThrottlePct` | 60 | Arc 转向油门；半径/速度权衡 |
| `Turn45/90/180TimeoutMs` | 2500/3000/4000 | 无 IMU 或 yaw 不达标时的兜底 |
| `TurnToleranceCentiDeg` | 500 | yaw 容差 5°；太小易超时 |
| `IRThrottleLimit` | 30 | Manual 前向 IR 限速；只限前进 |
| `SteeringGainPct` | 100 | Manual 转向权限；不乘 level |
| `MaxLevel` | 90 | level 硬上限 |

### 11.7 扫描

- 角序 `[180,135,45,0]` 固定；`90` 为中心/安全位。
- 一次完整扫描 ≈100ms 停车 + 4×(10ms 设置 + 250ms settle + 10ms 采样)
  ≈1.1–1.2s；转向另计 2.5–4s 超时。
- 若反应太慢：优先降 `ScanSettleMs`（需确认舵机到位），或实车评估改成
  连续扫描（需要改 FSM，不在当前范围）。
- 若扫描角度与车头不符：检查声呐舵机安装/连杆，必要时改
  `avoidScanAngles`（同步改硬件的 `setSonarAngle` 语义）。

### 11.8 LineOrder 标定

1. 把线放在 `Tracking1` 正下方。
2. OLED 行 4（0 起，物理第 5 行）的 `E:`（AkeMan）/`Trk:`（Arcade）应为
   负数（线在左），车应向左修正。
3. 若该值为正或车向右修正：把 `LineOrder` 改为
   `LineTracking1Rightmost`，重新测试。
4. 不要通过改 PID 的 Kp/Kd 符号来“修方向”；那会破坏丢线搜索方向。

---

## 12. 故障排查

| 现象 | 可能原因 | 检查 | 处理 |
|------|----------|------|------|
| 上电无日志、LED 不闪 | 供电/晶振/烧录错误 | 3.3V、SWD、串口 TX/RX 交叉、115200 | 重新烧录；检查电源；确认 `-target=bluepill` |
| OLED 全黑 | 地址/接线/上拉/初始化失败 | 0x3C、PB6/PB7、4.7k 上拉、共地 | 断电重启；检查 `displayOK`（5 次整帧失败会关闭显示） |
| I2C 卡死/整机卡住 | 总线被拉低、无恢复、DMA 在途时抢总线 | SCL/SDA 电平、器件供电、线长、`hw.i2cBusy()` 是否漏查 | 断电重启；降到 100kHz；缩短线；检查 OLED `Busy()` 超时回退 |
| 手柄无反应 | 未配置/接线/供电 | PA5/PA4/PA3/PA2、3.3V、DAT 上拉 | 启动日志看 PS2；disarm 下等待每秒重连；检查接收器模式 |
| 行驶中手柄掉线 | 3 次失败约 150ms 锁存 PS2Lost 并 disarm | OLED `P:`/`PS2:`、原因行；供电/振动 | 重新按 START；检查电池/插头；必要时设 `StopOnLinkLoss=false`（不推荐） |
| 电机不转 | 未 arm、level=0、failsafe、IR 限速、TB6612 STBY 低 | OLED `ARMED/DISARMED`、`Lv:`、原因；IR 指示；STBY/PWM | 按 START；△ 加 level；排除障碍；查 STBY 与 20kHz PWM |
| 一侧轮反转 | 电机线/方向脚接反 | 静态 `SetSpeed` 方向 | 交换该电机两根线或方向脚定义（改板级前先确认） |
| 转向反向/跑偏 | 舵机安装、trim、LX 符号 | disarm 下 `servo 0 90` 看前轮；OLED 行 2（0 起，物理第 3 行）的 `Trn:` | 调 `TrimNs`；装正舵机臂；不要改 PID 符号 |
| 循迹向左/右跑飞 | `LineOrder` 与物理顺序不符 | 把线放 Tracking1 下看 `E:`（AkeMan）或 `Trk:`（Arcade） | 切换 `LineOrder`；再调 PID |
| 循迹丢线后反向打满 | 旧版 bug/参数错 | 确认使用 `firmware/control/line.go` | 当前实现已按上次误差符号外推；检查 `LineOrder` |
| 超声一直 `--` 或 0xFFFF | DWT 未启用、Trig/Echo 接错、无 5V、回波超时 | 启动日志 DWT；示波器看 Trig/Echo；OLED 行 1（0 起，物理第 2 行） | 修 DWT/接线；确认 150ms 有效窗；远距离无回波属正常 |
| 避障每次转向过大 | `YawSign` 错、目标/超时、轮子打滑 | OLED yaw 方向；转向超时 | 改 `YawSign`；降 `TankTurnSpeedPct`；检查地面摩擦 |
| 避障不触发 | IR 无/超声无效/阈值 | `Obstacle` flag、距离、IR | 检查传感器；确认 Auto 模式且 `AllowAuto` |
| 编码器始终 0 | 定时器/引脚/JTAG 冲突 | PA6/PA7、PA1/PA0；TIM3/TIM2 | 检查接线；首个 50ms 增量被丢弃属正常；闭环会因此堵转锁存 |
| 加速后停车/OLED `Stall` | 堵转锁存（`FailsafeStall`） | `MaxPulses`/`EncoderSign`/PID；轮子是否被架起或顶死 | `closedloop 0` 开环验证；实测 maxpulses；减小 Kp；排除机械阻力 |
| Link 驱动一冲一停（旧版） | 旧实现驱动不跨拍锁存 | 主机发送频率 | 现已锁存最后驱动到 `LinkTimeoutMs`（默认 500ms）/Stop/模式切换；若仍一冲一停，查主机是否在发 `stop` 或反复切模式 |
| 主机命令 BUSY/UNSUPPORTED | 权限/模式不匹配，或车型无该能力 | [`protocol.md`](protocol.md) 权限矩阵 | 先 disarm 或进入 Link；驱动必须 Link + armed；Arcade 的 `Steering.*`/`IMU.ResetYaw` 恒 `UNSUPPORTED` |
| 随机复位/重启 | 电机/舵机堵转导致电源跌落 | 电池电压、5V/3.3V 纹波、共地 | 分开供电、加去耦/大电容；避免堵转 |
| Arcade 编译接近 Flash | 余量 28,580B（AkeMan 25,060B） | `-size short` | 仍先精简代码/字符串；两车均已用 `Sleep` 网格（OI-10 关闭） |
| 上电 panic（编码器/电机） | 编码器引脚与 TIM 不匹配，或 PWM Configure/Channel 失败 | 查 `firmware/board` 与接线；编码器只接受固定复用脚 | 修正引脚/定时器或接线；不要绕过构造校验 |
| 超声 `TryRead()` 重复/丢事件 | ISR 与主环竞态 | 确认使用关中断临界区版本 | 当前实现 `interrupt.Disable()` 内单次消费（exactly-once） |
| DWT 解锁无效 | M3 无 LAR | 启动日志 DWT 状态 | `DWT_LAR=0xE0001FB0` 在 M3 通常被忽略；失败只降级 PS2/超声时序 |
| PS2 手柄类型识别错 | 未按 `DS2_*` 原始编码映射 | 启动日志/`GetControllerType` | 使用 0x45 查询原始字节映射；Arcade 连续 3 次坏包才拆本地 presence |
| 显示局部花屏/撕裂 | 整帧 DMA 传输中的瞬态 | 正常调试现象 | 不需要逐页 dirty；不要在主控制路径 `Wait()` |
| 显示刷新明显变慢 | DMA 初始化失败/超时回退阻塞 | `display.Busy()` 状态、DMA1 Channel6 占用 | 查 DMA/I2C1 配置；回退阻塞约 23ms/帧，仍可运行 |

---

## 13. 如何新增模式/命令

### 13.1 新增模式

1. `firmware/control/types.go`：在 `Mode` 常量末尾追加（不要改已有
   数值，协议/遥测依赖 0..3）；若需要配置，在 `Config` 加 `AllowX`。
2. `firmware/control/mode.go`：在 `Update` 的 `switch` 加分支，
   实现 `updateX(st, in, cfg, nowMs) DriveFrame`；必须返回纯帧，不写硬件。
3. `control/safety.go` `SetMode`：确认切模式会 disarm、复位 PID/Line/Avoid；
   若新模式需要额外复位，加在这里。
4. PS2 入口：`handleButtons` 里分配按键（注意 `L1`/`L2`/`R1`/`Square` 已占用；不要
   复用 `SELECT`/`START`）。
5. 主机入口：`firmware/comm/system.go` 的 `setMode` 校验 `AllowX`；同步
   `pkg/protocol/schema.json` 与 `host/ioctl` / `host/desktop`。
6. UI：`firmware/internal/apprun/oled_ui.go` 的模式缩写同步更新；遥测 mode 字节自然生效。
7. 测试：在 `control` 加模式算法/切换/权限测试；跑 `go test`。
8. 文档：更新 `requirements.md`、本文、`protocol.md`（如模式值变化）、
   `verification.md` 的检查项；四车 `./scripts/build.sh` 验证。

### 13.2 新增命令

1. `pkg/protocol/schema.json`：追加命令常量（**不要重编号**），执行 `python3 scripts/gen-protocol.py --generate` 生成 `pkg/protocol/commands_gen.go` 与 `host/desktop/protocol_gen.py`，再用 `--check` 校验一致。若新增 DEV，追加 `DEV_*`（0x06+），优先复用现有 DEV。
2. `pkg/protocol/frame.go`：通常不用改；载荷 ≤32B，按大端编码。
3. `firmware/comm/{batch,system,chassis,actuators}.go`：
   - 在对应域文件的 `switch` 分支加 `case`；
   - 检查 `f.Len` 和取值范围，错误用 `RESULT_BAD_PARAM`；
   - 权限用 `control.HostAllows(st, PERM_READ/PERM_STOP/PERM_TUNE/PERM_DRIVE)`；
   - 只改 `control.State` 或生成 `Action`；应答用 `b.reply(f, result)`。
4. 若需要硬件动作：在 `comm.Action` 加 `ActionKind`，在
   `firmware/internal/apprun/peripherals.go` 的 `ApplyAction`（或 `follow` 专属钩子）加 case；注意 action 在驱动帧之后执行，且各车能力不同。
5. 上位机：`pkg/protocol` 加构造器、`host/ioctl` 更新 CLI、`host/desktop/{protocol,ground_station,dashboard_qt}.py` 同步常量/界面、`docs/host-architecture.md` 更新。协议改动用
   `python3 scripts/gen-protocol.py --check`、`host/desktop/main.py --self-test` 与单元测试锁定编号/载荷。
6. 测试：`comm` 覆盖权限/长度/边界；`pkg/protocol` 覆盖往返；运行 `./scripts/test.sh`。
7. 文档：更新 `protocol.md` 命令表/权限矩阵与本文调用链。
8. 约束：每拍最多 4 帧/4 应答/4 动作（`maxBatch`）；不要在控制路径
   分配内存；命令不写入 Flash。

### 13.3 新增传感器/驱动

- 驱动放 `firmware/driver/<name>`，只做电气读/写；纯算法放
  `firmware/control`。
- 在 `control.Inputs` 加字段；在 `ReadInputs` 按周期采样；保留“最近有效
  值 + 有效窗”的模式，避免单次无效覆盖。
- 安全相关传感器（IR/超声）必须进入 `obstacleDetected`/避障触发；**电机**
  仍只经 `ApplyDrive`，主机舵机定位只经 `ApplyAction`。
- UI/遥测增加字段时注意 Flash 余量（最新实测见 [`verification.md`](verification.md) §3）和 24B v2 遥测布局（扩展需同步更新 `pkg/protocol/schema.json`）。
- 速度环相关传感器（编码器）必须每 50ms 只消费一次；不要让 UI/遥测重复
  `Get()`，也不要在中断里做 PID。

---

## 14. 参考

- 需求与验收：[`requirements.md`](requirements.md)
- 协议：[`protocol.md`](protocol.md)
- 硬件：[`hardware.md`](hardware.md)
- 验证：[`verification.md`](verification.md)
- 已知限制与未标定项：[`known-limitations.md`](known-limitations.md)
- 当前状态分析：[`analysis.md`](analysis.md)
- 设计（历史动机，非当前事实）：[`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md)
