# STM32F103C8T6 双车固件分层重写设计

- 日期：2026-11-22
- 状态：待用户评审
- 适用仓库：`/home/kekys/github/tinygo-claude`（分支 `cursor/akeman-full-rewrite-184a`）
- 目标硬件：STM32F103C8T6（Blue Pill，64KB Flash / 20KB RAM）+ PCB V2
- 工具链：TinyGo 0.44.0 / Go 1.25.1 / `-target=bluepill`
- 入口：`firmware/akeman`、`firmware/arcade`（迁移前为 `app/stm32/*`）
- 基线：当前分支已有一版 AkeMan 模块化重写（`0216bda`）与 `pkg/board/servoctrl/i2cbus/oleddma`
- 关联文档：`docs/stm32-project/01..10`（历史分析）、`/home/kekys/github/tinygo/docs/superpowers/specs/2026-11-22-stm32f103-tinygo-car-refactor-design.md`（上一版整体规格）

---

## 1. 背景与动机

### 1.1 当前状态

当前分支把 AkeMan 从 766 行单文件拆成 `main/runtime/hw/input/chassis/mode_*/ui/uart_cmd` 十个文件，并引入：

- `pkg/board`：PCB V2 引脚表；
- `pkg/servoctrl`：PCA9685 脉宽/角度换算；
- `pkg/i2cbus`：I2C1 软件仲裁；
- `pkg/oleddma`：SSD1306 DMA + 双缓冲 + 可被控制路径 Abort。

两车当前均可编译：

| 固件 | Flash | RAM |
|---|---:|---:|
| akeman | 57,752 | 6,208 |
| arcade | 58,200 | 8,920 |

### 1.2 已确认的代码级问题

以下均为静态审查结论；未在实车复现的项已标注。

**P0（安全/功能）**

1. **PS2 失联后 Tracker/Auto 继续行驶**
   - `akeman/mode_tracker.go:8` 只检查 `Mode`，不检查 `Conn`/`Ready`；
   - `akeman/mode_auto.go:59` 在 `Conn==0` 时只 `resetAvoid()`，下一拍 `avoidNone` 又 `applyDrive(rt, rt.Level, 0)`；
   - `arcade/car.go:279` 的 Tracker tick 同样在失联后继续 `UpdateCarState`。
   - 触发路径：`handlePS2` 失联时只停一次，`Ready` 仍为 true。
2. **避障转向绕过安全门**
   - `akeman/mode_auto.go:182` 的 `runTurnPhase` 直接调用 `doTankTurn`/`applyDrive`；
   - `doTankTurn` 不检查 `Ready`，SELECT 停车后仍会继续坦克转向直到超时。
3. **Arcade UART 接收 goroutine 直接写 I2C**
   - `arcade/car.go:321` 的 `uartReceiverTask` 直接 `servoCtl.SetAngle`；
   - 主循环同时用 OLED/PCA9685，无仲裁，可能花屏/舵机乱跳/总线挂死；
   - `arcade/car.go:122` 在 `servoCtl` 初始化（第 139 行）之前启动 RX，收到命令可 nil panic。
4. **OLED DMA 被控制写频繁打断**
   - Tracker 每 10ms 调 `applyDrive` → `i2cbus.RunControl` → `AbortDMA`；
   - 400kHz 下 1025 字节整帧约 23ms，10ms 一次 Abort 使整帧永远传不完；
   - `i2cbus.displayPreempt`、`oleddma.dmaActive` 无原子保护，存在 double-unlock/lock 泄漏风险。

**P1（正确性/可靠性）**

5. **IR 掩码可能永久锁死**：`pkg/device/sensor_hub.go:59-90` 的 `sensor := s` 是副本，`sensor.LastState` 永不更新；初始高电平后第一次低电平触发，回到高电平时被 `state == sensor.LastState` 忽略，掩码位保持为 1。
6. **循迹丢线方向反了**：`sensor/tracking/track.go:36-45` 注释“沿用上次符号”，实际 `lastError<0` 返回 `+300`、`lastError>0` 返回 `-300`，会向丢线反方向打满。
7. **`-1` 速度被静默忽略**：`sensor/motor/l298n.go:100` 用 `uint16(speed)==0xFFFF` 当哨兵，`int16(-1)` 正好命中；`-1` 是合法低速指令。
8. **协议三端不一致**：固件解析 22 字节 `0x55 0xAA`（`pkg/ioctrl/parser.go`）；`host/pi4b/main.go:78` 发送 8 字节 `0xAB` 帧；两车的 `uartReceiverTask` 只处理舵机角，`host/ioctrl` 的 motor 命令无人处理；AkeMan 遥测发送被注释。
9. **PS2/水平仪/控制器细节**：`pkg/tool/tool.go:4` 的 `Itoa` 不支持负数（负油门/转向在 OLED 显示为空）；`sensor/ultrasonic.GetDistance` 每次消费新数据，未就绪返回 `-1`，AkeMan `mode_auto.go:111` 直接把它当 999，丢失上一次有效距离；`mpu6050` 的 int32 偏航累加器约 2147° 溢出，且无健康标志。
10. **调度不确定**：`akeman/main.go:63-124` 五个 ticker + `select`，同一时刻多个 ticker 就绪时顺序随机；Arcade 的阻塞 OLED（100ms 一次）会拖住 10ms 循迹环。

**P2（结构/资源）**

11. 两车各自重复实现模式切换、舵机换算、UART 解析；Arcade 仍是 370 行单文件。
12. `pkg/display`（tinyfont）与 `pkg/oleddma`（自定义字体/DMA）两套显示；`pkg/playstation` 与 `pkg/remote/playstation` 两套 PS2；`sensor/motor` 内 L298N 驱动与速度 Controller 未分层（Controller 当前未接入）。
13. `pkg/ioctrl` 的 `Serialize()` 每次 `make([]byte,22)`；AkeMan `ui.go:19` 每 100ms 构造遥测又丢弃；`strconv`/`println` 占用 Flash 且阻塞 UART。
14. `servoctrl.TurnPulseFromStick` 的 `+50_000ns` 偏置与 `MidPulseNs` 中心不一致：`turn=0` 输出 1.55ms，`stopDrive` 输出 1.5ms；转向中位存在 50µs 偏差且硬编码。
15. 编码器 `Get()` 返回“距上次调用的增量”，UI 却标成 Speed；`GetTotal()` 永远返回 0。

### 1.3 为什么不在现有模块上继续补丁

上述问题有三个共同根因：

1. **没有唯一的安全门**：每个模式直接调用底盘/舵机，`Ready` 检查散落且可绕过。
2. **没有单一硬件所有者**：UART goroutine 与主环同时碰 I2C；显示 DMA 在中断里改总线状态。
3. **没有可测试的控制核心**：算法与 `machine`、全局变量、时间源耦合，无法在电脑上 `go test`；协议/上位机各写一套。

只在现有模块上加 `if Ready`、加锁，会保留不确定调度、DMA 竞态和协议分裂。因此选择分层重写。

---

## 2. 目标、非目标、反目标

### 2.1 目标

1. **安全**：所有执行器输出经过唯一安全门；失联、未 armed、模式切换、未知模式都立即停车/回中；避障转向不能绕过。
2. **正确**：修复第 1.2 节 P0/P1；控制算法可单元测试。
3. **确定性**：单 10ms 主循环；所有硬件 I/O 只在主循环；UART 接收 goroutine 只解析入队；控制先于显示。
4. **可维护**：纯逻辑放 `firmware/internal/control`（不导入 `machine`）；每车 `main.go` + `config.go` + `hardware.go`；不合并两车驾驶算法。
5. **协议统一**：`pkg/protocol` 一套帧/CRC/命令，固件与上位机共用；旧 `pkg/ioctrl` 退出主路径。
6. **显示可靠**：生产路径不使用 DMA/中断刷屏；改为页级阻塞刷新，单次 I2C < 5ms。
7. **文档与提示词**：分析、需求、实现、协议、硬件、验证六类文档；`CLAUDE.md` + `.claude/skills/stm32-tinygo-car/` 可被 Claude Code 识别。
8. **资源**：两车 Flash ≤ 63,000 字节，RAM ≤ 12KB；保持 `tinygo build -target=bluepill` 通过。

### 2.2 非目标

- 不引入 RTOS、动态内存分配、文件系统、无线协议栈。
- 不更换 MCU；不省掉 SWD。
- 不在本次实现编码器闭环速度 PID（编码器只做显示/遥测；预留接口）。
- 不删除历史/实验内容；统一迁入 `legacy/`（`legacy/test`、`terminal`、`xiangqian5`、`stm32`、`examples`、旧的 `pkg`/`sensor` 包），并在 `legacy/README.md` 标注“保留参考，不保证可编译”。
- 不追求 `go build ./...` 全仓库通过；只要求两车、`firmware/internal/control`、`pkg/protocol`、`pkg/textfmt` 与上位机 CLI 通过。
- 不保证旧 `pkg/ioctrl` 协议向后兼容；新协议替换固件与上位机通信。
- 不在文档中声称“参数已调好”；所有控制参数以实车验证记录为准。

### 2.3 反目标

- 为复用而合并 AkeMan/Arcade 的底盘算法（前者是前轮转向 + 内侧减速，后者是左右轮差速）。
- 为抽象引入运行时接口/多态，导致 Flash/RAM 增长或调试困难。
- 用“显示最低优先级”掩盖总线争用；正确做法是缩短每次 I2C 事务并只保留一个硬件所有者。
- 保留两套协议实现、两套 UART 解析器。

---

## 3. 约束

- MCU：STM32F103C8T6，64KB Flash / 20KB RAM；TinyGo `bluepill`。
- 电机 PWM：TIM4 PB8/PB9；方向 PB15/PB14/PB13/PB12。
- 编码器：TIM3 PA6/PA7（左）、TIM2 PA1/PA0（右）。
- I2C1：PB6/PB7，400kHz；OLED 0x3C、PCA9685 0x40、MPU6050 0x68（仅 AkeMan）共用。
- UART1：PA9/PA10，115200。
- PS2：PA5/PA4/PA3/PA2 软件 SPI，依赖 DWT 微秒延时。
- 超声波：Trig PB10 / Echo PB11，DWT 中断测宽。
- 循迹：PA15/PB3/PB4/PB5 + PC1（AkeMan）/ PC14（Arcade），上拉低有效。
- 红外：PC15（左）/ PB1（右），上拉低有效。
- 用户有实车，可烧录验证；自动化只能做到编译、单元测试与静态检查。
- 控制路径禁止堆分配；协议/显示缓冲使用固定大小数组。

---

## 4. 路线选择

| 路线 | 内容 | 取舍 |
|---|---|---|
| **A. 分层重写（选中）** | 纯逻辑 `firmware/internal/control` + `pkg/protocol`；单 10ms 环；页级阻塞 OLED；修驱动；同步上位机；完整文档/提示词 | 改动最大，需要实车重调；但安全、可测、结构清晰 |
| B. 增量修复 | 保留 5 ticker 与 DMA，只加安全门/修 bug | 快；但保留不确定调度、DMA 竞态、协议分裂，文档只能描述折中架构 |
| C. 通用框架 | Board/Car 接口 + 统一调度 | 抽象层吃资源，两车算法不同，易过度设计 |

选择 A。B 不能解决根因；C 与 64KB MCU 及两车差异冲突。

---

## 5. 目标架构

### 5.1 目录

**总原则：`firmware/` 是唯一固件树，内部包用 Go `internal/` 强制隔离；`pkg/` 只放固件与上位机共享的纯包；`host/` 是上位机；`legacy/` 是旧世界的自包含快照，生产代码不得引用。**

```
firmware/                        正式固件；每车一个 package main
  akeman/
    main.go                      初始化 + 单循环调度；不实现算法
    config.go                    车型参数：阈值、脉宽、PID、周期、避障默认
    hardware.go                  电机/舵机/传感器/OLED/PS2 的构造与执行器写入
    ui.go                        仪表盘绘制（只写显示缓冲）
    README.md
  arcade/
    main.go
    config.go
    hardware.go
    ui.go
    README.md
  internal/                      只能被 firmware/ 下代码导入
    board/                       PCB V2 引脚表 + DisableJTAG（导入 machine）
    control/                     纯控制核心，不导入 machine/time；可 host test
      types.go                   Mode、Inputs、DriveFrame、SensorSample、Config
      math.go                    Clamp、ArcadeMix、AckermannMix、舵机脉宽换算
      safety.go                  Armed/Failsafe/Link 状态机
      mode.go                    模式仲裁与切换（纯函数）
      manual.go                  手动模式
      tracker.go                 循迹误差、丢线策略、PID 转向
      avoid.go                   避障 FSM（时间戳、声呐有效窗、IR 融合、选向、转向）
      link.go                    UART Link 模式（超时停车/退出）
      state.go                   运行状态（模式、level、PID、避障、上次线位置）
      pid.go                     整数 PID（原 pkg/pid）
    comm/                        纯协议命令处理：权限表、Link、响应/动作；导入 control + pkg/protocol
    drivers/                     硬件驱动（导入 machine/第三方驱动）
      motor/                     L298N；速度 Controller/Spec 保留
      tracking/                  5 路循迹读脚（纯误差在 control）
      ultrasonic/                HC-SR04 + DWT 测宽
      mpu6050/                   加速度/陀螺/偏航积分
      encoder/                   硬件/软件编码器
      ps2/                       PS2 手柄（原 pkg/remote 的 playstation）
      oled/                      页级阻塞 SSD1306 + 自定义 5x7 字体
      servo/                     PCA9685 写入（原 pkg/servoctrl）
      dwt/                       微秒计时（原 pkg/dwt）
  README.md                      两车构建/烧录入口与差异

pkg/                             仅固件与上位机共享的纯包
  protocol/                      帧/CRC/命令/遥测/mailbox；host 也导入
  textfmt/                       Itoa/HexString/Clamp16；纯包

host/                            上位机（PC/树莓派）
  ioctl/                         新协议 CLI（由 host/ioctrl 重命名）
  pi4b/                          树莓派控制台
  gui/                           Python GUI + protocol.py
  gamepad/                       主机手柄
  bluetooth/                     HC-05 配置脚本（由 utils/bluetooth 迁移）
  README.md

legacy/                          旧世界快照；自包含，不与生产共享
  README.md                      归档说明与“不保证可编译”
  pkg/                           旧 pkg/* 全量（board/device/display/dwt/encoder/…）
  sensor/                        旧 sensor/* 全量（motor/tracking/ultrasonic/mpu6050/…）
  test/ terminal/ xiangqian5/ stm32/ examples/
  host/                          test、uart
  akeman-bak/                    旧 car.go.bak* 快照

docs/                            唯一文档入口
  README.md                      文档索引（canonical vs archive）
  analysis.md requirements.md implementation.md protocol.md hardware.md verification.md
  superpowers/                   specs/plans（含本设计）
  archive/                       旧 stm32-project 文档、已废弃规格

scripts/
  build-cars.sh                  两车构建 + 尺寸
  test.sh                        gofmt/go test/host build
  flash-akeman.sh flash-arcade.sh
```

**为什么是“严格 internal”**

- `firmware/internal/control` 只能被 `firmware/akeman`、`firmware/arcade` 导入；上位机和 legacy 无法误用固件内部实现。
- `pkg/protocol`、`pkg/textfmt` 是唯一跨固件/上位机共享的代码；它们保持纯包，host 可 `go test`。
- 驱动全部进 `firmware/internal/drivers`，不再散落 `pkg/`、`sensor/`；两车构建路径清晰。
- `legacy/` 是旧代码的**冻结副本**（连同旧 `pkg/`、`sensor/`），只用于查阅；它不参与正式构建，也不被生产导入。迁移脚本只更新 legacy 内部 import 到 `legacy/pkg`、`legacy/sensor`，不与新代码共享。

**根目录清理**：

- 删除已提交的编译产物 `cmd`、`uart`（非源码）；`.gitignore` 增加 `/cmd`、`/uart`、`*.elf`、`*.bin`、`*.hex`、`.idea/`、`*.swp`。
- `utils/bluetooth` 迁到 `host/bluetooth`，删除 `.aaa.py.swp`。
- 旧 `pkg/*`、`sensor/*` **最终**迁入 `legacy/pkg`、`legacy/sensor`；但迁移期间两车仍导入它们，必须在两车改用 `firmware/internal/*` 之后（阶段 7 末）再整体迁移，否则阶段 1 无法保持“只搬家、仍可编译”。旧 `test/terminal/xiangqian5/stm32/examples`、`host/test`、`host/uart` 可在阶段 1 先迁 `legacy/`；`app/stm32/akeman/_bak` 迁 `legacy/akeman-bak`。
- 旧 `pkg`/`sensor` 是旧世界的完整副本；新固件驱动从它们“选择性重写”进 `firmware/internal/drivers`，不直接搬迁，避免把历史包袱带进 internal。
- `docs/stm32-project` 迁到 `docs/archive/stm32-project`；新 `docs/*.md` 为唯一真相。
- 根目录最终只留：`firmware/ host/ pkg/ legacy/ docs/ scripts/ .claude/ .gitignore go.mod go.sum README.md CLAUDE.md AGENTS.md`（以及 `.vscode/` 可保留）。

### 5.2 依赖规则

- `firmware/internal/control`、`firmware/internal/comm`、`pkg/protocol`、`pkg/textfmt` 不得导入 `machine`、任何硬件驱动或 `time`；时间以 `nowMs int64` 注入。
- `firmware/internal/control` 只依赖标准库；PID 在 `control/pid.go`，不再有 `pkg/pid`。
- `firmware/internal/comm` 可以导入 `control`、`pkg/protocol`、标准库；不得导入 `machine` 或驱动。
- `firmware/internal/drivers/*` 可以导入 `machine`、`firmware/internal/board`、`firmware/internal/control`（仅 motor 的 PID 需要）和第三方驱动；不得导入 `firmware/akeman`/`arcade`。
- `firmware/akeman`、`firmware/arcade` 可以导入 `machine`、`firmware/internal/*`、`pkg/protocol`、`pkg/textfmt`。
- `host/*` 只能导入 `pkg/protocol`、`pkg/textfmt`、标准库、第三方串口库；不得导入 `firmware/*` 或任何导入 `machine` 的包。
- `legacy/*` 不得被 `firmware/*`、`pkg/*`、`host/*` 导入；legacy 内部只引用 `legacy/pkg`、`legacy/sensor`，保证归档自包含（不保证可编译）。
- 纯包测试命令：`go test ./firmware/internal/control ./firmware/internal/comm ./pkg/protocol ./pkg/textfmt`。
- 控制路径（`control`、`protocol`、主循环）禁止 `make`/`new`/`append` 扩容/字符串拼接；固定数组。

### 5.3 文件职责

- `firmware/*/main.go`：`init()` 关 JTAG/配 UART/LED；`main()` 启动指示、DWT、PS2 握手、构造硬件、进入单循环。算法全部调用 `internal/control`。
- `firmware/*/config.go`：只放常量/默认值；不持有硬件对象。含车种 `ChassisKind`、`HasSteeringServo`、`HasIMU`、`Sonar` 参数、避障默认、PID 增益、`ArmedOnBoot=false` 等。
- `firmware/*/hardware.go`：持有电机/舵机/OLED/PS2/传感器对象；实现 `readInputs()`、`applyDrive(frame)`、`readSensors()`、`sendTelemetry()`、`flushDisplayPage()`。所有 I2C/UART 写只在此文件（或 `main.go` 调用它），且只在主循环调用。
- `firmware/*/ui.go`：只操作 `internal/drivers/oled` 缓冲；不直接 I2C。
- `firmware/internal/control`：无 `machine.Pin`、无 I2C、无 `time.Now`；所有状态通过参数传入/返回；可在电脑上 `go test`。

---

## 6. 执行模型

### 6.1 单 10ms 节拍

```go
ticker := time.NewTicker(10 * time.Millisecond)
defer ticker.Stop()
tick := uint32(0)
for now := range ticker.C {
    tick++
    ms := now.UnixMilli() // 或启动以来的单调毫秒

    // 1) 输入（PS2 50ms；超声 50ms；循迹 10ms；IR 50ms；IMU 20ms；编码器 100ms）
    in := hw.ReadInputs(tick, ms)

    // 2) 安全门（失联、armed、模式切换、越界）
    safety := control.UpdateSafety(&state, in, cfg, ms)

    // 3) 控制（纯逻辑；每拍都算，输出 DriveFrame）
    frame := control.Update(&state, in, safety, cfg, ms)

    // 4) 执行器（唯一写入点；未 armed 时强制 0/回中）
    hw.ApplyDrive(frame, safety)

    // 5) 通信（主环独占 UART 写；RX 只入队）
    comm.Service(ms)

    // 6) 显示（每 20ms 刷 1 页；250ms 重绘；不阻塞控制超过 5ms）
    hw.ServiceDisplay(ms, &state)
}
```

固定顺序：**输入 → 安全 → 控制 → 执行 → 通信 → 显示**。控制永远先于显示。

### 6.2 周期表

| 任务 | 周期 | 说明 |
|---|---:|---|
| 主循环 | 10ms | 控制节拍；Tracker 每拍更新 |
| PS2 读取 | 50ms | `ReadGamepadFast`（单次、≤5ms、不 reconfig）；连续 3 次失败判定失联（150ms）；reconfig 仅在 disarm 时、≤1 次/秒 |
| 超声波 | 50ms | 先 `Take()` 上一次结果，再 `Trigger()` 下一次；4m 回波约 23ms |
| 循迹 | 10ms | 直接读 5 路 GPIO |
| 红外 | 50ms | 直接轮询 2 路 GPIO；低有效；50ms 即天然去抖 |
| MPU | 20ms | `RunControl` 不再需要；主环独占 I2C；读加速度+陀螺 |
| 编码器 | 100ms | 读增量，换算 counts/s 供显示/遥测 |
| 遥测 | 100ms | 新协议 EVT；主环 `uart.Write` |
| OLED 绘制 | 250ms | 写缓冲、标记全部 8 页 |
| OLED 页刷新 | 20ms | 每次 1 页（约 3.3ms @400kHz），8 页约 160ms |
| UART 命令 drain | 10ms | 每次最多 4 条，避免命令风暴饿死控制 |

### 6.3 超时与抖动

- `time.Ticker` 通道容量 1；若某拍超过 10ms，后续 tick 合并，控制按“尽快执行”处理，不补跑。
- OLED 页刷新、PS2 读取、MPU 读取合计单拍最坏约 3.3 + 3 + 1.5 = 7.8ms，仍在 10ms 内；若超出，显示页刷新让位（下一拍再刷），控制不延迟。
- 显示页刷新放在控制/执行之后；不放在 I2C 事务中间。
- 所有 I2C 事务有固定上限（页 133 字节，分命令窗口 4B + 数据窗口 129B 两次事务；PCA 4 字节；MPU 每次 6 字节读）；无 DMA、无中断刷屏。
- 若 I2C 连续失败（如 OLED 未接），记录 `ioErrors` 并跳过该外设，不阻塞主循环；下一次再试。

### 6.4 UART 并发模型

- 唯一 RX goroutine：`uart.Buffered()`/`ReadByte` → `protocol.Decoder.Feed` → `mailbox.Push`。只做字节解析，不碰任何硬件。
- 主环每 10ms `mailbox.Pop` 最多 4 条；命令在主环应用（模式/ready/舵机/驱动）。
- 唯一 TX：主环；遥测/响应都在主环写。RX goroutine 不写 UART。
- Mailbox：固定 8 帧环，`head/tail` 用 `atomic.Uint32`；满时丢弃新帧并置 `overflow` 标志；主环可回错误码。
- 协议解码器：逐字节状态机；CRC/Tail 失败回到寻找 `0xAA 0x55`；LEN > 32 拒绝。

---

## 7. 安全模型

### 7.1 状态

```go
type Safety struct {
    Armed      bool
    Failsafe   bool
    Reason     FailsafeReason // None/LinkLost/Disarmed/ModeChange/UnknownMode/Protocol
    PS2OK      bool
    HostOK     bool
}
```

### 7.2 规则

1. 上电 `Armed=false`、`Failsafe=false`（`Reason=Disarmed`）；**上电没接 PS2 不算 failsafe**，只表示未 armed，UI 显示 `DISARMED`。
2. PS2 连续 3 次快速读取失败（约 150ms）→ `PS2OK=false`，`Armed=false`，`Failsafe=true`（`Reason=PS2Lost`），立即停车、转向回中、声呐舵机回中。**该判定只在 Link 模式之外生效**；Link 期间 PS2 失联被忽略（见 §7.4）。
3. PS2 恢复后仍保持 `Armed=false`，必须重新按 `START`。`Failsafe` 在“PS2 连续成功 + 操作者重新 arm”后清除（见 §7.5）。
4. Link 模式 500ms 无有效 `SetDrive/SetWheel` → 停车、`Armed=false`、退出 Link。
5. 模式切换 → 停车、PID `Reset()`、避障 FSM 回 Idle、声呐舵机回中；**一律 `Armed=false`**（安全优先，操作者需重新 `START`）。**进入/退出 Link 例外**：进入 Link 时由主机显式 `SetReady(true)`；退出 Link 一律 `Armed=false`。
6. 未知模式 → 回 Manual + 停车 + `Armed=false`。
7. 执行器层（`hw.ApplyDrive`）再次检查 `Armed && !Failsafe`：不满足则左右轮 0、转向舵机中位、声呐舵机中位；任何模式/FSM 都不能绕过。
8. 所有输出先 `Clamp(-100,100)`；电机驱动不再使用 `-1` 哨兵。
9. 避障 FSM 每拍读取 `Armed`；失联/未 armed 立即回 Idle；但执行器层仍兜底。
10. 启动后首次 `START` 前，UI 显示 `DISARMED`；电机 PWM 为 0，方向脚低。

### 7.3 失联策略

| 模式 | PS2 失联 | UART Link 超时 |
|---|---|---|
| Manual | 停车 + 回中 + disarm | — |
| Tracker | 停车 + 回中 + disarm（默认安全；可配置为仅停车） | — |
| Auto | 停车 + 回中 + disarm + FSM 复位 | — |
| Link | **忽略**（Link 是独立控制源；PS2 可不存在） | 停车 + disarm + 退出 Link |

默认 `StopOnLinkLoss=true`；`config.go` 可改为仅停车但保持 armed（不推荐）。

### 7.4 Link 与 PS2 的交互

- **进入 Link 不要求 PS2 在线**：主机 `System.SetMode(Link)` + `System.SetReady(true)` 即可；进入时清除 `PS2Lost` failsafe，但 `Armed` 只由 `SetReady(true)` 置位。
- Link 期间：忽略 PS2 健康状态；PS2 的 `START` 不改变 armed；PS2 的 **模式键（L1/L2/Square）退出 Link** 并 disarm；PS2 的 **SELECT 始终急停**（任何模式都有效），退出 Link 并 disarm。
- 退出 Link（主机 `SetMode(0/1/2)`、PS2 模式键、500ms 超时）：一律 `Armed=false`、停车、回中；若此时 PS2 健康，等待 `START` 重新 arm；若 PS2 不健康，保持 disarm 并尝试重连。
- 主机在 Link 中 `System.Stop`：立即停车、`Armed=false`，但仍停留在 Link（便于主机重新 `SetReady(true)`），或由主机显式 `SetMode(0)` 退出。
- PS2 在 Link 期间掉线、之后恢复：不自动退出 Link；退出 Link 后再按 §7.2/§7.5 处理。

### 7.5 Failsafe 清除

`Failsafe` 是带原因的锁存位，不是每拍重新计算：

| 原因 | 置位 | 清除 |
|---|---|---|
| `Disarmed` | 上电、SELECT、Stop | 成功 arm |
| `PS2Lost` | 非 Link 下连续 3 次 PS2 失败 | PS2 连续成功 **且** 操作者重新 `START` |
| `LinkLost` | Link 500ms 无驱动命令 | 进入 Link 且主机 `SetReady(true)` |
| `ModeChange` | 非法/未知模式 | 回到 Manual 且重新 arm |
| `Protocol` | 坏帧/非法命令导致保护 | 下一条合法命令且重新 arm（仅 Link） |

实现上 `Safety` 保存 `Reason`；`Armed` 为 false 时执行器层一律停车。清除 failsafe 不等于自动 arm。

---

## 8. 控制设计

### 8.1 坐标与限幅

- `throttle`：-100 后退，+100 前进。
- `turn`：-100 左转，+100 右转。
- `level`：0..90，步进 10；`START` 只 arm，不改变 level；`R1/R2` 清零。
- 所有纯函数输入输出先 `Clamp100`。

### 8.2 底盘混控

```go
func ArcadeMix(throttle, turn int16) (left, right int16)
func AckermannMix(throttle, turn int16) (left, right int16)
```

- **Arcade**：`left=throttle+turn`，`right=throttle-turn`；若 `max(|left|,|right|)>100`，按比例缩放两者到 100，保持转向比例（避免一侧饱和导致转向失真）。
- **AkeMan（阿克曼）**：
  - `turn>0`（右）：`left=throttle`，`right=throttle*(100-turn)/100`；
  - `turn<0`（左）：`left=throttle*(100+turn)/100`，`right=throttle`；
  - `turn=0`：两轮同速；
  - 内侧轮减速，倒车时同样按幅值减小。
- 坦克转向：纯逻辑直接输出 `left=-speed, right=+speed`（左转）或反向；转向舵机中位；作为 `DriveFrame.UseWheelSpeeds=true`。
- 所有输出经 `Clamp100`。

### 8.3 舵机

- 转向舵机 ch0：`turn=-100 → TurnMinPulseNs`，`turn=+100 → TurnMaxPulseNs`；中位 `MidPulseNs + SteeringTrimNs`。
- `SteeringTrimNs` 为配置项：AkeMan 默认 `50_000`（保留实车中位偏置），Arcade 若启用默认 `0`；`stopDrive` 与 `turn=0` 使用同一中位。
- 超声波舵机 ch1：`SetAngle(0..180)` 或 `SetFromStick(-100..100)`；手动模式 LY 控制；自动模式扫描；退出自动/失联回 90°。
- `firmware/internal/drivers/servo` 负责脉宽→tick；纯换算函数放 `firmware/internal/control/math.go`，可测试边界。

### 8.4 Manual

- 输入：`RY`（取反）→ 油门，`LX` → 转向，`LY` → 超声波舵机。
- `throttle = RY * level / 100`；`turn = LX * SteeringGainPct / 100`（**不再乘 level**；低速也能打满方向）。
- 前方 IR（左或右）触发且 `throttle>30` → 限到 30；不刹停。
- `SteeringGainPct` 默认 100；如手感过灵可降。

### 8.5 Tracker

**符号契约（先定死，避免“测试通过但车反向”）**

- 坐标：`turn > 0` = 右转。
- `LineError`：**正数表示线在右侧**，负数表示线在左侧；输入是**逻辑有效**（`true` = 检测到线），硬件层负责把低有效 GPIO 取反；多路取平均。
- 物理顺序配置 `LineSensorOrder`：
  - 默认 `Tracking1Leftmost`：`Tracking1` 在车头最左，权重左→右 `-200,-100,0,+100,+200`；
  - 若 `Tracking1` 实际在最右，配置 `Reversed`，权重左→右 `+200,+100,0,-100,-200`；
  - 原始代码假设 `Tracking1` 最左（其 `+200` 经 `Compute(0,err)` 取反后左转）；新实现保留该**物理行为**，但把符号写清楚。
- 实车标定：把线放在 `Tracking1` 下方，OLED 应显示 `LineError < 0` 且车向左修正；若相反，切换 `LineSensorOrder`，不要改 PID 符号。
- 纯函数 `LineError([5]bool, order) int32` 与 `LostLinePolicy` 在 `firmware/internal/control/tracker.go`。

**丢线策略（默认 `SearchThenStop`）**

- 丢线 ≤ 200ms：沿**上次误差符号**外推：`lastError > 0 → +300`（向右找），`lastError < 0 → -300`（向左找）；油门降为 `level/2`。
- 丢线 > 200ms：停车；重新看到线后恢复。
- 当前代码的“反方向”bug 在此修复；策略可配 `Continue`/`Stop`。

**PID**

- `Kp=300, Ki=0, Kd=800`，`maxIntegral=100000`。
- 新增 `ComputeError(err)`：输入已经是“目标-当前”的误差，输出正误差 → 正转向；**不再用 `Compute(0, err)` 的隐式取反**。
- `turn = clamp(ComputeError(LineError)/1000, ±maxTurn)`；`maxTurn=clamp(level*2, 30, 100)`；`throttle=level`。
- 切模式、丢线停车、Link 退出时 `PID.Reset()`。
- 单元测试必须覆盖 `Tracking1Leftmost`/`Reversed` 两种顺序与“线在左/右/正中/丢线”四种输入。

### 8.6 Auto / 避障（仅 AkeMan）

**触发**：`SonarValid && dist < 350mm` 或左/右 IR 任一触发。

**FSM**：

```
Idle --障碍--> Stopping --100ms--> ScanSet(index=0)
ScanSet --设置角度--> ScanSettle --250ms--> ScanSample
ScanSample --记录/下一角 或 4角完--> ScanSet / Choose
Choose --IR融合/选向--> Turn --yaw达标 或 超时--> Cooldown --300ms--> Idle
任意状态 --disarm/失联/切模式--> Idle + 停车
```

- 扫描角度 `[180,135,45,0]`（左90/左45/右45/右90），中心 90。
- 每角等待 250ms 让舵机到位；`SonarSample` 使用“最近一次有效距离”，有效窗 150ms；无效记 999。
- 扫描期间每 50ms 仍触发一次 Ping；`SonarState` 保存最近有效值，避免 `-1` 覆盖。
- IR 融合：左 IR → 左90/左45 距离置 0；右 IR → 右45/右90 置 0。
- 选向：
  - 四个方向都 < 350mm → 180° 调头（默认向左；若只有右侧 IR 触发则向右）。
  - 否则选最大距离；若 45° 方向与最优相差 ≤100mm，优先 45°，减少过度转向。
- 转向：
  - `TurnMode=Tank`（默认，保留现有实车行为）：前轮中位，左右轮反向，速度 `TankTurnSpeedPct=50`。
  - `TurnMode=Arc`（备选）：前轮打向目标方向，油门 `ArcTurnThrottlePct=60`，按偏航结束。
  - 目标角 45/90/180；容差 5°；超时 2.5/3/4s；`YawSign` 配置（实车标定）。
  - MPU 不可用 → 仅按时间。
- 冷却 300ms；冷却后回 Idle 继续巡航。
- 扫描超时：单角 >1s 强制下一角；整体 >10s 放弃回 Idle。
- 所有输出经安全门；FSM 不直接写硬件。

### 8.7 Link（UART 控制）

- **不要求 PS2 在线**：主机 `System.SetMode(Link)` + `System.SetReady(true)` 进入；主机每 200ms 至少发一条 `Chassis.SetDrive/SetWheel`。
- 500ms 无驱动命令 → 停车、disarm、退出 Link 回 Manual。
- PS2 模式键（L1/L2/Square）退出 Link 并 disarm；PS2 `SELECT` 在任何模式都急停并退出 Link。
- 退出 Link 一律 `Armed=false`；若 PS2 健康，等待 `START`；若 PS2 不健康，保持 disarm 并重连。
- Link 模式不持久化到 Flash。
- 该模式可在配置中关闭；默认启用（上位机 CLI/树莓派可用）。
- Link 期间忽略 PS2 失联；但 PS2 `SELECT` 仍可急停。详见 §7.4。

### 8.8 关键配置（默认值）

| 配置 | 默认 | 说明 |
|---|---|---|
| `ChassisKind` | `Ackermann` / `Arcade` | 每车固定 |
| `HasSteeringServo` | AkeMan true / Arcade false | Arcade 原始未接 ch0；如接线改 true |
| `HasIMU` | AkeMan true / Arcade false | 无 MPU 时 yaw 结束退化 |
| `MaxLevel` | 90 | 保留现有安全上限 |
| `SteeringGainPct` | 100 | 手动转向增益 |
| `SteeringTrimNs` | AkeMan 50_000 / Arcade 0 | 中位偏置 |
| `ObstacleDistThresholdMM` | 350 | 避障触发 |
| `SonarValidWindowMs` | 150 | 3 个 50ms 周期 |
| `ScanSettleMs` | 250 | 舵机到位 |
| `AvoidCooldownMs` | 300 | 防重复触发 |
| `AvoidTurnMode` | Tank | 可切 Arc |
| `TankTurnSpeedPct` | 50 | 坦克转向 |
| `ArcTurnThrottlePct` | 60 | 弧线转向 |
| `TurnTimeouts` | 45° 2.5s / 90° 3s / 180° 4s | 兜底 |
| `TrackerKp/Ki/Kd` | 300/0/800 | 保留 |
| `TrackerLostLineMs` | 200 | 丢线搜索窗 |
| `StopOnLinkLoss` | true | 安全 |
| `TelemetryEnabled` | true | 两车统一；可关 |
| `TelemetryIntervalMs` | 100 | |

---

## 9. 显示设计

### 9.1 为什么移除 DMA

- 控制写每 10ms 一次，整帧 DMA 约 23ms；抢占式仲裁导致显示饥饿。
- DMA ISR 内忙等 BTF、`dmaActive`/`displayPreempt` 竞态、Abort 后外设状态恢复，都是高风险代码。
- 显示是调试功能，不值得占用控制总线的中断路径。

### 9.2 页级阻塞驱动 `firmware/internal/drivers/oled`

- 1024 字节显存 + 8 位 dirty 标记；5x7 自定义字体（复用 `oleddma/font.go` 的字模，减少 Flash）。
- `FlushPage(page)`：**两次** I2C 事务：命令窗口
  `0x00, 0xB0|page, 0x00, 0x10`（4B），数据窗口
  `0x40, buf[page*128:page*128+128]`（129B）；合计 133 字节，400kHz 约
  3.3ms。单事务会把像素当命令执行，禁止。
- 主环每 20ms 刷 1 页；8 页约 160ms；UI 每 250ms 全量重绘并标记 8 页。
- I2C 失败：保留 dirty，下一周期重试；连续失败 5 次标记 `displayOK=false`，UI 不再刷，但主循环继续。
- 无 `i2cbus`、无 DMA、无中断；I2C 只在主环使用。
- `pkg/display`、`pkg/oleddma` 迁入 `legacy/pkg`，不在生产路径；`legacy/README.md` 标注。

### 9.3 UI 布局

- 8 行：模式/Armed/链路、距离/IR、油门/转向、yaw/level、循迹误差/原始、PID 输出、编码器、版本/错误。
- 只使用自定义整数格式化（`tool.Itoa` 修负数），不使用 `strconv`/`fmt`。

---

## 10. 协议设计

### 10.1 帧格式

```
偏移 字段     长度  说明
0    SYNC0    1    0xAA
1    SYNC1    1    0x55
2    VER      1    0x01
3    TYPE     1    0x01=REQ 0x02=RSP 0x03=EVT
4    DEV      1    设备类型
5    CMD      1    命令
6    SEQ      1    序号，响应/遥测回填
7    LEN      1    载荷长度 0..32
8..  PAYLOAD  LEN  大端序
N+1  CRC8     1    多项式 0x07，初值 0x00，覆盖 VER..PAYLOAD
N+2  TAIL     1    0xED
```

- 最大 42 字节；不转义，按 LEN 定界。
- 解码：逐字节状态机；CRC/Tail 失败回到找 `0xAA 0x55`；LEN>32 丢弃。
- 编码：`Encode(frame, buf) int` 写调用方固定数组，返回长度；不分配。
- CRC 用位运算实现，不占 256 字节表。

### 10.2 设备与命令

| DEV | 名称 | 命令 |
|---|---|---|
| 0x00 | System | 0x00 Stop、0x01 Ping、0x02 GetStatus、0x10 SetMode、0x11 SetReady、0x12 SetTelemetry、0xFF Reset |
| 0x01 | Chassis | 0x00 Stop、0x01 SetDrive(throttle i8, turn i8)、0x02 SetWheel(left i8,right i8)、0x03 SetPID(Kp/Ki/Kd int16)、0x04 SetLevel(u8) |
| 0x02 | Steering | 0x01 SetAngle(u8)、0x02 SetPulse(u16，单位 µs)、0x03 Center |
| 0x03 | Sonar | 0x01 Read、0x02 SetServoAngle(u8) |
| 0x04 | Tracker | 0x01 Read |
| 0x05 | IMU | 0x01 ReadYaw、0x02 ResetYaw |

- 响应载荷首字节结果码：0 OK、1 坏帧、2 未知命令、3 参数错误、4 忙、5 未 armed、6 不支持。
- 主动事件：`EVT System.Telemetry (0x20)`、`Obstacle (0x21)`、`ModeChanged (0x22)`、`Error (0x23)`。

### 10.3 遥测（16 字节）

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0 | u8 | mode |
| 1 | u8 | flags：bit0 armed、bit1 PS2、bit2 avoiding、bit3 obstacle、bit4 IMU、bit5 line active、bit6 Link、bit7 failsafe |
| 2 | i8 | throttle |
| 3 | i8 | turn |
| 4-5 | u16 | distance mm，0xFFFF 无效 |
| 6-7 | u16 | IR 掩码 |
| 8-9 | u16 | 循迹掩码（bit0-4） |
| 10-11 | i16 | yaw（0.01°） |
| 12-13 | i16 | 左轮速度（counts/s，饱和） |
| 14-15 | i16 | 右轮速度 |

### 10.4 控制权与命令权限

**默认口径（用户已确认）：PS2 连接时上位机“只读 + 急停”；调参在 disarm 或 Link 时允许；驱动只允许在 Link 模式且 armed。**

| 命令 | 非 Link、PS2 已连接 | 非 Link、PS2 未连接 | Link |
|---|---|---|---|
| `System.Stop` | 接受 → 停车 + disarm | 接受 → 停车 + disarm | 接受 → 停车 + disarm（留在 Link，可重新 SetReady） |
| `System.Ping/GetStatus/SetTelemetry` | 接受 | 接受 | 接受 |
| `Sonar.Read`、`Tracker.Read`、`IMU.ReadYaw` | 接受 | 接受 | 接受 |
| `Chassis.SetPID/SetLevel` | 仅 `Armed=false`；否则结果码 4/5 | 仅 `Armed=false`；否则结果码 4/5 | 接受 |
| `Steering.SetAngle/SetPulse/Center` | 仅 `Armed=false`；否则结果码 4/5 | 仅 `Armed=false`；否则结果码 4/5 | 接受 |
| `Sonar.SetServoAngle`、`IMU.ResetYaw` | 仅 `Armed=false`；否则结果码 4/5 | 仅 `Armed=false`；否则结果码 4/5 | 接受 |
| `System.SetReady(true)` | **拒绝**（结果码 5；PS2 用 START arm） | **拒绝**（除非先进入 Link） | 接受 |
| `System.SetMode(0/1/2)` | 仅 `Armed=false`；只切模式，不 arm | 仅 `Armed=false`；只切模式，不 arm | 退出 Link + disarm |
| `Chassis.SetDrive/SetWheel` | 拒绝（结果码 6；驱动只能走 PS2） | 拒绝（结果码 6） | 接受；500ms 超时 |
| `System.Reset` | 拒绝（结果码 6） | 拒绝 | 拒绝（本版不实现软复位） |

- `System.Stop` 是**急停**：始终接受、立即停车、`Armed=false`；在 Link 中保持 Link 状态，主机可重新 `SetReady(true)`。
- PS2 `SELECT` 始终急停/退出 Link；PS2 `START` 只在非 Link 有效。
- `SetPID/SetLevel/舵机` 在 `Armed=true` 时一律拒绝；这不是“PS2 优先”，而是“行驶中不允许改执行器/参数”。
- 响应首字节结果码：0 OK、1 坏帧、2 未知命令、3 参数错误、4 忙、5 未 armed/不允许、6 不支持。
- 命令不持久化到 Flash。

### 10.5 上位机

- `host/ioctl`（由 `host/ioctrl` 重命名）：改用 `pkg/protocol`，支持 `drive/stop/mode/pid/servo/sonar/status/telemetry` 子命令；默认 `/dev/rfcomm0`，可 `-port` 覆盖。
- `host/pi4b`：改用同一帧；提供交互命令。
- `host/gui`：新增 `protocol.py`（与 Go 帧一致），解析 EVT 遥测并绘图；PID 用新命令下发。若时间不足，至少保证 Python 帧编解码有测试，GUI 本体标注为可选。
- `host/gamepad`：改用 `pkg/protocol`；若不维护，迁入 `legacy/host/gamepad`。
- `docs/protocol.md`：帧表、命令表、hex 示例、CRC 示例、时序、错误码。

---

## 11. 驱动与共享包修改

| 文件/包 | 修改 | 原因 |
|---|---|---|
| `firmware/internal/drivers/motor/l298n.go` | 删除 `-1` 哨兵；统一 `Clamp100`；缓存 `Top()`；新增 `SetWheel` 语义 | 修 P1；纯混控移到 `control` |
| `firmware/internal/drivers/tracking/track.go` | 新增 `Read() [5]bool`；`GetErrors` 保留但修丢线符号 | 主路径用纯 `LineError`；驱动只读脚 |
| `firmware/internal/drivers/ultrasonic/hcsr04.go` | 新增 `Take()`（返回 mm/ok）；`GetDistance` 兼容保留 | 明确“消费一次”；避免 -1 覆盖 |
| `firmware/internal/drivers/ps2/playstation.go` | 新增 `ReadGamepadFast()`（单次尝试、不 reconfig、≤5ms）与 `Reconfigure()`；`Healthy`/失败计数；保持 ±90 映射并文档化 | 安全判失联；避免重试/reconfig 拖垮 10ms 环 |
| `firmware/internal/drivers/mpu6050/mpu6050.go` | 增加 `Healthy`；int32 累加器改 `int64` 或回绕处理；`New` 不打印/返回错误；校准前探测 | 溢出/无传感器健壮性 |
| `firmware/internal/drivers/encoder/hardware.go` | `Get()` 更名/注释为 delta；实现 `GetTotal()` 或删除误导 API | UI 语义 |
| `firmware/internal/drivers/servo/servo.go` | 加通道校验；`SetTurn(turn, cfg)` 与中位 trim；`SetAngle` 保留 | 统一中位 |
| `firmware/internal/drivers/oled/`（新） | 页级阻塞 SSD1306 + 自定义字体 | 无 DMA/中断刷屏 |
| `pkg/textfmt/`（新） | 把 `Itoa`/`HexString`/`Clamp16` 移到纯包并修负数/最小 int；加测试 | UI 负值；让格式化可 host test |
| `firmware/internal/board/jtag.go` | 从 `pkg/tool` 迁入 `DisableJTAG`；`pkg/tool` 退出生产 | 板级初始化归属明确 |
| `firmware/internal/control/pid.go` | 从 `pkg/pid` 迁入；增加 `ComputeError(err)`/`Reset`；保留 `Compute` 兼容 | 消除 target/current 歧义 |
| `firmware/internal/control/`（新） | math/tracker/safety/mode/avoid/link/state；纯包测试 | 控制核心 |
| `pkg/device` → `legacy/pkg/device/` | 修 `sensor.LastState` 副本 bug 作为防御；主路径改轮询 | IR 主路径不再依赖中断 |
| `firmware/internal/board/` | PCB V2 引脚表 + `DisableJTAG`（原 `pkg/board`/`pkg/tool`） | 引脚真相 |
| `pkg/ioctrl` → `legacy/pkg/ioctrl/` | 退出主路径，保留兼容 | 新协议替换 |
| `pkg/i2cbus`/`pkg/oleddma` → `legacy/pkg/` | 退出生产路径，保留实验 | 降复杂度 |
| `pkg/display` → `legacy/pkg/display/` | 生产改用 `firmware/internal/drivers/oled` | 页级刷新 |

**PS2 读取时延约束**：主路径使用 `ReadGamepadFast()`：单次尝试、不做 `reconfig_gamepad()`，目标 ≤5ms；每 50ms 一次，连续 3 次失败约 150ms 判失联。`Reconfigure()` 只在 `Armed=false` 时调用，最多 1 次/秒；armed 时绝不重配置。这样 10ms 环不会被“5 次重试 + 多次 reconfig”拖垮，150ms 失联指标才成立。

---

## 12. 文档与 Claude Code 交付物

| 文件 | 内容 |
|---|---|
| `README.md` | 项目定位、两车差异、构建/烧录、目录导航、文档索引 |
| `firmware/README.md` | 两车构建/烧录入口、`firmware/internal/control`/`pkg/protocol` 依赖规则 |
| `host/README.md` | 上位机 CLI/树莓派/GUI/bluetooth 的用途与构建 |
| `legacy/README.md` | 归档说明：历史/实验代码，不保证可编译 |
| `docs/README.md` | 文档索引：canonical（analysis/requirements/...）与 archive |
| `docs/analysis.md` | 现状架构、逐包职责、P0/P1/P2 清单、修复映射、风险；合并现有 01/04/09 的有效内容并标注历史 |
| `docs/requirements.md` | 现状基线 + 目标需求 + 用例 + FR/NFR/HR/IF 编号 + 状态机 + 验收标准 + 追溯矩阵 + 变更记录 + 开放问题 |
| `docs/implementation.md` | 目录职责、初始化顺序、单循环时序、模式/避障状态机、协议调用链、显示页刷新、关键代码段带“为什么”注释、调参指南、故障排查 |
| `docs/protocol.md` | 帧/CRC/命令/响应/遥测/示例/错误码/上位机映射 |
| `docs/hardware.md` | 两车引脚、接线、供电、舵机/电机参数、传感器安装、校准、常见故障 |
| `docs/verification.md` | 编译、单元测试、逐项实车清单、回归记录 |
| `CLAUDE.md` | 项目系统提示词：架构、依赖规则、构建/测试命令、改动规范、验证流程、禁止事项 |
| `.claude/rules/stm32-firmware.md` | 细分规则：纯逻辑边界、单写者、显示/I2C、安全门、资源上限 |
| `.claude/skills/stm32-tinygo-car/SKILL.md` | Claude Code 技能：何时使用、工作流、构建/烧录、调试、参考文件索引 |
| `.claude/skills/stm32-tinygo-car/references/*.md` | 引脚、协议、调参、故障排查、避障状态机等按需加载 |
| `.claude/commands/build-cars.md` | 两车构建/尺寸/烧录命令 |
| `AGENTS.md` | 给 Cursor/其他 Agent 的最短入口指引 |
| `scripts/build-cars.sh` / `test.sh` / `flash-*.sh` | 可重复执行的构建、测试、烧录脚本 |

**Claude Code 识别要求**：

- `SKILL.md` 必须有 YAML frontmatter：

```yaml
---
name: stm32-tinygo-car
description: Use when working on the STM32F103C8T6 TinyGo car firmware ...
---
```

- 正文包含：何时使用、入口文件、构建命令、纯逻辑边界、安全门规则、验证清单、references 索引。
- `CLAUDE.md` 保持短而可执行，详细资料放 `docs/` 与 skill references。
- 旧 `docs/stm32-project/*` 迁到 `docs/archive/stm32-project/`，`docs/superpowers/specs/2026-11-20-*` 标注为历史，不删除；新 `docs/*.md` 为唯一真相。
- `.claude/commands`、`.claude/rules`、`.claude/skills` 中的路径全部改为 `firmware/`、`firmware/internal/control`、`host/ioctl` 等新路径。

---

## 13. 测试与验证

### 13.1 电脑侧

```bash
gofmt -l .
go test ./firmware/internal/control ./firmware/internal/comm ./pkg/protocol ./pkg/textfmt
go build ./host/ioctl ./host/pi4b
```

覆盖：

- `firmware/internal/control`：Clamp、Arcade/Ackermann 混控（含倒车/饱和）、舵机脉宽边界/trim、`LineError` 两种 `LineSensorOrder` + 左/右/中/丢线、丢线符号、PID 符号、maxTurn、避障 FSM（触发/扫描/IR 融合/选向/45° 优先/全阻塞/超时/失联/冷却）、安全门（armed/失联/未知模式/模式切换/Link 进入退出）、Link 超时/权限。
- `pkg/protocol`：请求/响应/EVT 往返、CRC 错、截断、噪声重同步、LEN 边界、golden 帧、遥测布局、mailbox 满/空/并发单生产者单消费者。
- `pkg/textfmt`：Itoa 正/负/0/最小 int；`firmware/internal/control`：PID ComputeError/Reset/积分限幅。
- 主机侧：`host/ioctl` 的命令权限（非 Link 只读/急停；调参在 disarm 或 Link；Link 驱动需 armed）与结果码。

### 13.2 编译与资源

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
```

每次阶段结束记录 Flash/RAM；上限见第 14 节。

### 13.3 实车清单（用户执行，结果写入 `docs/verification.md`）

1. 上电、LED、OLED、UART boot 日志；DWT/PS2/MPU 初始化结果。
2. PS2 连接/断开；START arm/disarm；SELECT 急停；失联停车与重新 arm。
3. Manual 前进/后退/左转/右转；level 逐级；低速转向是否有效；IR 限速。
4. Tracker 直行/左弯/右弯/丢线（搜索/停车）；PID 不振荡。
5. 超声波距离与实际对比；4m/无效回波。
6. 避障：左/右/双侧 IR、正前 35cm、四向扫描、45/90/180 转向、Tank vs Arc 对比、冷却。
7. MPU 偏航标定：右转符号、90° 误差、无 IMU 时间兜底。
8. Link：上位机驱动、500ms 超时、PS2 退出。
9. 遥测与 OLED 一致；协议错误帧不影响控制。
10. 连续运行 10 分钟：无复位、无 I2C 挂死、无 PS2 掉线不恢复。
11. 两车分别烧录，互不影响。
12. 无 PS2 上电：UI 显示 DISARMED 而非 failsafe；主机可进入 Link、`SetReady(true)` 驱动、`Stop` 急停、500ms 超时退出并 disarm。
13. 主机权限：非 Link 且 armed 时 `SetPID/SetLevel/舵机` 返回 4/5；`System.Stop` 始终生效；PS2 `SELECT` 始终急停。
14. PS2 快速读取：单次 ≤5ms；拔掉手柄约 150ms 内停车；重新连接后必须按 START 才能 arm；armed 时不会触发 reconfig 长阻塞。

---

## 14. 资源预算

基线：akeman 57,752 Flash / 6,208 RAM；arcade 58,200 / 8,920。

目标：两车 ≤ 63,000 Flash / ≤ 12KB RAM。

新增/删除预估：

- 删除生产路径的 `oleddma`（约 450 行 + 字体/DMA）、`pkg/i2cbus`、`strconv`、`println` 调试、`tinyfont`（Arcade）→ 省 Flash。
- 新增 `firmware/internal/control`、`pkg/protocol`、`firmware/internal/drivers/oled` 页级驱动 → 增 Flash，但小于删除量；需每阶段测量。
- 遥测/协议固定缓冲：约 400 字节 RAM；无堆。

超限处理顺序：删调试字符串 → 缩短遥测/显示 → 减少避障日志 → 关闭 Link/GUI 辅助 → 最后才考虑换 CBT6（需用户确认）。

---

## 15. 实施阶段

1. **目录迁移与基线固化**：`git mv app/stm32 firmware`；`host/ioctrl` → `host/ioctl`；实验目录与**当前未被生产导入**的旧包迁入 `legacy/`；`utils/bluetooth` → `host/bluetooth`；删除根目录二进制并更新 `.gitignore`；旧文档迁 `docs/archive`；更新所有 import 与 `.claude`/`CLAUDE.md` 路径；记录两车尺寸与构建通过。**旧 `pkg`/`sensor` 暂留原位**（两车仍在导入），到阶段 7 末再整体迁 `legacy/pkg`/`legacy/sensor`。
2. **纯控制核心**：`firmware/internal/control` math/pid/tracker/safety/mode；`pkg/textfmt`；单元测试。
3. **避障 FSM**：`avoid.go` + 测试（时间注入、声呐有效窗、IR 融合、选向、超时）。
4. **协议 + comm + mailbox**：`pkg/protocol` 帧/CRC/命令/遥测/环；`firmware/internal/comm` 权限/响应；测试；`host/ioctl` 改造。
5. **显示**：`firmware/internal/drivers/oled` 页级驱动 + 字体；两车接入；生产路径不再导入 DMA。
6. **Arcade 重写**：单循环 + 安全门 + 无直接 I2C；构建/尺寸。停用后把 `pkg/display`、`pkg/device`、`pkg/ioctrl` 等（若两车都不再使用）迁入 `legacy/`。
7. **AkeMan 重写**：单循环 + Manual/Tracker/Auto + MPU/声呐/IR；构建/尺寸。停用后把 `pkg/i2cbus`、`pkg/oleddma` 等迁入 `legacy/`；**两车全部改用 `firmware/internal/*` 后**，把旧 `pkg/`、`sensor/` 整体迁 `legacy/pkg`、`legacy/sensor`，并用脚本把 legacy 的 import 改到 `legacy/...`。
8. **上位机**：`host/pi4b`、`host/gui`、`host/bluetooth` 协议/文档同步；`docs/protocol.md`。
9. **文档与提示词**：analysis/requirements/implementation/hardware/verification；CLAUDE.md/skill/rules/commands。
10. **验证**：gofmt、go test、两车构建、实车清单；结果回写。

每阶段小步提交/构建；不一次性改两个入口。目录迁移是第 1 阶段，先保证“只搬家、不改行为”两车仍可编译，再开始功能重写。

---

## 16. 风险与缓解

| 风险 | 影响 | 缓解 |
|---|---|---|
| Flash 超 63KB | 无法烧录 | 每阶段测尺寸；按第 14 节顺序裁剪；保留旧的 57.7KB 可回退 |
| 实车参数未调 | 控制效果差 | 配置集中；实车清单逐项记录；不声称已调好 |
| PS2 失联 disarm 需重新 START | 操作不便 | `StopOnLinkLoss` 可配；实车确认 |
| 声呐扫描 4×250ms 仍偏慢 | 避障反应 | 可调 `ScanSettleMs`；后续可改连续扫描 |
| MPU 偏航符号/漂移 | 转向结束不准 | `YawSign` 标定；无 IMU 时间兜底 |
| I2C 400kHz 线长不稳 | OLED/PCA/MPU 异常 | 配置可回退 100kHz；I2C 错误计数；OLED 页刷新可降频 |
| 页级刷新出现短暂混帧 | 视觉 | 调试屏可接受；必要时改为只刷脏页 |
| 新协议与旧上位机不兼容 | 旧工具失效 | 文档标注版本；`host/ioctl`/`pi4b` 同步；旧 `ioctrl` 移入 `legacy/pkg` |
| Arcade 是否真有转向舵机 | 行为不符 | `HasSteeringServo` 配置；默认 false（还原原始代码），实车确认 |
| Link 模式安全 | 远程误驱动 | 显式 arm + 500ms 超时；默认可用但文档强调 |
| 丢线搜索策略 | 循迹表现变化 | 配置 `SearchThenStop`/`Continue`/`Stop`；实车调 |

---

## 17. 待用户/实车确认

**已确认（2026-11-22 用户）**

- 非 Link 模式下，上位机只读 + 急停；PID/level/舵机在 disarm（或 Link）时可改；驱动只能在 Link 模式且 armed。
- Link 模式不要求 PS2 在线；Link 期间忽略 PS2 失联；退出 Link 一律 disarm。

以下有默认值，不阻塞实施，但需在实车清单中确认：

1. **Arcade 是否有 ch0 转向舵机**：默认 `HasSteeringServo=false`（原始代码未启用）；当前分支曾启用。
2. **避障默认转向**：默认 `Tank`（保留现有行为）；可选 `Arc`，实车对比后定。
3. **PS2 失联是否 disarm**：默认是；若希望仅停车保持 armed，改 `StopOnLinkLoss`。
4. **遥测默认开启**：默认两车都开；AkeMan 原来关闭。
5. **Link 模式是否保留**：默认保留；可配置关闭。
6. **PS2 摇杆 ±90 映射**：保留现状（满杆 90）；若希望满 100，改 `StickScale` 并实车重调。
7. **上位机 GUI 范围**：CLI/树莓派必须同步；Python GUI 可标记为可选阶段。

---

## 18. 验收标准

1. 两车 `tinygo build -target=bluepill -size short` 成功；Flash ≤ 63KB、RAM ≤ 12KB。
2. `gofmt -l firmware pkg host` 无输出；`go test ./firmware/internal/control ./firmware/internal/comm ./pkg/protocol ./pkg/textfmt` 全通过。
3. 两车不再导入旧 `pkg/ioctrl`、`pkg/i2cbus`、`pkg/oleddma`、`pkg/display`（已迁 `legacy/pkg`）；生产路径无 DMA/中断刷屏。
4. 所有执行器写入经过 `hw.ApplyDrive` 的安全门；PS2 失联/Tracker/Auto/坦克转向/SELECT 场景均停车。
5. `-1` 速度、负 Itoa、IR 回高、循迹丢线方向、声呐 -1 覆盖均有测试或代码修复。
6. 新协议帧/CRC/遥测在固件与上位机 CLI 之间互通；错误帧可重同步。
7. 避障 FSM 无不可达状态；扫描约 1.2–1.4s；冷却/45° 优先/超时生效。
8. `CLAUDE.md` 与 `.claude/skills/stm32-tinygo-car/SKILL.md` 可被 Claude Code 识别，准确描述构建/约束/验证。
9. `docs/requirements.md` 可独立作为重新设计需求的输入；`docs/implementation.md` 可让新开发者完成构建、调试与调参。
10. 实车清单全部有记录；未通过项在 `docs/verification.md` 标注原因与后续动作。
11. PS2 主路径为快速读取（≤5ms）；拔出后约 150ms 内停车 disarm；armed 时无 reconfig 长阻塞。
12. Link 不依赖 PS2 可进入/驱动；主机权限表按 §10.4 实现；`System.Stop` 始终急停；退出 Link 一律 disarm。
13. `LineSensorOrder` 可配置；实车把线放在 `Tracking1` 下方时 `LineError<0` 且向左修正；测试覆盖两种顺序。
14. 根目录只保留 `firmware/ host/ pkg/ legacy/ docs/ scripts/` 与项目文件；`firmware/{akeman,arcade}` 构建路径生效；`pkg/` 只含 `protocol`、`textfmt`；`legacy/` 有 README；根目录无已编译二进制；旧文档在 `docs/archive`。

---

## 19. 附录：问题→修复映射

| 问题 | 修复位置 |
|---|---|
| PS2 失联继续行驶 | `firmware/internal/control/safety.go` + `hw.ApplyDrive` 安全门；`mode_*.go` 只产出 frame |
| 避障坦克转向绕过 Ready | 坦克转向改为 `DriveFrame.UseWheelSpeeds`，仍经 `ApplyDrive` |
| Arcade UART 直接 I2C | `pkg/protocol/mailbox` + 主环应用；RX 不碰硬件 |
| OLED DMA 饥饿/竞态 | `firmware/internal/drivers/oled` 页级阻塞；生产不导入 `i2cbus/oleddma` |
| IR 掩码锁死 | 主路径直接轮询；`SensorHub` 副本 bug 修复作为防御 |
| 循迹丢线反向 | `firmware/internal/control/tracker.go` 符号修正 + 测试 |
| L298N -1 哨兵 | `firmware/internal/drivers/motor/l298n.go` 删除哨兵；纯混控测试 |
| 协议三端不一致 | `pkg/protocol` 单一实现；host CLI/pi4b 同步 |
| 负 Itoa 空白 | `pkg/textfmt.Itoa` 修 + 测试 |
| 声呐 -1 覆盖 | `SonarState` 最近有效值 + 150ms 窗口 |
| 调度不确定 | 单 10ms 环 + 周期表；显示页刷新让位 |
| 中位 50µs 不一致 | `SteeringTrimNs` 配置；stop/center 统一 |
| MPU 溢出/无健康 | int64 累加 + `Healthy` |
| 编码器“速度”语义 | 改 counts/s 或明确 delta |
| 重复实现/死代码 | 主路径收敛；旧包迁 `legacy/` 并标注 |
| 根目录混杂/实验目录 | `firmware/`（含 `internal/`）+`host/`+`pkg/`+`legacy/`；第 15 节阶段 1 |

---

## 20. 下一步

1. 用户评审本设计文档（含目录重组）。
2. 通过后调用 `superpowers:writing-plans` 产出分阶段实施计划；第 1 阶段先做“只搬家、不改行为”的目录迁移。
3. 按计划小步实现，每阶段 `gofmt`、`go test`、两车 `tinygo build`，记录尺寸。
4. 实车验证并回写 `docs/verification.md`。
