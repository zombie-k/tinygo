# STM32 固件代码流程图与执行逻辑指南

- 适用代码：`firmware/app/{akeman,arcade/enc,arcade/tt,follow}`、`firmware/internal/apprun`、`firmware/board`、`firmware/control`、`firmware/comm`、`firmware/driver/*`
- 文档定位：本文是 [`implementation.md`](implementation.md) 的**可视化导读与流程图 Companion**——先看本文的流程图建立全局脉络，需要查具体公式或协议字节时再跳转到 [`algorithms-and-theory.md`](algorithms-and-theory.md)、[`protocol.md`](protocol.md) 与 [`hardware.md`](hardware.md)。

---

## 1. 全景架构与四车入口关系

所有 STM32 固件都遵守严格的单向依赖：**车入口 (`app/*`) 只做硬件装配与节拍编排，共享运行时 (`internal/apprun`) 管调度与通用外设，纯控制核心 (`control`/`comm`) 绝不碰硬件寄存器**。

```mermaid
flowchart TB
    subgraph Apps["生产固件入口 (package main, 统一 4KB 栈 targets/bluepill-4k.json)"]
        AK["firmware/app/akeman<br/>阿克曼/差速双策略 + 转向舵机 + 编码器 + MPU/IR"]
        AR["firmware/app/arcade/enc<br/>差速 + 编码器 (DCE 裁剪 MPU/转向/避障/云台)"]
        TT["firmware/app/arcade/tt<br/>差速 TT 开环 + MPU/IR (DCE 裁剪编码器/转向/云台)"]
        FL["firmware/app/follow<br/>行人跟随差速 + 二维云台 + Offboard防撞 (DCE 裁剪 MPU/循迹/避障)"]
    end

    subgraph Runtime["共享运行时与板级层"]
        RUN["firmware/internal/apprun<br/>EarlyInit / InitI2C1(SWRST自愈) / App.Run(caps, &spec) (IWDG 2.5s)<br/>编译期 Caps 裁剪 / 32B有界UART RX / PS2指数退避 / SonarServo / DisplayRunner / 24B遥测"]
        BRD["firmware/board<br/>唯一引脚表 board.PCB / DisableJTAG / IWDG硬件看门狗"]
    end

    subgraph Pure["纯逻辑层 (无 machine 依赖, 可笔记本 go test)"]
        COMM["firmware/comm<br/>协议帧解码分发 → 防武装劫持 + Stop-wins + 跳变拍 Action 一致性"]
        CTRL["firmware/control<br/>安全门(Arm/Stop) / 正交转向(AK/AR) / 模式仲裁 / Manual / Line / Auto / Link / 速度环 / 二维云台"]
        PROTO["pkg/protocol<br/>AA 55 帧 / CRC-8 / 24B遥测(兼容16B) / SPSC带外急停邮箱"]
    end

    subgraph Drivers["底层硬件驱动 (firmware/driver/*)"]
        DRV["motor(TB6612 TIM4) | encoder(TIM2/3) | ps2(软SPI+DWT)<br/>sonar(EXTI+DWT) | line(5路GPIO) | oled(I2C1 DMA)<br/>servo(PCA9685 I2C1) | mpu6050(I2C1零分配) | i2cbus(EnterControl)"]
    end

    AK & AR & TT & FL --> RUN
    AK & AR & TT & FL --> BRD
    AK & AR & TT & FL --> COMM
    AK & AR & TT & FL --> CTRL
    AK & AR & TT & FL --> DRV
    COMM --> CTRL
    COMM --> PROTO
    RUN --> PROTO
    RUN --> DRV
```

### 硬件定时器与总线所有权（STM32F103C8T6）

| 资源 | 唯一所有者 | 关键注意事项 |
|------|------------|--------------|
| `TIM1` | TinyGo 系统节拍 (`time.Sleep` / `Now`) | 必须先执行 `scripts/patch-tinygo-f103-tick.sh` 迁出 `TIM4` |
| `TIM2` / `TIM3` | 左编码器 (`PA0/PA1`) / 右编码器 (`PA6/PA7`) | `arcade/tt` 无编码器不占用（DCE 裁剪） |
| `TIM4` | TB6612 电机 PWM (`PB8/PB9`, 20kHz) | 切勿与未打补丁的 TinyGo 节拍冲突 |
| `I2C1 (PB6/PB7)` | OLED (`0x3C` DMA) + PCA9685 (`0x40`) + MPU6050 (`0x68`) | 共享 400kHz 总线；控制事务经 `i2cbus.EnterControl/LeaveControl` 抢占 OLED 并等待物理 STOP/BUSY 空闲，卡死自动 `SWRST` + 9-clock 恢复 |
| `UART1 (PA9/PA10)` | 上位机 / HC-05 蓝牙 / 树莓派 (115200 8N1) | USB-to-TTL 与蓝牙不可同时插在 `PA9/PA10` |
| `IWDG (0x40003000)` | 芯片内部独立看门狗 (LSI ~40kHz) | 零引脚占用；启动校准后由 `apprun.RunLoop` 开启 **2500ms**，主循环每 10ms 喂狗（PS2 `Reconfigure` 前亦主动喂狗） |

---

## 2. 上电启动流程（`init()` → `main()`）

```mermaid
flowchart TD
    S0(["上电复位"]) --> S1["init() → apprun.EarlyInit(pins)<br/>1. board.DisableJTAG() 释放 PA15/PB3/PB4<br/>2. 立即拉低 TB6612 四路方向脚防开机微动<br/>3. UART1 115200 初始化 + PC13 LED 熄灭"]
    S1 --> S2["apprun.BootSequence()<br/>等 1s 电源稳定 → LED 闪 6 次<br/>打印开机 banner → 开启 DWT 周期计数"]
    S2 --> S3["setup() 硬件构造<br/>1. TB6612 PWM(20kHz) 并立即 Stop() + 再次 DisableJTAG<br/>2. 循迹/超声中断/红外/编码器/PS2<br/>3. apprun.InitI2C1 (9时钟解锁 + 400kHz + 注册 SWRST 运行期自愈)<br/>4. PCA9685回90° → MPU → OLED"]
    S3 --> S4["ps2Rdr.Configure()<br/>单次握手切红灯模拟模式<br/>(失败不致命，留给非 Offboard 指数退避慢恢复)"]
    S4 --> S5{"本车是否带 MPU?<br/>(akeman / arcade/tt)"}
    S5 -- "是" --> S6["apprun.CalibrateMPU()<br/>探测健康 → 提示静止并阻塞 2s<br/>执行零偏校准 → 锁存 mpuCalibrated"]
    S5 -- "否" --> S7["跳过 MPU 校准"]
    S6 --> S7
    S7 --> S8["apprun.RunLoop() 初始化状态与通信<br/>st = control.NewState(cfg) (Level=0, Disarmed)<br/>启动唯一后台 goroutine: go apprun.UARTReceiverTask(...)"]
    S8 --> S9["board.EnableWatchdog(2500)<br/>启动 2500ms 硬件看门狗<br/>(必须放在 2s MPU 校准之后!)"]
    S9 --> S10(["进入 10ms 固定节拍主循环 TickGrid"])
```

---

## 3. 核心：单拍 10ms 主循环执行流

**读懂这一张图，就读懂了 80% 的 STM32 固件代码。** 每一拍（10ms）严格按「喂狗 → 采输入 → 收上位机帧 → 安全与控制计算 → 写执行器 → 发应答/遥测 → 刷 OLED」顺序执行，显示永远排在最后，绝不阻塞控制。

```mermaid
flowchart TD
    T0(["grid.Next() 10ms 节拍到点"]) --> T1["board.FeedWatchdog()<br/>喂狗，防死锁复位"]
    T1 --> T2["ReadInputs(tick, nowMs)<br/>• 每 10ms: 5路循迹 GPIO + 清 PS2 Pressed 边沿<br/>• 每 20ms: MPU6050 经 i2cbus.EnterControl 读偏航 (零堆分配)<br/>• 每 30~50ms: PS2 单次快读 ReadGamepadFast<br/>• 每 50ms: 红外 + SonarServo.Poll(三点中值滤波+静音窗) + 编码器"]
    T2 --> T3["apprun.DrainMailbox(&mailbox)<br/>每拍最多弹出 4 帧（含满队带外急停保留原始 Dev/Seq）"]
    T3 --> T4["comm.HandleBatchInto(frames, &st, cfg, nowMs)<br/>校验权限/防武装劫持/Stop-wins 批隔离 → 更新 State/PID/Level<br/>产出 HostInput + Replies + 延迟 Actions"]
    T4 --> T5["control.Update(&st, in, cfg, nowMs)<br/>(见第 4 节内部 6 步流水线)"]
    T5 --> T6{"本拍是否触发 Stop?<br/>(Host Stop 或 PS2 SELECT)"}
    T6 -- "是" --> T7["clearHostOverrides()<br/>清除上位机舵机持久覆盖"]
    T6 -- "否" --> T8["ApplyDrive(&st, frame)<br/>1. apprun.ApplyMotor: 仅 Armed && !Failsafe 输出 Brake/PWML/PWMR，否则 Stop()<br/>2. 写转向/声呐/云台舵机 (i2cbus.EnterControl 抢占 + 2°防抖 + 累计>=5°静音窗)"]
    T7 --> T8
    T8 --> T9{"无 Stop 且 control.Update<br/>内部 Armed/Mode 未变化?"}
    T9 -- "是" --> T10["执行延迟 Actions<br/>(上位机显式舵机/云台定位 / ResetYaw)"]
    T9 -- "否" --> T11["整批跳过 Actions<br/>(Stop-wins 契约：防安全归零后舵机再动)"]
    T10 --> T11
    T11 --> T12["apprun.WriteFrame(Replies)<br/>主循环作为唯一 UART 写者有界 TXE 发出应答帧"]
    T12 --> T13["servicePS2Recovery()<br/>仅非 Offboard、Disarmed 且离线时指数退避(1s→8s)重连（Reconfigure 前喂狗）"]
    T13 --> T14["每 100ms: SendTelemetry()<br/>打包 24B v2 标准遥测帧经 UART1 发往上位机"]
    T14 --> T15["ServiceDisplay()<br/>250ms 重绘显存 → 50ms 最小间隔启动 DMA<br/>DMA 超过 100ms 强制 Abort 防止卡死"]
    T15 --> T16["每 500ms 翻转心跳 LED → tick++"]
    T16 --> T0
```

---

## 4. `control.Update` 内部 6 步流水线与安全状态机

所有模式（`Manual` / `Line` / `Auto` / `Link`）都必须夹在 **`UpdateSafety`（入口安全检查）** 和 **`ApplySafety`（出口强制门控）** 之间，任何算法都无法绕过安全门直接驱动电机。

```mermaid
flowchart LR
    U1["1. UpdateSafety<br/>• Offboard: 超500ms无驱动→LinkLost退RC<br/>• 非Offboard: 曾连过PS2且连丢3包→PS2Lost<br/>• 同步实时 st.IMUOK"] --> U2["2. handleButtons<br/>• SELECT(最高优先): 急停+退出Offboard+云台回中<br/>• START: 切换武装并清锁存<br/>• L1/L2/R1: 切RC/AutoLine/AutoAvoid(必撤防)<br/>• R2: AK↔AR 转向策略(仅CAP_STEER_SERVO)<br/>• △/×/□: Level +10/-10/清零 / ○: 外设回中"]
    U2 --> U3["3. 模式分支计算 (正交 mixSteer)<br/>• RC: LY×Level/100, LX转向, RX声呐水平扫角<br/>• AutoLine: 5路加权误差 → 真实dt变步长PID<br/>• AutoAvoid: 避障FSM (扫描+统一AR原地转)<br/>• Offboard: 消费上位机锁存 Drive/Wheel"]
    U3 --> U4["4. ApplySafety 出口门<br/>若 !Armed || Failsafe:<br/>强制 Left=Right=PWM=0, 声呐=90°"]
    U4 --> U5["5. SpeedState 速度环 + 堵转保护<br/>• 闭环(50ms): 前馈 + 增量PID + 斜坡 + 堵转锁存<br/>• 开环(10ms): 目标 + SlewLimit斜坡 + 死区"]
    U5 --> U6["6. 二维云台 10ms 状态机 (仅 CAP_GIMBAL)<br/>• SELECT/模式切换/故障边沿优先回中<br/>• RC(!Failsafe) 十字键 10ms 分频手控 + 斜坡输出"]
```

### 全车型唯一 PS2 手柄按键总表（实车操作必看）

> 实机 PS2 手柄无 `L3` / `R3`（与 `RY` 一律保持安全 no-op）；未装配对应外设的车型上对应按键一律安全 no-op。

| 按键 / 摇杆 | 触发 | 统一功能定义 | 适用模式与安全考量 |
|-------------|------|--------------|--------------------|
| `SELECT` | 电平（最高优先） | **全局急停**：停车、Disarm、锁存 `FAILSAFE_DISARMED`、退出 Offboard 回 `RC`、清上位机覆盖并回中云台/声呐 | **全部模式**；压过同拍一切按键与上位机指令 |
| `START` | 边沿 | **武装 / 撤防**（武装时清除全部故障与堵转锁存） | 非 Offboard（Offboard 强制忽略）；上电默认 `DISARMED` |
| `LY` / `LX` | 模拟 | `LY`（前推正）底盘油门 `LY×Level/100`；`LX`（右推正）底盘转向（不乘 `Level`） | `RC` + Armed；前向 IR 限制前进，倒车不限；**开机 `Level=0` 需先按 `△` 加档** |
| `L1` / `L2` / `R1` | 边沿 | 切换 `MODE_RC` / `MODE_AUTO_LINE`（需 `CAP_LINE`）/ `MODE_AUTO_AVOID`（需 `CAP_AUTO_AVOID`） | **全部模式**；切模式必 Disarm；无对应能力位安全 no-op |
| `R2` | 边沿 | **切换底盘转向策略**：`STEER_ACKERMANN`（`AK`）↔ `STEER_ARCADE`（`AR`，前轮回正 90° 可原地转） | `RC` 未武装或静止（`\|LY\|<5`）；仅 `CAP_STEER_SERVO`（`akeman`）生效，其余车型 no-op |
| `△` / `×` / `□` | 边沿 | 速度档 `Level +10` / `-10`（`0..90`）/ **`□` 一键归零（`Level=0`）** | 非 Offboard；三枚档位键集中在右四键区 |
| `○` | 边沿 | **外设舵机一键回中**：云台回 `(PitchCenter, YawCenter)` + 声呐回 `90°` + 清上位机舵机/云台持久覆盖 | `RC`（`!Failsafe`）；未装配的轴自动跳过 |
| 十字键 `↑↓←→` | 电平+10ms 分频 | 二维云台 Pitch 抬头/低头、Yaw 左转/右转微调（默认 20ms/° = 50°/s） | `RC`（`!Failsafe` 且非 `SELECT` 拍）；仅 `CAP_GIMBAL`（`follow`）生效 |
| 右摇杆 `RX` | 模拟（右推正） | **声呐水平扫角 `180°(左)..90°(中)..0°(右)`**，公式 `(100-RX)×180/200` | `RC` + Armed；仅 `CAP_SONAR_SERVO` 生效 |
| `RY` / `L3` / `R3` | — | **安全 no-op** | 实机无 `L3`/`R3`，`RY` 留空防串轴 |

---

## 5. UART 串口双协程通信流（为何不竞态）

固件只有 **2 个执行上下文**：主循环和唯一的 UART RX 协程，中间通过 **8 槽无锁 SPSC 环形邮箱 (`protocol.Mailbox`)** 解耦，避免旧版固件在 RX 协程里直接写 I2C 导致总线死锁。

```mermaid
sequenceDiagram
    participant Host as 上位机 / 树莓派
    participant RX as UART RX goroutine
    participant MB as protocol.Mailbox (8槽)
    participant Main as 10ms 主循环 (唯一I2C/TX写者)

    Host->>RX: 串口字节流 (AA 55 ... CRC ED)
    RX->>RX: 每轮最多消费 32B → Decoder.Feed() + CRC8校验 → runtime.Gosched()
    RX->>MB: Push(Frame) (满则丢新帧记溢出；急停帧带外锁存并保留 Dev/Seq)
    Note over RX: 绝不碰 I2C、绝不写 UART、绝不改 State

    Main->>MB: DrainMailbox() 每拍最多取 4 帧
    Main->>Main: comm.HandleBatchInto() → control.Update() → ApplyDrive()
    Main->>Host: apprun.WriteFrame(Reply RSP)
    Main->>Host: 每 100ms SendTelemetry(24B EVT)
```

---

## 6. OLED DMA 与 I2C1 总线防卡死流程

`OLED`、`PCA9685` 和 `MPU6050` 共用一条 400kHz `I2C1`。为防止 1025 字节刷屏阻塞 10ms 主循环，OLED 采用 `DMA1_Channel6` 异步刷屏，并用 100ms 墙钟看门狗兜底：

```mermaid
flowchart TD
    D0["ServiceDisplay(nowMs)"] --> D1{"DMA 正在忙且耗时 >= 100ms?"}
    D1 -- "是 (电机EMI致DMA卡死)" --> D2["oled.AbortDMA()<br/>关中断清DMA/I2C寄存器并解锁 i2cbus"]
    D1 -- "否" --> D3{"距上次重绘 >= 250ms?"}
    D2 --> D3
    D3 -- "是" --> D4["Draw() 只写内存显存 (零堆分配)<br/>标记 dirty = true"]
    D3 -- "否" --> D5{"dirty 且距上次刷新 >= 50ms?"}
    D4 --> D5
    D5 -- "是" --> D6["Dev.FlushAsync() 启动 DMA1_Ch6 (~23ms)"]
    D6 -- "启动成功" --> D7["记录 dmaStartMs, fails=0<br/>(控制事务经 i2cbus.EnterControl 抢占并等 STOP/BUSY 空闲，卡死触发 SWRST+9-clock 自愈)"]
    D6 -- "连续失败 5 次" --> D8["置 displayOK=false 降级关屏<br/>控制主循环继续正常运行"]
```

---

## 7. Auto 自动避障状态机（AkeMan / TT）与 Follow 前进门控

### 7.1 Auto 避障 FSM 与直行 IMU 航向保持（`firmware/control/avoid.go`）

> 在 `Idle` 巡航阶段，若已配置 `HeadingHoldKp > 0` 且 `IMUOK=true`，会锁定当前航向运行 PI 纠偏（详见 [`algorithms-and-theory.md`](algorithms-and-theory.md) §9）；未接 IMU 时自动退化为 `Left = Right = cruise`。

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Stopping: 超声 < 350mm 或 左/右IR触发
    Stopping --> ScanSet: 停车满 100ms (i = 0..3)
    ScanSet --> ScanSettle: 声呐舵机指向 [180°, 135°, 45°, 0°]
    ScanSettle --> ScanSample: 稳定 250ms 后采样
    ScanSample --> ScanSet: i < 4 继续下一角
    ScanSample --> Choose: 4 角采完
    Choose --> Turn: IR否决整侧 → 选最大距离(45°滞后优先)<br/>四向全阻塞则 180° 调头
    Turn --> Cooldown: IMU偏航达标(±5°) 或 超时(2.5/3/4s)
    Cooldown --> Idle: 冷静 300ms
    Stopping --> Idle: !Armed 或总耗时超 10s (AvoidMaxTotalMs)
    ScanSet --> Idle: !Armed 或总耗时超 10s
    ScanSettle --> Idle: !Armed 或总耗时超 10s
    Turn --> Idle: !Armed 或总耗时超 10s
```

### 7.2 行人跟随统一 Offboard 前向防撞门控（`firmware/control/link.go`）

在 `follow` 固件里（`cfg.OffboardObstacleGate = true`），`CMD_CHASSIS_DRIVE` 与 `CMD_CHASSIS_WHEEL` 经混控落入统一轮速域后，在 `control/link.go` 中施加一致门控：
- **倒车（`Left + Right < 0`）与纯原地旋转（`Left + Right == 0`）**：直接放行以便脱困；
- **净前进（`Left + Right > 0`）且前向 IR 触发**：若 `IRThrottleLimit <= 0`（`follow` 默认 `0`）直接归零并置 `FLAG_OBSTACLE | FLAG_BRAKE`；否则钳位轮速到 `IRThrottleLimit` 并置 `FLAG_OBSTACLE`；
- **净前进且超声有效触发（`< 350mm`）**：锁存障碍标志、左右轮与转向全归零并置 `FLAG_OBSTACLE | FLAG_BRAKE`（短路制动）；需目标退回 **`350mm + 30mm`（380mm）滞回阈值** 才解除锁存，防止边界抖动蹿车。

---

## 8. 按现象快速查代码定位表

| 实车现象 | 第一怀疑点 | 直接查看的文件与函数 |
|----------|------------|----------------------|
| 按 `START` 后转向正常，但推左摇杆 `LY` 油门不动 | 开机 `Level=0`，未按 `△` 加档 | `firmware/control/types.go` (`NewState`)、`manual.go` (`updateManual`) |
| 电机一转系统延时、节拍乱套或偶发重启 | TinyGo 未打 `TIM1` 补丁，与 `TIM4` PWM 冲突 | `scripts/patch-tinygo-f103-tick.sh`、`firmware/board/board.go` |
| PS2 响应慢、偶发乱按或无操作乱转 | 坏包校验 / 阻塞重试 / 误按 `R1` 进 `AutoAvoid` | `firmware/driver/ps2/playstation.go` (`ReadGamepadFast`)、`internal/apprun/runtime.go` |
| 舵机抖动或偶尔不响应 | OLED DMA 占总线 / 摇杆未武装 / I2C1 冲突 | `firmware/internal/apprun/runtime.go` (`SonarServo` / `DisplayRunner`)、`firmware/driver/i2cbus/bus.go` |
| 闭环一给油就锁死停车 (`Stall`) | 编码器极性 `EncoderSign` 反了或 `MaxPulses` 未标定 | `firmware/control/speed.go` (`step`)、`firmware/app/<car>/config.go` |
| 上位机收不到数据或乱码 | `PA9/PA10` 未交叉接 / 未共地 / 蓝牙与 USB-TTL 冲突 | `firmware/board/board.go`、`host/desktop/ground_station.py` |
