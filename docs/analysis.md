# 当前状态分析（2026-12-09 全栈重构与并发安全加固后）

> **2026-12-09 同步说明**：当前生产入口为四套固件（`firmware/app/{akeman,arcade,tt,follow}`），全部收口至共享运行时 `firmware/internal/apprun`（`EarlyInit`/`InitI2C1`/`RunLoop`/`SonarServo`/`ApplyMotor`/`OverrideGuard`）与统一 4KB 栈 target（`targets/bluepill-4k.json`），IWDG 独立看门狗为标称 **2500ms**；`UARTReceiverTask` 限制 32B/轮 + `Gosched`；`PS2Reader.Recover` 在 Offboard 跳过且指数退避（1s→8s）并在 `Reconfigure` 前喂狗；`i2cbus.EnterControl/LeaveControl` 增加物理 STOP/BUSY 空闲等待与 `I2C1.SWRST` + 9-clock 运行期自愈；`mpu6050` 消除 50Hz 堆逃逸；`control.Arm` 复位速度环消除 `FAILSAFE_STALL` 重武装二次锁死；`control/link.go` 统一 `OffboardObstacleGate`（30mm 滞回 + `FLAG_BRAKE`）；`comm` 阻断本地已武装车辆被外部 `SetMode(OFFBOARD)` 劫持，同批 Stop 后写命令均回 `RESULT_BUSY`；`Mailbox.TakeEmergencyStopFrame` 保留原始 `Dev/Seq`；`edge/agent` 切换白名单仲裁、Fail-Closed 遥测看门狗、串口连错 10 次退出与分片让路；`vision/detect` 与 `vision/follow` 完成 ORT 加锁、NaN/时间回跳/长停顿斜率限幅加固，并新增 `vision/follow/cmd/simstep`；`host/desktop` 拆分 `_tx_lock` 与 `_conn_gen` 消除急停/保活/异步重连竞态；`scripts/gen-protocol.py --check` 同步校验 24B 遥测与 `pkg/relay` 11 项常量。下表历史修复记录保留供追溯。

- 基线：四车共享架构工作树（`firmware/app/{akeman,arcade,tt,follow}` + `firmware/{board,control,comm,driver,internal/apprun}`
  + `pkg/{protocol,relay,transport,textfmt}` + `edge/agent` + `host/*` + `vision/{capture,detect,follow,sim}`）；旧 `pkg/*`、`sensor/*`、`host/{gui,pi4b}` 已归档在 `legacy/`。
- 目标硬件：STM32F103C8T6（Blue Pill，64KB Flash / 20KB RAM）+ PCB V2。
- 工具链：TinyGo 0.44.0 / Go 1.25.1 / 统一 `-target=./targets/bluepill-4k.json`（`./scripts/build.sh`）。
- 本文只描述**当前代码事实**；需求条目见 [`requirements.md`](requirements.md)，实现细节见 `implementation.md`。
- 设计动机与 As-built 见 [`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md)；更早分析见 [`stm32-project/`](stm32-project/)（历史）。

## 1. 产品与入口

| 产品 | 正式入口 | 定位 | 默认模式 | 关键差异 |
|------|----------|------|----------|----------|
| AkeMan | `firmware/app/akeman` | 完整车：手动 / 循迹 / 自动避障 / Link | Manual | Ackermann 混控 + PCA9685 ch0 转向舵机、MPU6050、前向双 IR、编码器、超声扫描 |
| Arcade | `firmware/app/arcade` | 简易车：手动 / 循迹 / Link | Line | 纯 Arcade 混控、无转向舵机、无 IMU、无前向 IR、`AllowAuto=false` |

**正式 vs 历史**

| 类别 | 路径 | 说明 |
|------|------|------|
| 正式固件 | `firmware/app/akeman`、`firmware/app/arcade` | 唯一可烧录入口；两者都只装配硬件并跑 10ms 主循环 |
| 共享层 | `firmware/{board,control,comm,driver}` | `control`/`comm` 为纯包；`driver` 为外设（单数包名） |
| 共享纯包 | `pkg/protocol`、`pkg/textfmt` | 固件与上位机共用，可 host 测试 |
| 上位机 | `host/desktop`（唯一原生 Qt 地面站）、`host/{ioctl,gamepad}`、`host/bluetooth/btctl.py`、`edge/agent`（树莓派中枢） | 默认 `serial://` 或 `udp://<pi-ip>:9000` |
| 外设示例 | `firmware/examples/{oled,oled_demo,bluetooth,ps2,motor,motor_calib,sonar,line,mpu6050,servo,servo_ps2,encoder}` | 单外设实机冒烟/标定，不参与生产构建 |
| 历史归档 | `legacy/**`、`docs/stm32-project/**` | 冻结快照，不参与正式构建，不保证可编译；生产禁止导入 |

迁移前的旧固件入口目录（历史）只出现在归档与旧提交中。当前统一构建命令（4KB 主栈 target）：

```bash
./scripts/build.sh
```

## 2. 包职责

| 包/文件 | 职责 | 主要依赖/边界 |
|---------|------|----------------|
| `firmware/app/akeman/main.go` | 启动（`apprun.EarlyInit`/`BootSequence`/`CalibrateMPU`）并委托 `apprun.RunLoop` 编排主循环 | `apprun`、`control`、`comm`、`protocol` |
| `firmware/app/akeman/config.go` | AkeMan `control.Config` 值、引脚、周期/通道常量 | `board`、`control` |
| `firmware/app/akeman/io.go` | 外设构造（`apprun.InitI2C1`/`SonarServo`/`ApplyMotor`/`OverrideGuard`）、读传感器、写执行器、遥测/显示调度 | `driver/*`、`machine`、PCA9685 |
| `firmware/app/akeman/ui.go` | 8 行 OLED 画面，只写 framebuffer | `driver/oled`、`textfmt` |
| `firmware/app/{arcade,tt,follow}/{main,config,io,ui}.go` | 同上（已删除冗余 `uart.go` 与 `follow/gate.go`） | 同上；统一 `apprun.RunLoop` 与 `targets/bluepill-4k.json` |
| `firmware/board` | PCB V2 引脚表（`Akeman`/`Arcade`）、`DisableJTAG()` | 只导入 `machine`/`volatile`/`unsafe` |
| `firmware/control` | 类型、混控、PID、循迹、安全门、模式仲裁、避障 FSM、Link | 纯包：不导入 `machine`/`time`/驱动 |
| `firmware/comm` | 协议请求 → 状态修改 + 应答 + 延迟动作；权限表 | 导入 `control`、`pkg/protocol`；纯包 |
| `firmware/driver/motor` | TB6612FNG 双 H 桥（20kHz、STBY 可选、Stop/Brake） | `machine`；纯逻辑可 host 测试 |
| `firmware/driver/line` | 5 路循迹原始电平读取 | `machine` |
| `firmware/driver/sonar` | HC-SR04 触发、DWT 中断测宽、`TryRead()` 单次消费 | `machine`、`dwt` |
| `firmware/driver/mpu6050` | MPU6050 读取、int64 偏航积分、`Healthy()` | `tinygo.org/x/drivers` |
| `firmware/driver/encoder` | TIM2/TIM3 四倍频编码器 | `machine`、寄存器 |
| `firmware/driver/ps2` | PS2 读/配置；嵌入 `ButtonState`（`Down`/`Pressed`/`Released`）；摇杆 ±90 | `machine`、`dwt` |
| `firmware/driver/oled` | SSD1306 双缓冲 + 整帧 DMA；`Flush`/`FlushAsync`/`WaitIdle` | `machine`/`device/stm32`、`i2cbus` |
| `firmware/driver/i2cbus` | I2C 控制优先锁（`RunControl` 可抢占显示 DMA） | 纯锁逻辑可 host 测试 |
| `firmware/driver/servo` | PCA9685 通道校验、脉宽/角度/`SetFromStick` | `pca9685` |
| `firmware/driver/dwt` | Cortex-M DWT 周期计数 | `device/arm`、`machine` |
| `pkg/protocol` | 帧编解码、CRC-8、命令常量、16 字节遥测、SPSC mailbox | 纯包 |
| `pkg/textfmt` | `Itoa`（含负数/最小 int）、`HexString`、`Clamp16` | 纯标准库 |
| `host/internal/link` | 串口连接、命令构造、响应/遥测解析 | `pkg/protocol`、`pkg/textfmt`、串口库 |

依赖方向（简化）：

```
host/desktop, host/bluetooth, host/ioctl, host/pi4b, host/gamepad ──> pkg/textfmt
host/desktop, host/bluetooth link-test ──> pkg/protocol (Python mirror)
firmware/app/* ──> board / control / comm / driver ──> machine
                              ├─ control  (pure)
                              └─ comm ──> control, pkg/protocol
```

生产代码不导入 `legacy/`；根目录旧 `pkg/`/`sensor/` 已不存在（`pkg/` 只剩 `protocol`、`textfmt`）。已用以下命令核对（无输出）：

```bash
grep -R "zombie-k/tinygo/pkg/\(board\|device\|display\|dwt\|encoder\|i2cbus\|ioctrl\|oleddma\|pid\|remote\|servoctrl\|tool\)\|zombie-k/tinygo/sensor/" firmware
grep -R "zombie-k/tinygo/legacy" firmware pkg host
```

## 3. 当前架构与数据流

### 3.1 启动顺序

两车共同部分：

1. `init()`：`board.DisableJTAG()`（保留 SWD）、UART1 115200、LED 输出。
2. `main()`：等待 1s，LED 闪 6 次（约 600ms），打印启动日志。
3. `dwt.Enable()`；失败只打印，不阻塞（超声/PS2 时序会退化）。
4. `newHardware()`：电机 PWM/方向脚先 `Stop()`；循迹、编码器、超声、IR 上拉、PS2 对象、I2C1 400kHz、PCA9685（50Hz）、舵机回安全位、OLED 初始化。
5. `configurePS2()`：一次 `ConfigGamepad(false,false)`；失败不致命。
6. `control.NewState(cfg)`：默认模式、level 0、disarmed、遥测开启、PID 载入。
7. 创建 `protocol.Mailbox`、`comm.Handler`，启动唯一 UART RX goroutine。
8. 进入 10ms 主循环。

AkeMan 额外在第 5 步后执行 `calibrateMPU()`：先 `Update()` 探测健康；健康则提示并**阻塞 2s** 等车静止，再 `Calibrate()`；校准成功才锁存 `mpuCalibrated`。启动探测或校准失败后，本次上电不再信任 IMU（`IMUOK=false`），避障只用时间兜底。

### 3.2 单 10ms 主循环

实际顺序（两车一致，命令在控制之前应用）：

1. `ReadInputs(tick, nowMs)`：按周期采样 PS2/超声/循迹/IR/IMU/编码器，并保留上一次有效距离。
2. 主环从 mailbox `Pop` **最多 4 帧**，`comm.Handler.HandleBatch` 处理：修改 `control.State`、生成应答/动作、返回 `HostInput` 快照；`in.Host = batch.Host`。
3. `control.Update(&st, in, cfg, nowMs)`：`UpdateSafety` → PS2 按键/模式/level → 当前模式产出 `DriveFrame` → `ApplySafety`。
4. `hw.ApplyDrive(&st, frame)`：唯一电机驱动写入点，按 `PWML/PWMR` 写 TB6612，同时写安全/控制舵机帧；舵机另由构造与 `ApplyAction`（主机延迟动作）写。电机仅在 `Armed && !Failsafe` 时输出，否则 `Stop()`。两车随后都执行 batch 动作（AkeMan：Steering/Sonar/ResetYaw；Arcade：仅 SonarAngle），使主机定位覆盖本拍安全中位。主环在 `HandleBatch` 之前捕获 `prevArmed/prevMode`：本拍任一方向 arm/模式变化（含同拍 host `SetMode/SetReady`）整批动作跳过；含被接受的 Stop 时 stop-wins 丢弃整批全部动作（包括 Stop 之后帧追加的动作），重复 Stop/SELECT 也跳过动作批。AkeMan 缓存上次舵机脉宽/角度，未变化时跳过 I2C；Arcade 也缓存声呐角，并在 `!Armed 或 Link` 下保持主机 `SetServoAngle` 覆盖（模式切换/Stop/非 Link 重新 arm 时清除），Link 下 `updateLink` 返回 `SonarAngle=-1` 表示保持不动（disarm/failsafe 时安全帧仍写 90°）。
5. 主环写应答帧（唯一 UART 写者）。
6. AkeMan/Arcade 的慢路径 PS2 恢复：仅 disarmed 且本地无接收器时，最多 1 次/秒 `Reconfigure()`。
7. 每 100ms 发遥测 EVT（`st.TelemetryEnabled` 为 true 时），序号自增。
8. `ServiceDisplay`：每 250ms 重绘；最多每 50ms 启动一帧 `0x40+1024B` DMA；DMA 忙时丢帧。

两车主循环都用 `time.Sleep` 对齐固定 10ms 网格（不用 `time.Ticker`，避免 `chan time.Time` 把 zoneinfo/格式化运行时拉进 Flash）；落后超过一拍时跳到新网格，不补跑。Arcade 已与 AkeMan 一致，P2-16/OI-10 关闭。

### 3.3 并发与硬件所有权

- **唯一 RX goroutine**（`firmware/{akeman,arcade}/main.go`）：`uart.Buffered()` → `ReadByte` → `protocol.Decoder.Feed` → `mailbox.Push`。只解析字节，不碰硬件、不写 UART、不读写控制状态。
- **唯一 TX**：主循环；应答、遥测都由 `hardware.writeFrame` 写。
- **唯一 I2C 所有者**：主循环。OLED、PCA9685、MPU6050 的读写在 `ReadInputs`/`ApplyDrive`/`ApplyAction`/`ServiceDisplay` 中执行；OLED 整帧 DMA 在途时，其他 I2C 事务先查 `hw.i2cBusy()` 并跳过本拍。
- **Mailbox**：8 槽 SPSC 环，`head/tail` 原子计数；满时 `Push` 丢新帧并置 `overflow`，不阻塞 RX；`Pop` 空返回 false。
- **显示**：`fb.Buffer` 为纯显存；`Flush` 拷贝 `0x40+1024B` 到发送缓冲并启动 DMA1_Channel6 → I2C1_TX；`Busy()` 收尾发 STOP；DMA 不可用/超时回退阻塞（约 23ms）；连续失败 5 次关闭显示。

### 3.4 控制数据流

```
PS2 / IR / Line / Sonar / IMU / Encoder
              │
              ▼
        hw.ReadInputs ──────────────┐
                                    │
UART RX goroutine ──> Mailbox ──> comm.HandleBatch ──> HostInput / Replies / Actions
                                    │
                                    ▼
                         control.Update(st, in, cfg, nowMs)
                 ┌──────────────────┼──────────────────┐
                 ▼                  ▼                  ▼
          UpdateSafety       buttons/mode/level     mode frame
                 └──────────────────┼──────────────────┘
                                    ▼
                             ApplySafety (final gate)
                                    ▼
                       hw.ApplyDrive + deferred Actions
                                    ▼
                     motor / PCA9685 / (AkeMan) MPU reset
```

控制层无 `machine`、无 `time.Now`：时间由 `nowMs int64` 注入；所有状态通过 `State`/`Inputs`/`Config`/`DriveFrame` 传递。

### 3.5 周期表（与代码常量一致）

| 任务 | 周期 | 代码位置 |
|------|------|----------|
| 主循环 / 循迹 | 10ms | `firmware/app/akeman/main.go:68-128`、`firmware/app/arcade/main.go:62-116`；`ReadInputs` 每拍读 5 路 |
| PS2 快速读 | 50ms | `akeman/config.go:72`、`arcade/config.go:54`（`ps2ReadTicks`） |
| 超声采样 | 50ms | `sonarTriggerTicks`：先 `TryRead()` 上次结果，再 `Trigger()` |
| 前向 IR（仅 AkeMan） | 50ms | `irReadTicks`；低有效，软件取反 |
| MPU（仅 AkeMan） | 20ms | `mpuUpdateTicks` |
| 编码器 + 速度环 | 50ms | `encoderReadTicks`；首个增量丢弃；`EncValid` 提供新样本 |
| UART 命令 drain | 10ms，最多 4 帧 | `main.go` mailbox 循环 |
| PS2 重配置 | ≤1 次/秒，仅 disarmed 且本地缺失 | `servicePS2Recovery` |
| 遥测 | 100ms | `telemetryIntervalMs` |
| OLED 重绘 | 250ms | `drawIntervalMs` |
| OLED 整帧刷新 | 50ms 最小间隔 | `flushIntervalMs`；DMA 忙时丢帧 |
| MPU 启动校准 | 阻塞 2s | `mpuCalibrateDelayMs` |

## 4. P0 / P1 / P2 发现

状态图例：**已修复** = 当前生产路径已消除且有测试/代码证据；**主路径消除** = 旧实现仅在 `legacy/` 归档、不被生产导入；**保留/新增** = 当前仍存在或为新发现。

### 4.1 P0（安全/功能）

| ID | 现象（设计 §1.2） | 证据（基线/现存） | 现状与处理 |
|----|-------------------|-------------------|------------|
| P0-01 | PS2 失联后 Tracker/Auto 继续行驶；`handlePS2` 只停一次，`Ready` 仍 true | 迁移前 `akeman/mode_tracker.go:8-32`、`akeman/mode_auto.go:59-62`、`arcade/car.go:279-284`；现存备份 `legacy/akeman-bak/mode_tracker.go.pre-internal-rewrite-20261122:8-32`、`mode_auto.go.pre-internal-rewrite-20261122:59-62`；迁移前 Arcade 可由 `git show 0adf9c3^:firmware/app/arcade/car.go` 查看 | **已修复**：`control.UpdateSafety` 在连续 3 次 PS2 失败（约 150ms）后置 `FailsafePS2Lost` 并按 `StopOnLinkLoss` disarm（`firmware/control/safety.go:25-75`）；`Update` 每拍先跑安全状态机（`mode.go:28-31`）；执行器层再检查 `Armed && !Failsafe`（`akeman/io.go:385-392`、`arcade/io.go:266-272`）。测试：`TestPS2LossDisarms`、`TestUpdateSafetyPS2LossStopsTracker`、`TestUpdateAutoDisarmOnPS2Loss` |
| P0-02 | 避障坦克转向绕过安全门；`doTankTurn` 不检查 `Ready`，SELECT 后仍转到超时 | 迁移前 `akeman/mode_auto.go:182-195`、`legacy/akeman-bak/mode_auto.go.pre-internal-rewrite-20261122:182-195` | **已修复**：`UpdateAvoid` 在 `!Armed` 时立即 `ResetAvoid` 并输出 0（`firmware/control/avoid.go:67-75`）；坦克/弧线转向只填 `DriveFrame`（`avoid.go:298-317`），仍经过 `ApplySafety`（`safety.go:147-158`）与 `hw.ApplyDrive`。测试：`TestAvoidDisarmStopsTurn`、`TestUpdateSELECTStops` |
| P0-03 | Arcade UART RX goroutine 直接写 PCA9685；无仲裁；RX 在 `servoCtl` 初始化前启动可 nil panic | 迁移前 `arcade/car.go:122`（先启动 goroutine）、`:321-342`（RX goroutine 直接 `servoCtl.SetAngle`）；`git show 0adf9c3^:firmware/app/arcade/car.go` 同位置 | **已修复**：RX goroutine 只 `Decoder.Feed` + `mailbox.Push`（`firmware/app/arcade/main.go:122-138`）；命令在主环由 `comm.HandleBatch` 应用（`main.go:66-81`）；I2C 只在 `io.go` 主循环路径；硬件在 RX goroutine 启动前已构造（`main.go:46-53`） |
| P0-04 | OLED DMA 被 10ms 控制写频繁 Abort，整帧传不完；`displayPreempt`/`dmaActive` 无原子保护 | 迁移前 `pkg/i2cbus/bus.go`、`pkg/oled/*`（现归档于 `legacy/pkg/`，生产不导入）；设计 §1.2(4)、§9.1 | **重新设计**：生产 `driver/oled` 用水平寻址整帧 DMA（`0x40+1024B`、DMA1_Channel6/I2C1_TX），`Busy()` 轮询/超时 abort、阻塞回退；DMA 在途时其他 I2C 事务跳过。旧 `legacy/pkg/oleddma` / `i2cbus` 仍禁止导入。 |

### 4.2 P1（正确性/可靠性）

| ID | 现象（设计 §1.2） | 证据（基线/现存） | 现状与处理 |
|----|-------------------|-------------------|------------|
| P1-05 | `SensorHub` 中断回调比较的是 `sensor := s` 副本，`LastState` 永不更新，IR 掩码可能永久锁死 | `legacy/pkg/device/sensor_hub.go:60-79`：`sensor := s`（61 行初始化副本）、回调 `state == sensor.LastState`（76 行）但写 `s.LastState`（79 行） | **主路径消除**：生产不再使用 `SensorHub`，IR 改为 50ms 直接轮询低有效 GPIO（`firmware/app/akeman/io.go:124-125,236-241`）。旧包未修复，已整体归档到 `legacy/`；不把旧 bug 带入 internal。 |
| P1-06 | 循迹丢线方向反了：`lastError<0` 返回 `+300`、`>0` 返回 `-300`，向反方向打满 | `legacy/sensor/tracking/track.go:36-45`（旧包已归档，生产不导入） | **已修复**：`UpdateLine` 保持上次误差符号外推 ±300（`firmware/control/line.go:43-72`）；驱动只读原始电平（`firmware/driver/line/sensor.go:30-36`）。测试：`TestLostLineKeepsLastSign`、`TestUpdateLineTracksLostTimeAndRecovery` |
| P1-07 | L298N 把 `uint16(speed)==0xFFFF` 当哨兵，合法 `-1` 被静默忽略 | `legacy/sensor/motor/l298n.go:100-103`（旧包） | **已修复**：新 TB6612 驱动用 `Normalize/Direction/Duty`，无哨兵（`firmware/driver/motor/logic.go`、`tb6612.go`）；旧 L298N 已归档到 `legacy/firmware/driver/motor/`。测试 `TestDirectionTruthTable` 锁定 `-1` 为 1% 反转。 |
| P1-08 | 协议三端不一致：固件 22 字节 `0x55 0xAA`；旧 `host/pi4b` 8 字节 `ioctrl.Magic1` 帧；两车 RX 只处理舵机角；AkeMan 遥测被注释 | 旧 `legacy/pkg/ioctrl/defs.go:27-33`（`PacketLen=22`、`Magic0=0x55`、`Magic1=0xAA`）；旧 `host/pi4b/main.go:75-82` 8 字节包（`git show be4520e^:host/pi4b/main.go`）；设计 §1.2(8) | **已修复**：唯一 `pkg/protocol`（`AA 55` + VER + TYPE/DEV/CMD/SEQ/LEN + CRC8 + `0xED`，最大 42 字节）；`host/ioctl`、`host/pi4b`、`host/gamepad`、`host/gui/protocol.py` 全部改用；两车遥测默认 100ms 开启（`firmware/app/akeman/main.go:116-122`、`arcade/main.go:104-110`）。旧 `host/gui/simulator.py` 仍是历史 9 字节演示，已在 `host/README.md` 标注不兼容。 |
| P1-09 | Itoa 不支持负数；超声 `GetDistance` 未就绪返回 `-1` 覆盖上次有效值；MPU int32 偏航累加约 2147° 溢出且无健康标志 | 旧 `legacy/pkg/tool/tool.go`（现已委托 `textfmt`）；旧 `legacy/sensor/ultrasonic/*.go:51-68`；设计 §1.2(9) | **已修复**：`pkg/textfmt.Itoa` 支持负数/最小 int（`pkg/textfmt/textfmt.go`，`TestItoa`）；超声 `TryRead()` 单次消费（`driver/sonar/hcsr04.go:79-90`），硬件保存 `sonarMM/sonarMs` 并用 150ms 有效窗（`akeman/io.go:243-255`）；MPU 用 int64 累加（`driver/mpu6050/mpu6050.go:54-56,214`）并提供 `Healthy()`（`:242-245`）；AkeMan 用锁存校准标志决定 `IMUOK`（`akeman/io.go:169-196,257-265`）。 |
| P1-10 | 5 个 ticker + `select` 顺序随机；Arcade 阻塞 OLED 100ms 拖住 10ms 循迹 | 迁移前 `legacy/akeman-bak/main.go.pre-internal-rewrite-20261122:63-124`；设计 §1.2(10) | **已修复**：两车收敛到单 10ms 循环；控制先于显示；OLED 整帧 DMA 非阻塞、50ms 最小间隔、250ms 重绘。两车都用固定网格 `Sleep`，P2-16/OI-10 关闭。 |

### 4.3 P2（结构/资源）与重构后新发现

| ID | 现象 | 证据 | 现状/处理 |
|----|------|------|-----------|
| P2-11 | 两车重复实现模式切换、舵机换算、UART 解析；Arcade 曾是 370 行单文件 | 设计 §1.2(11)；历史 `git show 0adf9c3^:firmware/app/arcade/car.go` | **已收敛**：算法/安全/权限在 `firmware/control`；协议在 `pkg/protocol`；两车只保留 `main/config/hardware/ui`。**有意不合并**两车底盘算法。 |
| P2-12 | 两套显示、两套 PS2、motor 内 Controller 未接入 | 旧 `pkg/display`、`pkg/remote`、`sensor/motor` 已归档至 `legacy/`（与既有 `legacy/pkg/playstation` 同处）；生产只导入 internal | **主路径消除且已补齐**：两车只导入 `driver/oled`（DMA）、`driver/ps2`、`driver/motor`（TB6612）；编码器闭环在纯 `control.SpeedState` 实现，驱动不持 PID。旧包已归档。 |
| P2-13 | `ioctrl.Serialize()` 每次分配 22 字节；AkeMan UI 每 100ms 构造遥测又丢弃；`strconv`/`println` 占 Flash | 设计 §1.2(13)；旧 `legacy/pkg/ioctrl/proto.go:36-56` | **已修复**：`protocol.Encode` 写调用方固定数组、不分配（`pkg/protocol/frame.go:70-91`）；mailbox 固定 8 槽；遥测直接编码写 UART；生产固件不导入 `fmt`/`strconv`（host 工具允许），格式化用 `textfmt`。复审补充：`ui.Draw` 每行在 64B 栈缓冲中用 `append` + `textfmt.AppendItoa` 组装，经 `fb.ShowLineBytes` 写入（无 `Itoa` 字符串分配）；`TestAppendItoaDoesNotAllocate`、`TestShowLineBytesNoAlloc` 守护。 |
| P2-14 | `TurnPulseFromStick` 的 `+50_000ns` 偏置与 `MidPulseNs` 中心不一致：`turn=0` 输出 1.55ms，`stopDrive` 输出 1.5ms | 旧 `legacy/pkg/servoctrl/servo.go:75-84`；设计 §1.2(14) | **已修复**：`TurnPulseNs` 以 `MidPulseNs+TrimNs` 为锚点，两端固定到 `MinPulseNs`/`MaxPulseNs`（`firmware/control/actuator.go:73-94`）；`turn=0` 与停车使用同一中位 1.55ms（AkeMan trim=50µs）。测试：`TestTurnPulseNs`。 |
| P2-15 | 编码器 `Get()` 返回增量却被 UI 标成 Speed；`GetTotal()` 永远 0 | 旧 `legacy/pkg/encoder/hardware.go:100-109` | **已修复**：`Get()` 注释为 delta，`GetTotal()` 累加；两车每 **50ms** 把增量同时交给速度环并换算 counts/s（×20）饱和 int16；遥测读缓存，不重复 `Get()`。 |
| P2-16 | **已解决**：Arcade 原用 `time.NewTicker` + `range ticker.C`，把 zoneinfo/格式化运行时拉入 Flash（2026-11-22 复审逼近 63KB 上限，余量不足 100B） | `firmware/app/arcade/main.go`；AkeMan 同款 `Sleep` 网格 | **已修复（2026-11-23）**：Arcade 改为同款 `Sleep` 网格；当时终审 31,144B，能力迁移后当前 34,420B（余量 28,580B）；OI-10 关闭。 |
| P2-17 | **已解决**：Arcade 的 PS2 本地 presence 原在一次坏包后即置 false，AkeMan 连续 3 次才拆 | `arcade/io.go` 的 `ps2Present`/`ps2OK`/`ps2FailCount`；`servicePS2Recovery` | **已修复（2026-11-23）**：拆分握手/最近读取/失败计数，连续 3 次失败才拆本地 presence；OI-13 关闭。 |
| P2-18 | **迁移期状态（已解决）**：旧 `pkg/`、`sensor/` 曾在根目录，`gofmt -l` 报 `pkg/oled/abort_stm32f103.go` | `find pkg sensor`；`gofmt -l` 输出 | **已修复（Task 21）**：旧包整体迁入 `legacy/pkg`、`legacy/sensor` 并改 import；`gofmt -l firmware pkg host` 现无输出。 |
| P2-19 | **设计偏差**：设计 §8.6 的“单角扫描 >1s 强制下一角、整体 >10s 放弃回 Idle”未实现；当前靠固定 `ScanSettleMs=250ms` × 4 角 + turn 超时保证有界 | `firmware/control/avoid.go:104-135`（每角只有 settle 窗口）、`:273-293`（turn 超时） | **保留并记录**：当前 FSM 不会无限扫描（每角固定 250ms），但缺少设计中的硬超时兜底。开放问题 OI-11。 |
| P2-20 | **设计偏差（已补齐）**：设计 §11 提到速度 Controller/Spec；原实现只有 L298N 开环 | `firmware/driver/motor`、`firmware/control/speed.go` | **已实现**：TB6612 驱动 + 纯 `control.SpeedState`（50ms、前馈+增量 PID、斜率/死区/堵转）。PID 不放进驱动，避免硬件层持有控制状态。 |

## 5. 问题 → 修复映射

| 问题 | 当前修复位置 | 状态 |
|------|--------------|------|
| PS2 失联继续行驶 | `control/safety.go:25-75` + `control/mode.go:28-57` + `hw.ApplyDrive` 安全门 | 已修复，测试覆盖 |
| 避障坦克转向绕过安全门 | `control/avoid.go:67-75,142-154,298-317` + `ApplySafety` + `hw.ApplyDrive` | 已修复，测试覆盖 |
| Arcade UART 直接 I2C / nil panic | `pkg/protocol/mailbox` + `arcade/main.go:66-81,122-138`；RX 不碰硬件 | 已修复 |
| OLED DMA 饥饿/竞态 | `driver/oled` 整帧 DMA + Busy 超时 abort + 阻塞回退 + `hw.i2cBusy()` 互斥；禁止旧 `legacy/pkg/oleddma` | 重新设计，待实车 A1/A10 |
| IR 掩码锁死 | 生产改为 50ms 直接轮询；旧 `pkg/device` 不修，已归档 `legacy/` | 主路径消除 |
| 循迹丢线方向反向 | `control/line.go:43-72` 符号修正 + `TestLostLineKeepsLastSign` | 已修复 |
| L298N `-1` 哨兵 | TB6612 `Direction/Duty`；`-1`=1% 反转 | 已修复，测试覆盖 |
| 协议三端不一致 | `pkg/protocol` 单一实现；`host/ioctl`、`host/pi4b`、`host/gamepad`、`host/gui/protocol.py` 同步 | 已修复 |
| 负 Itoa 空白 | `pkg/textfmt/textfmt.go` + `TestItoa`；旧 `pkg/tool.Itoa` 委托 | 已修复 |
| 声呐 `-1` 覆盖 | `driver/sonar.TryRead()` + `sonarMM/sonarMs` + 150ms 有效窗 | 已修复 |
| 调度不确定 | 单 10ms 环；控制先于显示；OLED DMA 启动不阻塞（回退阻塞在控制后）；两车均 `Sleep` 网格 | 已修复（P2-16 关闭） |
| 中位 50µs 不一致 | `control.TurnPulseNs` + `ServoConfig.TrimNs`；stop/center 统一 | 已修复，测试覆盖 |
| MPU 溢出/无健康 | int64 累加 + `Healthy()` + 校准锁存 | 已修复 |
| 编码器“速度”语义 | `Get()` delta / `GetTotal()` 累计；50ms 样本供闭环/遥测共用 | 已修复 |
| 重复实现/死代码 | 算法收敛到 internal；旧包全部归档 `legacy/`；`firmware/compilecheck` 已删除 | 已完成 |
| 根目录混杂/实验目录 | 实验目录与旧 `pkg`/`sensor` 均迁 `legacy/` | 已完成 |

## 6. 有意不改变

- **不引入 RTOS、动态内存分配、文件系统、无线协议栈**；控制路径只用固定数组。
- **不更换 MCU**；SWD 必须保留。
- **编码器闭环速度 PID 已实现**（2026-11-23 能力迁移）：纯 `control.SpeedState`，50ms；驱动只负责计数。`MaxPulses`/PID 仍需实车标定。
- **不合并两车底盘算法**：AkeMan 为 Ackermann 内侧减速 + 转向舵机，Arcade 为差速混控；共享的是纯函数，不是驾驶策略。
- **不删除历史/实验内容**：旧 `pkg/*`、`sensor/*` 与实验目录已整体归档到 `legacy/` 保留参考；`firmware/compilecheck` 已删除，编译检查由两车构建替代。
- **不保证旧 `pkg/ioctrl` 协议兼容**：新协议替换固件/上位机通信；旧 22 字节协议只存在于旧代码与归档。
- **不声称参数已调好**：所有 PID、trim、YawSign、LineOrder、阈值均为默认值，未经实车验证。
- **不修旧包内部 bug**（如 `legacy/pkg/device` 副本 bug）：已不在生产路径，修复只会延长旧代码寿命；归档时保留原样并记录。
- **`host/gui/simulator.py` 不迁移**：它是旧 9 字节 PS2 演示，文档已标注“历史参考、不兼容新固件”。

## 7. 资源基线

2026-11-23 在本机用以下命令实测（TinyGo 0.44.0）：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman-doc.elf ./firmware/app/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade-doc.elf ./firmware/app/arcade
```

| 固件 | code | data | bss | Flash（code+data） | RAM（data+bss） | 设计基线（重写前） |
|------|-----:|-----:|----:|-------------------:|----------------:|-------------------:|
| AkeMan | 36,148 | 1,792 | 2,520 | **37,940** | **4,312** | 57,752 / 6,208 |
| Arcade | 32,628 | 1,792 | 2,520 | **34,420** | **4,312** | 58,200 / 8,920 |

预算：Flash ≤ 63,000、RAM ≤ 12KB（12,288 字节）。当前余量：

| 固件 | Flash 余量 | RAM 余量（bss） | 实际 RAM 估算 |
|------|-----------:|----------------:|--------------:|
| AkeMan | 25,060 | 7,972 | ≈6.4KB |
| Arcade | 28,580 | 7,972 | ≈6.4KB |

说明：

- 本表是 2026-11-23 合入 TB6612/编码器闭环/OLED DMA 后的实测；`-size short`
  的 RAM 不含 TinyGo 堆上的 OLED `Device`（约 2.1KB），实际 RAM 估算
  ≈6.4KB，仍低于 12,288B（`TestDeviceSizeBudget` 锁定结构上限）。
- 生产路径仍移除旧 `legacy/pkg/oleddma` / `i2cbus`、`strconv`/`println`，使用自定义
  5×7 字体与固定缓冲；新 OLED DMA 只依赖 `device/stm32` 寄存器。
- Arcade 使用与 AkeMan 相同的 `Sleep` 网格，移除 ticker/zoneinfo 运行时。
- 资源数字只代表编译产物，未包含实车 I2C/电源抖动、栈深度与中断嵌套。

## 8. 风险与验证边界

### 8.1 已完成的验证（电脑侧）

2026-11-23 实际执行（`scripts/test.sh` + 两车构建）：

```bash
go test -count=1 ./firmware/control ./firmware/comm \
        ./pkg/protocol ./pkg/textfmt \
        ./firmware/driver/motor ./firmware/driver/servo \
        ./firmware/driver/mpu6050 ./firmware/driver/ps2 \
        ./firmware/driver/sonar ./firmware/driver/line \
        ./firmware/driver/i2cbus ./host/internal/link
# 全部 ok（218 个 Test 函数；OLED/DWT/encoder 需 TinyGo，不在 host go test）

go build ./host/ioctl ./host/pi4b ./host/gamepad
# exit 0

python3 host/desktop/main.py --self-test
python3 host/bluetooth/btctl.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
python3 -m unittest discover -s host/gui -p 'test_*.py'
# 33 tests OK（desktop 6 + bluetooth 4 + gui 23）

gofmt -l firmware pkg host
# 无输出（旧包归档后已消除 旧 oleddma 包例外）
```

两车 `tinygo build` 均 exit 0，尺寸见 §7。

### 8.2 未验证（风险边界）

**没有任何实车验证。** 以下全部只通过编译、host 单元测试或静态审查：

- PS2 实际失联到停车的 150ms 时序、重新连接后的 START 行为；
- 舵机机械端点、中位 trim、声呐 0/90/180° 与车头方向；
- 循迹 `LineOrder`、PID 参数、丢线搜索方向；
- 避障 4 角扫描、IR 融合、45° 优先、Tank/Arc 转向、MPU `YawSign`；
- 超声 4m/无效回波、I2C 400kHz 线长稳定性、OLED 整帧 DMA 视觉/总线互斥；
- TB6612 20kHz/STBY、编码器方向、`MaxPulses`/闭环 PID、堵转锁存；
- 电机方向、电池压降与双电机+双舵机堵转；
- Link 主机驱动、`LinkTimeoutMs`（默认 500ms；≤0 仍 500ms）超时、蓝牙链路；
- 连续运行 10 分钟无复位/无 I2C 挂死。

### 8.3 风险表

| 风险 | 影响 | 当前缓解/待办 |
|------|------|----------------|
| 实车参数未调 | 控制效果差、转向/循迹方向可能相反 | 参数集中在 `config.go`；`LineOrder`/`YawSign`/`SteeringTrimNs` 可配；实车清单逐项记录，不声称已调好 |
| Arcade Flash 余量 | 已解决（2026-11-23） | Arcade 34,420B、余量 28,580B；AkeMan 37,940B、余量 25,060B；OI-10 关闭 |
| I2C 400kHz 线长/上拉不稳 | OLED/PCA/MPU 异常、显示卡顿 | OLED DMA 有超时 abort/阻塞回退，其他 I2C 事务先查 `Busy()`；显示失败 5 次自动关闭；必要时降到 100kHz（需实车） |
| PS2 150ms 判失联并 disarm | 操作不便；重新 START 才可行驶 | `StopOnLinkLoss` 可配；实车确认是否只停车保持 armed（OI-03） |
| 避障扫描约 1.1–1.2s（100ms 停车 + 4×260ms 扫描） | 快速障碍反应慢 | `ScanSettleMs` 可调；当前无 1s/10s 硬超时（OI-11）；后续可改连续扫描 |
| MPU 偏航符号/漂移 | 转向结束角度不准 | `YawSign` 标定；无 IMU/未校准只用时间兜底 |
| 旧包误用 | 误把 `legacy/` 当权威实现 | 旧包已全部归档 `legacy/` 且 CLAUDE.md/README 标注；生产 grep 为零 |
| 新协议与旧上位机不兼容 | 旧工具失效 | `host/ioctl`/`pi4b`/GUI 已同步；旧 `ioctrl` 只留归档 |
| Link 远程误驱动 | 安全风险 | 仅 Link + 显式 `SetReady(true)`；超过 `LinkTimeoutMs`（默认 500ms，≤0 仍 500ms）无驱动停车 disarm；进入 Link 只清 PS2Lost，`SetReady(true)` 清全部锁存；`Stop` 始终急停 |
| 无看门狗 | 主循环卡死无法自动复位 | 当前未实现；实车 10 分钟测试覆盖；是否加 IWDG 列入开放问题 |

## 9. 参考

- 设计：[`superpowers/specs/2026-11-22-stm32-cars-layered-rewrite-design.md`](superpowers/specs/2026-11-22-stm32-cars-layered-rewrite-design.md)
- 计划：[`superpowers/plans/2026-11-22-stm32-cars-layered-rewrite.md`](superpowers/plans/2026-11-22-stm32-cars-layered-rewrite.md)
- 历史分析（已归档）：`archive/stm32-project/01-architecture-analysis.md`、`04-line-by-line-review.md`、`09-akeman-feature-inventory.md`、`10-akeman-rewrite-design.md`
- 需求：[`requirements.md`](requirements.md)
