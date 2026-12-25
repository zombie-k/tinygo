# `firmware/control/` — 纯 Go 双车实时控制核心

## 1. 职责边界

- **负责**：双车全部 100 Hz 硬件无关控制算法与安全门控，包括安全状态机、运行模式仲裁、阿克曼/差速运动学、归一化千分比速度闭环、IMU 航向保持、100 Hz 本地闭环定角旋转（`TurnAngle`）与定距直行（`DriveDistance`）、自动避障 FSM、五路循迹 PID 与二维云台平滑限位。
- **不负责**：具体 STM32 寄存器/I2C/UART 读写（归 [firmware/driver](../driver/README.md) 与 [firmware/runtime](../runtime/README.md)）及协议字节编解码（归 [pkg/protocol](../../pkg/protocol/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `types.go` | 冷配置 `Config`（只读指针传入）与热状态 `State`（静态嵌入）定义及 `InitStateWithCaps` |
| `safety.go` | 唯一安全汇聚门控（`FAILSAFE > READY > DISARMED`）、500ms Offboard 死人开关、PS2 掉线锁存与 `ApplySafety` |
| `mode.go` | 顶层 100 Hz 入口 `UpdateWithCaps`，统筹 PS2 边沿按键、4 模式仲裁、前向防撞与速度环步进 |
| `kinematics.go` | `ArcadeMix` 差速混控、`AckermannMix`（满舵内轮保持 55%，`k=0.45` 几何下界）及舵机换算委托 |
| `speed.go` | 归一化千分比 `‰` 误差速度闭环（与 `MaxPulses` 解耦）、50ms 统一开/闭环斜坡、禁反接制动与方向敏感堵转 |
| `heading.go` | 通用 IMU 航向保持 PID（纯 `int32`、Measurement-D 阻尼、抗饱和，供避障巡航与 `DriveDistance` 共用） |
| `maneuver.go` | 100 Hz 本地闭环机动原语：`TurnLoopState`（梯形/PD 减速至 `±1.5°` + 100ms 短路制动确认）、`TurnAngle`（AkeMan 自动临时切差速回正前轮并退出恢复）与 `DriveDistance` |
| `avoid.go` | 8 相位非阻塞自动避障 FSM（4 扇区扫描、`max(ScanSettleMs, muteMs+3×SonarPeriod)` 采样窗、复用 `TurnLoopState`） |
| `line.go` / `pid.go` | 五路加权循迹 PID 与丢线搜索/停车策略 |
| `gimbal.go` | 二维云台斜坡平滑（`2°/10ms = 200°/s`）与机械软限位 |
| `manual.go` / `link.go` | RC 手柄手动驾驶与 Offboard 驾驶/机动/前向 30mm 迟滞防撞 |
| `*_test.go` | 运动学、速度环、航向环、定角/定距机动、避障与 `AllocsPerRun == 0` 零分配单测（12 组 `Test*`） |

## 3. 核心数据结构与符号约定

| 字段 / 变量 | 物理量纲与正负约定 | 唯一所有者 |
| :--- | :--- | :--- |
| `Inputs.YawCentiDeg` / `ManeuverReq.DeltaCentiDeg` | `0.01°`，**右手系 CCW 左转为正，CW 右转为负** | `runtime` 采样 / `comm` 解码 |
| `DriveFrame.Throttle` / `Turn` / `Left` / `Right` | `[-100, +100] %`；`Turn > 0` 为右转 CW（`L=t+u, R=t-u`） | `control.UpdateWithCaps` |
| `SpeedConfig.Kp/Ki/Kd` | 归一化千分比 `‰` 增益（`×1000`，`Kp=1000` 即 `1% PWM / 1% 速度误差`） | `Config.Speed` / `State.Speed` |
| `Inputs.NowMs` 及全部时间戳 | `uint32` 毫秒（覆盖 49.7 天，无符号减法回绕安全） | `runtime.TickGrid` |

## 4. 单拍控制流水线

```mermaid
flowchart LR
  In["*Inputs (10ms 快照)"] --> Safe["UpdateSafety (死人开关 / PS2 掉线)"]
  Safe --> Arb["模式仲裁 (RC / AutoLine / AutoAvoid / Offboard & Maneuver)"]
  Arb --> Mix["mixSteer (Ackermann k=0.45 / Arcade)"]
  Mix --> Spd["SpeedState.Update (50ms ‰ 闭环/斜坡/堵转)"]
  Spd --> Gate["ApplySafety (FAILSAFE ＞ READY ＞ DISARMED) → DriveFrame"]
```

## 5. 对外接口与关键不变量

- **编译期真 DCE**：核心入口 `UpdateWithCaps(st, in, cfg, caps, nowMs)` 接收编译期标量常量 `caps`，在 `arcade` 上由 LLVM 彻底折叠裁剪 `AckermannMix` 与前轮转向分支。
- **零堆分配与零 `int64`**：全程纯 `int32`/`uint32` 整数运算，测试强制断言 `AllocsPerRun == 0`。
- **任意退出无条件恢复策略**：`TurnAngle` 在完成、超时、急停、堵转、断连或切换模式时必调用 `restoreSteer` 还原 AkeMan 原策略。

## 6. 构建、测试与关联文档

```bash
go test -v -count=1 ./firmware/control
```

- 运动学、速度环、航向环、定角/定距与避障完整数学推导：[docs/control-theory.md](../../docs/control-theory.md)
- 双车标定值：[docs/hardware.md](../../docs/hardware.md)
