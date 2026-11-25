# TT 两轮小车固件设计

日期：2026-11-25  
状态：已批准（2026-11-25；引脚统一为 Tracking5=PC14）

## Intent

为新置办的两轮 TT 马达小车增加固件入口 `firmware/tt`。板级接线与 AkeMan PCB 相同；机械上是差速两轮、无编码器。控制核、驱动、协议复用现有包，不新造转向算法。

## Why

同仓已有 AkeMan（阿克曼 + 编码器闭环）与 Arcade（差速 + 编码器、无 IR/MPU）。TT 车的外设能力接近 AkeMan，底盘却是 Arcade 式差速且只能开环，需要独立入口，避免污染量产 AkeMan 配置。

## Goals

- 新增 `firmware/tt`：`main` / `config` / `io` / `ui` / `uart`，从 `firmware/akeman` 派生。
- 引脚复用统一 PCB 表（`board.Akeman`，`board.Arcade` 与其相同）；Tracking5=PC14；不新增 `board.Pins`。
- 日常转向用现有 `CHASSIS_ARCADE`（`ArcadeMix`）；避障原地转继续用现有 `TankMix`。
- 速度环默认开环：`Speed.Enabled = false`；不初始化编码器硬件（TIM2/TIM3 空闲）。
- 保留 Manual / Line / Auto / Link；`AllowAuto=true`、`HasIMU=true`（有 IR + MPU）。
- `HasSteeringServo=false`：无前轮转向舵机；PCA9685 仅驱动超声扫描舵机。
- 构建/烧录脚本能覆盖 `tt`（与 akeman/arcade 并列）。

## Non-goals

- 不新增 `ChassisKind`，不改 `ArcadeMix` / `TankMix` 语义。
- 不把 TT 做成 `akeman` 的 build tag 或第二套 config。
- 不从 `arcade` 派生（缺 IR/MPU/Auto 路径，改动量更大）。
- 不实现基于 TT 的编码器闭环或霍尔测速。
- 不改线上协议数值；不处理 `tinygo-claude`。

## Anti-goals

- 在仍挂着编码器闭环假定的 AkeMan 固件上“临时改 config”当 TT 用。
- 把 `Tank` 当成日常底盘混控种类。

## Constraints

- 与现有分层一致：入口薄壳 + `firmware/control` 纯逻辑 + `firmware/driver` + `firmware/comm`。
- TinyGo bluepill；Flash/RAM 预算沿用 `scripts/build-cars.sh`。
- 仅一种自研 PCB：`board.Akeman` 与 `board.Arcade` 完全一致，Tracking5=PC14（不再使用 PC1）。

## Approaches

| 方案 | 做法 | 取舍 |
|------|------|------|
| A. 新建 `firmware/tt`，从 akeman 派生（选定） | 同引脚、改 Chassis/开环/无转向舵机/跳过编码器 | 与双车惯例一致；烧录路径清晰 |
| B. akeman 内 build tag / 双 config | 少一个目录 | 量产与 TT 配置纠缠，脚本与 OLED 版本难分 |
| C. 从 arcade 改起并换 `board.Akeman` | 差速已对齐 | 要补 IR/MPU/Auto/舵机路径，总改动大于 A |

选定 **A**：同 PCB 时以 akeman 为壳、以 Arcade 混控与开环为差异，成本最低且边界清楚。

## Design

### 目录与包

- `firmware/tt/`：包名与目录一致的应用入口（与 akeman/arcade 相同风格）。
- `board.Akeman`：直接 `var pins = board.Akeman`。
- OLED / 启动日志标识为 `tt`，版本字符串可与 akeman 区分（例如 `tt-v1.0`）。

### Config 要点（相对 akeman）

- `Chassis: CHASSIS_ARCADE`
- `HasSteeringServo: false`（`TurnPulseNs` / 转向通道写入跳过）
- `HasIMU: true`，`AllowAuto: true`，`AllowLink: true`
- `Speed.Enabled: false`（开环直通 PWM；上位机仍可发 closedloop，但无编码器时无意义，默认关）
- 编码器相关标定可保留零值或占位，但 `io` 不构造 `encoder.HardwareEncoder`
- 超声舵机通道保持与 akeman 相同（PCA9685 ch1）；不使用转向通道 ch0

### io 差异

- 不调用 `encoder.NewHardwareEncoder`；`ReadInputs` 中编码器增量恒为 0。
- `ApplyDrive`：有转向舵机的分支按 `HasSteeringServo` / 现有 akeman 条件跳过；电机仍写 TB6612。
- 其余：PS2、line、sonar、MPU、IR、OLED、UART 编排与 akeman 同序。

### 脚本与文档

- `scripts/build-cars.sh`：增加 `tt` 构建产物。
- 新增或扩展 `scripts/flash-tt.sh`（或统一 `flash.sh ./firmware/tt` 已够则只改文档）。
- `docs/README.md` / 根 `README.md`：三车入口表增加 `firmware/tt` 一行。

### 验证

- `go test` 纯包（control/comm/protocol）不变绿即可（tt 无新纯逻辑则无新测）。
- `tinygo build -target=bluepill ./firmware/tt` 通过，尺寸在预算内。
- 实车冒烟：Manual 差速、Line、开环油门、Auto 触发扫描（有障碍时）、无编码器时不误报堵转。

## Builder calls

- 目录名：`tt`（已定）。
- 默认模式：与 akeman 一致上电 Manual（显式武装）；若实车更想默认 Line，可在实现时只改 `DefaultMode` 一处。
- 开环时堵转检测：依赖速度环闭环路径；`Enabled=false` 时不跑堵转锁存（以现有 `speed.go` 行为为准，不另开特例）。
