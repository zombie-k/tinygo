# STM32F103 双车固件需求规格

- 日期：2026-11-22（2026-11-23 补充驱动层重写、TB6612 与 OLED DMA）
- 状态：重构后实现基线（可作为后续重新设计/复刻的输入）
- 适用入口：`app/stm32/akeman`（阿克曼）、`app/stm32/arcade`（差速）
- 目标硬件：STM32F103C8T6（Blue Pill，72MHz，64KB Flash / 20KB RAM）
- 验证口径：编译与纯逻辑单元测试已执行；**实车行为全部待验证**，本文不声称已通过硬件验收。
- 已知限制与待实车验证清单：`docs/known-limitations.md`（权威）；本文第 12 节仅保留需求视角的开放问题。

本文档采用“需求 ID + 优先级 + 描述 + 验收标准”的表格结构。优先级定义：

- **P0**：安全、基本可驾驶性或构建可用性；不满足则版本不可交付。
- **P1**：主要功能正确性与可维护性；不满足需记录并限期修复。
- **P2**：一致性、可读性与体验优化。

---

## 1. 范围与术语

### 1.1 范围

本规格覆盖：

- 两台车的固件初始化、调度、手动/循迹/自动避障/Link 四种模式（Auto 仅 akeman）。
- PS2、UART、超声波、红外、MPU、编码器、OLED 的接口行为。
- 编码器闭环速度控制（默认开启，见第 13 节）。
- 固件与上位机之间的 v1 串口协议。
- 安全联锁、资源预算、测试与验收口径。

不在本规格范围：

- 机械结构、电路板布线、电池选型的具体设计。
- RTOS、动态内存分配、文件系统、无线协议栈。
- `test/`、`terminal/`、`stm32/`、`xiangqian5/`、`examples/` 等实验目录的维护；这些目录已整体归档到 `archive/`，不参与构建与测试。
- `host/pi4b`、`host/gamepad` 的迁移（已归档到 `archive/host/`，标记为遗留工具）。
- 旧驱动实现（`sensor/motor`、`sensor/tracking`、`sensor/ultrasonic`、`sensor/mpu6050`、`pkg/remote`、`pkg/display`）的维护；这些路径已归档到 `archive/`，活跃代码改用根目录 `drivers/*`（`drivers/motor`、`drivers/tracking`、`drivers/sonar`、`drivers/imu`、`drivers/gamepad`、`drivers/oled`）。

### 1.2 术语

| 术语 | 含义 |
|---|---|
| `level` | 速度档位，0–90（默认步进 10），只缩放一次 |
| `throttle` | 油门，-100（后退）..100（前进） |
| `turn` | 转向，-100（左）..100（右） |
| `ready` | 安全使能；false 时电机停止（akeman 前轮回中） |
| Manual | 手动模式，PS2 摇杆直接控制 |
| Tracker | 循迹模式，5 路循迹 + PID |
| Auto | 自动避障模式，仅 akeman |
| Link | 上位机模式，UART 下发油门/转向 |
| 弧线转向 | 前轮打角 + 差速前行（`TurnArc`） |
| 坦克转向 | 前轮打角 + 左右轮反向原地转（`TurnTank`） |
| 有效距离 | 最近 150ms 内由超声波产生的新样本；否则无效 |
| 速度环 | 50ms 周期的编码器闭环，目标为轮速百分比 -100..100 |
| 满速脉冲 | `MaxPulsesL/R`：轮速 100% 时一个 50ms 周期的编码器脉冲数 |
| 堵转锁定 | 连续多个周期 PWM 足够但无脉冲时，速度环锁定并置 `ready=false` |
| 大端序 | 多字节字段高字节在前 |

---

## 2. 参与者与用例

### 2.1 参与者

| 参与者 | 职责/关注点 |
|---|---|
| 操作员（operator） | 上电、PS2 配对、选择模式、调整 level、急停、观察 OLED |
| 主机（host，PC/树莓派） | 读取遥测、Link 模式控制、在线调 PID/舵机/level、故障诊断 |
| 开发者（developer） | 构建/烧录两车、运行纯逻辑测试、调参、执行实车清单 |

### 2.2 用例

| ID | 参与者 | 用例 | 关联需求 |
|---|---|---|---|
| UC-01 | 操作员 | 上电自检并确认 OLED/UART 状态 | BOOT-001..006、UI-001..003 |
| UC-02 | 操作员 | PS2 配对并手动驾驶 | MAN-001..006 |
| UC-03 | 操作员 | 调整速度档位并急停 | MAN-003、MAN-006、SAFE-001 |
| UC-04 | 操作员 | 进入循迹并观察丢线行为 | TRK-001..005 |
| UC-05 | 操作员 | 进入自动避障（akeman） | AUTO-001..010 |
| UC-06 | 主机 | 读取遥测与状态 | TELEM-001..004、IF-004 |
| UC-07 | 主机 | Link 模式远程驾驶 | LINK-001..004、IF-003 |
| UC-08 | 主机 | 在线调整 PID、level、舵机 | CFG-002、IF-003 |
| UC-09 | 开发者 | 构建、烧录、运行测试 | NFR-001..008、AC-001、AC-002、AC-013、AC-014 |
| UC-10 | 开发者 | 按实车清单验证控制效果 | AC-003..AC-016 |
| UC-11 | 主机/开发者 | 标定编码器闭环（方向、满速脉冲、PID） | FR-SPEED-001..008、IF-008..010、AC-015 |

---

## 3. 系统假设与约束

1. 两车各自独立编译、独立烧录，互不依赖构建标签或共享入口文件。
2. 控制参数集中在各车 `config.go`；引脚表以各车 `main.go` 为准。
3. `pkg/car`、`pkg/protocol` 与 `drivers/*` 的纯逻辑文件（无 `//go:build tinygo`）不导入 `machine`，可在电脑上测试。
4. 控制与协议路径使用定长缓冲，不依赖堆分配；显示/日志允许少量临时字符串。
5. 所有多字节协议字段使用大端序。
6. 未经过实车验证的参数不得标记为“已调好”。
7. 两车主循环均由 DWT 10ms 节拍驱动，并具备 DWT 失效保护。
8. 编码器闭环速度环默认开启；`MaxPulsesL/R` 等默认值只是估算，必须实车标定。
9. `archive/` 为独立 Go 模块，不参与当前固件构建与 `go test ./pkg/...`/`go test ./drivers/...`。
10. 驱动层统一放在仓库根目录 `drivers/`（不存在 `pkg/drivers`）；接口定义与纯逻辑可在主机测试，硬件实现用 `//go:build tinygo` 隔离。
11. 接口抽象允许使用，但会增加运行时元数据；每次改动必须报告 `-size short`，Flash 增长异常时优先检查接口/反射依赖链。

---

## 4. 硬件需求（HR）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| HR-001 | P0 | MCU 为 STM32F103C8T6，72MHz，64KB Flash / 20KB RAM | `tinygo build -target=bluepill` 成功；尺寸报告不超过芯片容量 |
| HR-002 | P0 | 电机驱动为 TB6612FNG 双 H 桥；TIM4 PWM 默认 20kHz；4 路方向引脚 | `drivers/motor/tb6612.go` 默认 `PeriodNs=50_000`（20kHz）；PB8/PB9 输出 PWM，PB15/PB14/PB13/PB12 输出方向 |
| HR-013 | P0 | TB6612 总使能 STBY 高有效；默认按硬件上拉（`HasSTBY=false`），可选 GPIO 控制 | STBY 接 GPIO 时 `config.go` 配置 `STBY` 且 `HasSTBY=true`；拉低 STBY 电机停转；默认配置下电机可正常输出 |
| HR-014 | P0 | TB6612 真值表：IN1=1/IN2=0 → 正转；0/1 → 反转；0/0 → 滑行；1/1 → 短路刹车 | `SetSpeed` 正向/反向/0 与 `Stop()`/`Brake()` 输出符合真值表；`-1` 输出反向 1% |
| HR-015 | P1 | OLED 使用 DMA1_Channel6（I2C1_TX）双缓冲刷新，不可用时回退阻塞 I2C | 每帧 `0x40 + 1024` 字节；`Flush()` 非阻塞；DMA 忙时丢帧；回退路径能正常显示 |
| HR-003 | P0 | PCA9685（I2C 0x40）输出 20ms 周期；前轮转向 1.166–1.833ms；超声波舵机 0.5–2.5ms | `config.go` 中 `Servo`/`TurnServo` 范围正确；示波器/舵机实测脉宽在范围内 |
| HR-004 | P0 | 超声波 HC-SR04，Trig/Echo 分线，DWT 计时 | Echo 中断能产生距离；10–4000mm 范围内读数合理 |
| HR-005 | P0 | 红外避障 2 路，上拉输入、低有效（仅 akeman） | 遮挡时 `SensorMask` 对应 bit0/bit1 置 1；移开后清零 |
| HR-006 | P0 | 循迹 5 路，上拉输入、低有效 | 压线时 `Reading.Mask` 对应 bit 置 1；`Compute` 权重为 200/100/0/-100/-200 |
| HR-007 | P0 | PS2 手柄软件 SPI：CLK/SEL/CMD/DAT | 上电握手成功；按键/摇杆读数稳定 |
| HR-008 | P1 | IMU 为 MPU6050（I2C 0x68），仅 akeman；垂直安装使用 Y 轴 | `Calibrate()` 后静止偏航漂移可接受；右转偏航符号与配置一致 |
| HR-009 | P1 | 显示为 SSD1306 128×64（I2C 0x3C），最多 8 行调试信息 | akeman 显示 8 行、arcade 显示 7 行；刷新周期 250ms |
| HR-010 | P0 | UART1 115200 8N1；可选 HC-05 蓝牙透传 | 串口终端可收到遥测帧与命令响应 |
| HR-011 | P0 | 编码器 TIM2/TIM3 硬件正交，用于闭环测速（每 50ms 读取一次） | 转动车轮时遥测 `SpeedL/SpeedR` 变化；闭环下轮速能跟随目标（实车标定后） |
| HR-012 | P0 | 供电 5V 电机/舵机、3.3V 逻辑，必须共地 | 上电无复位/舵机抖动；示波器确认地线连通 |

### 4.1 引脚表

| 功能 | akeman | arcade | 备注 |
|---|---|---|---|
| UART1 | PA9/PA10 | PA9/PA10 | 115200 |
| LED | `machine.LED`（PC13） | 同左 | 常亮=运行/失联，灭=PS2 已连接 |
| 电机 PWM | PB8/PB9（TIM4） | 同左 | TB6612，20kHz |
| 电机方向 | PB15/PB14/PB13/PB12 | 同左 | AIN1/AIN2/BIN1/BIN2 |
| 电机 STBY | 可选 GPIO | 同左 | 默认不占用（硬件拉高）；`HasSTBY=true` 时才配置 |
| 左编码器 | PA6/PA7（TIM3） | 同左 | 4 倍频，闭环测速 |
| 右编码器 | PA1/PA0（TIM2） | 同左 | 4 倍频，闭环测速 |
| 超声波 | Trig PB10 / Echo PB11 | 同左 | DWT 中断计时 |
| 红外 | PC15（左）/ PB1（右） | 无 | 上拉、低有效 |
| PS2 | CLK PA5 / SEL PA4 / CMD PA3 / DAT PA2 | 同左 | 软件 SPI |
| 循迹 1–4 | PA15/PB3/PB4/PB5 | 同左 | 上拉、低有效 |
| 循迹 5 | PC1 | PC14 | 两车不同 |
| I2C1 | PB6/PB7 | 同左 | 400kHz |
| OLED | 0x3C | 0x3C | SSD1306 |
| PCA9685 | 0x40 | 0x40 | 通道 0 转向、通道 1 超声波；arcade 仅通道 1 |
| MPU6050 | 0x68 | 无 | 垂直安装 Y 轴 |

> 引脚表最终以 `app/stm32/akeman/main.go` 与 `app/stm32/arcade/main.go` 为准；`docs/hardware.md` 提供接线与故障排查细节。

---

## 5. 功能需求（FR）

### 5.1 启动与自检（BOOT）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| BOOT-001 | P0 | 上电延时 1s 后初始化；LED 指示运行/连接状态；UART 输出启动/校准提示（akeman） | 上电 1s 后 OLED 显示初始化信息；akeman 串口出现 MPU 校准提示；LED 状态符合定义 |
| BOOT-002 | P0 | I2C 初始化前执行总线恢复：9 个时钟脉冲 + STOP | 代码路径先 `RecoverI2C` 再 `I2C.Configure`；总线被拉低时能恢复 |
| BOOT-003 | P0 | akeman 上电静止 2s 完成 MPU 陀螺零偏校准（256 次采样） | 串口提示后等待 2s；校准后静止偏航漂移小于实车约定阈值 |
| BOOT-004 | P0 | PS2 握手失败重试 6 次，每次间隔 500ms；失败后 OLED 提示 `No PS2`，系统继续运行 | 拔掉手柄上电，约 3s 后 OLED 出现提示，串口/遥测仍可用 |
| BOOT-005 | P0 | 上电默认 `ready=false`，电机不输出，akeman 前轮回中 | 上电后不按 START，车轮不转；遥测 `FlagReady=0` |
| BOOT-006 | P0 | akeman DWT 自检：`dwt.Enable()` 失败或连续 1000 次（约 1s）未得到 10ms tick 时进入失效保护最小循环 | 人为制造 DWT 失败/停摆，车辆停车回中，仅 Ping/Status/System.Stop/Chassis.Stop/SetTelemetry 可用；复位后恢复 |

> 当前未实现“6 次 LED 闪烁自检”；BOOT-001 以运行/连接指示为准，闪烁自检列为可选改进。

### 5.2 手动模式（MAN）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| MAN-001 | P0 | PS2 `L1` 进入 Manual；只有 PS2 读取成功时才响应按键 | 按 L1 后遥测 mode=0；拔掉手柄后按键无效 |
| MAN-002 | P0 | 右摇杆 Y 控制油门（前推为正），左摇杆 X 控制转向；死区 118–138 | 摇杆居中时油门/转向为 0；满推时接近 ±90 |
| MAN-003 | P0 | `level` 范围 0–90，步进 10；三角增加、叉减少、R1/R2 清零 | 连按三角到 90 后不再增加；R1 按住时 level=0 |
| MAN-004 | P0 | 油门 = `stickY × level / 100`；转向 = `stickX × SteeringGainPct / 100`；`level` 只缩放一次 | 单元测试 `TestManualOutput`；实车同 level 下车速明显高于旧版（行为变化需验证） |
| MAN-005 | P0 | akeman 前方任一红外触发时，前进油门上限 30；倒车不受限 | 遮挡红外时前进油门不超过 30；后退保持原值 |
| MAN-006 | P0 | `START` 切换 `ready`；`SELECT` 强制 `ready=false`、油门/转向清零并清理 Link 状态 | 按 START 在使能/停止间切换；SELECT 后车辆立即停 |

### 5.3 循迹模式（TRK）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| TRK-001 | P0 | PS2 `L2` 进入 Tracker；进入 Tracker（`SetMode(1)` / `L2`）时 PID 复位（akeman 同时复位避障） | 按 L2 后遥测 mode=1；积分/历史误差清零 |
| TRK-002 | P0 | 5 路误差权重 200/100/0/-100/-200；全部未触发时误差为 0 | 单元/实车检查：左压线为正误差，右压线为负误差，全白为 0 |
| TRK-003 | P0 | 转向 = `PID(0, err)/1000`，限幅 `clamp(level×2, 30, 100)` | 单元测试 `TestTrackerTurn`；实车不出现原地打转 |
| TRK-004 | P0 | 油门 = `level`；level 只缩放一次 | 单元测试 `TestTrackerOutput`；level 与车速单调对应 |
| TRK-005 | P1 | 丢线时误差为 0，车辆按 `level` 直行；“丢线停车”为可选改进，不纳入当前实现 | 全白时车辆直行；是否停车由后续需求决定 |

### 5.4 自动避障（AUTO，仅 akeman）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| AUTO-001 | P0 | PS2 `Square` 进入 Auto；arcade 的 `SetMode(2)` 返回 `ResultBadArg` | akeman 按 Square 后 mode=2；arcade 串口收到错误码 |
| AUTO-002 | P0 | 距离 < 350mm 或任一红外触发时进入避障；无效距离（-1）不触发 | 前方 30cm 纸板触发；移开探头/无回波时不误触发 |
| AUTO-003 | P0 | 连续 50ms Ping；扫描方向左 90/左 45/右 45/右 90（舵机 180/135/45/0）；每方向等待 300ms，测量超时 150ms | 实车扫描动作顺序正确；单方向最长约 450ms，四向不超过约 1.8s |
| AUTO-004 | P0 | 左侧红外触发时左 90/45 距离置 0；右侧红外触发时右 45/90 置 0 | 单侧遮挡时车辆不向该侧转 |
| AUTO-005 | P0 | 四向最大距离 < 350mm 时执行 180° 调头（默认向左） | 三面围堵时车辆调头 |
| AUTO-006 | P0 | 45° 与最优 90° 距离差 ≤100mm 时优先 45° | 单元测试 `TestChooseDirection`；实车避免过度转向 |
| AUTO-007 | P0 | 默认弧线转向：前轮打角 + 差速 + 偏航闭环；`TurnMode=Tank` 可切坦克式 | `TurnArc` 时前轮与车轮同时动作；切 Tank 后原地转 |
| AUTO-008 | P0 | 偏航容差 5°；超时兜底 45°=2.5s、90°=3s、180°=4s | 有 IMU 时到角即停；无 IMU/偏航无效时按时间停 |
| AUTO-009 | P0 | 转向完成后先停车 300ms（SettleAfterTurn），再以 level 直行 300ms（Cooldown），然后回 Idle | 状态序列符合；Cooldown 期间不重新检测障碍（已知行为） |
| AUTO-010 | P0 | 避障期间油门/转向完全由状态机决定，禁止手动叠加 | 手动摇杆输入不影响避障转向；遥测与 OLED 状态一致 |

### 5.5 Link 模式（LINK）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| LINK-001 | P0 | UART `System.SetMode(3)` 进入 Link，自动 `ready=true` | 发送命令后遥测 `FlagLink=1`、`FlagReady=1` |
| LINK-002 | P0 | Link 下 `Chassis.SetDrive` / `SetWheel` 生效；`ready=false` 时命令仍被接受并刷新 `lastLink`、保存下发值，但不产生运动；重新使能后仅当最后一次命令距使能不超过 500ms 时才继续执行，否则 Link 超时回 Manual 且不运动；PS2 模式键优先（L1/L2/Square 可切出） | `drive/wheel` 子命令能控制；`ready=false` 时返回 OK 但车轮不动；重新使能后仅当最后一次命令距使能不超过 500ms 时才继续受控，否则回 Manual 不运动；按 L1 立即回 Manual |
| LINK-003 | P0 | 仅在 `ready=true` 时评估：500ms 无新的 SetDrive/SetWheel 时自动停车、`ready=false` 并回 Manual；`ready=false`（如 Stop/SELECT 后）时该分支不执行，模式保持 Link；期间的 SetDrive/SetWheel 仍刷新 `lastLink` | `ready=true` 时停止发送 0.5s 后车辆停、遥测 mode=0、ready=0；Stop/SELECT 后则保持 mode=3、ready=0；重新使能后仅当最后一次命令距使能不超过 500ms 时车辆按该值运动，否则回 Manual 不运动 |
| LINK-004 | P0 | `SetMode(0/1/2)` 退出 Link，恢复 PS2；arcade 仅支持 0/1/3 | 主动切模式后 PS2 可再次控制 |

> 刷新 Link 超时的只有 `SetMode(3)`、`SetDrive`、`SetWheel`；Ping/Status 不续期。超时分支仅在 `ready=true` 时评估。`host/desktop` 的 UART 驾驶必须由用户显式“启用 UART 驾驶”（`SetMode(3)` + `SetReady(1)`），之后每 150ms 仅用 `SetDrive`/`SetWheel` 续期；收到 `ResultNotReady`、遥测离开 Link、断线或急停时停止续期并发 `Chassis.Stop`，不覆盖 PS2 接管。旧 `host/gui`（legacy）的行为为：`ui.py`、`pid.py` 仅在速度 0→非 0，或 PS2 接管（收到 `ResultNotReady`）后用户再次调速时发送一次 `SetMode(3)` 显式进入 Link；进入后每 200ms 只重发 `SetWheel` 保活，不再重发 `SetMode(3)`（后者会每 200ms 强制 `ready=true`，覆盖 PS2 的 L1/L2/Square/SELECT）。收到 `ResultNotReady` 后置 `link_engaged=False` 并停止保活驱动，PS2 保持控制；速度为 0 时停止保活，车辆约 500ms 后超时退出 Link；断开连接时取消定时链，重连时重置解析器并只调度一条保活链。旧 `host/gui/simulator.py` 连接时发送一次 `SetMode(3)`，之后每 50ms 发送 `SetDrive` 续期。

### 5.6 遥测与协议（TELEM）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| TELEM-001 | P0 | 默认每 100ms 发送 16 字节遥测事件帧；`SetTelemetry` 可设 10–1000ms（载荷毫秒，固件除以 10 后夹到 1–100） | 串口 monitor 默认约 10 帧/秒；设置 200ms 后约 5 帧/秒 |
| TELEM-002 | P0 | 遥测含模式、标志、油门、转向、距离、红外掩码、循迹掩码、偏航、左右轮速 | 字段与 8.5 节布局一致；OLED 与遥测数值一致；轮速来自 50ms 速度环缓存 |
| TELEM-003 | P0 | `System.Status` 响应 = 结果码 + 16 字节遥测 | `./ioctrl -p <port> status` 能打印完整遥测 |
| TELEM-004 | P0 | 所有多字节字段大端序；距离无效为 `0xFFFF` | 单元测试 `TestTelemetryGoldenFrame`；无回波时距离字段为 `0xFFFF` |
| TELEM-005 | P0 | 编码器只在 50ms 速度环中读取一次，遥测复用缓存值 | 代码审查：`sendTelemetry` 不调用 `enc.Get()`；`SpeedL/SpeedR` 与速度环 `Speeds()` 一致 |

### 5.7 显示（UI）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| UI-001 | P1 | OLED 每 250ms 整屏刷新，最多 8 行；每行按 21 个半角字符设计；刷新走双缓冲 + DMA（不可用时回退阻塞 I2C） | 刷新周期约 250ms；8 行内容稳定不闪烁；`Flush()` 启动 DMA 后立即返回，主控制路径无阻塞 |
| UI-002 | P1 | akeman 显示模式、连接、ready、距离、左右红外、油门、转向、偏航、level、循迹误差、避障状态、循迹电平、左右轮速 | 8 行字段齐全；负值能正确显示（Itoa 支持负数） |
| UI-003 | P1 | arcade 显示模式、连接、ready、距离、油门、转向、level、循迹误差、循迹电平 | 7 行字段齐全；无未使用行 |

> 极端数值（长布尔串、三位数距离等）可能超过 21 字符被 SSD1306 裁剪，见第 12 节已知限制。

### 5.8 安全联锁（SAFE）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| SAFE-001 | P0 | `ready=false` 时电机停止；akeman 前轮回中；arcade 无转向舵机 | 不按 START 时车轮不转；akeman 前轮在中位 |
| SAFE-002 | P0 | 手动/Link 失联立即停车；循迹/自动默认也停车（`StopOnLinkLoss=true`，可配）；手动模式始终停车；失联后 `SetReady(1)` 不得绕过停车 | 拔掉 PS2：Manual/Tracker/Auto 立即停；随后即使 `SetReady(1)`（遥测 `FlagReady=1`）也因 `DriveAllowed` 拒绝而不输出（Manual 需要连接；Tracker/Auto 在 `StopOnLinkLoss=true` 时需要连接）；Link 由 500ms 超时停 |
| SAFE-003 | P0 | 所有输出限幅 -100..100；舵机脉宽夹在目标通道配置范围内 | 单元测试 `TestClamp100`/`TestPulseToTick`；异常命令不能写出范围 |
| SAFE-004 | P0 | 协议未知模式返回 `ResultBadArg` 且模式保持不变；内部 `control(default)` 异常模式回退到 Manual 并停车（协议不可达，需注入/单测验证） | 发送 `SetMode(9)` 收到错误码且 mode 不变；内部 default 分支通过注入测试覆盖 |
| SAFE-005 | P0 | 协议 CRC/尾字节/长度错误时丢帧并重新同步 | 单元测试 `TestParserResync`、`TestParserBadCRC`、`TestParserBadTail`、`TestParserRejectsOversizeLenAndResyncs` |
| SAFE-006 | P0 | 控制与协议解析路径禁止堆分配 | 代码审查：`pkg/car`、`pkg/protocol`、UART 命令通道均为定长/值类型；无 `make`/`new` 在控制路径 |
| SAFE-007 | P0 | 避障状态机不可死锁；每个等待状态必须有超时并最终回 Idle | 单元测试 `TestAvoidMeasureTimeout`、`TestAvoidTurnTimeoutWithoutIMU`、`TestAvoidReset` |
| SAFE-008 | P0 | UART 设置舵机时通道必须 ≤15，否则返回 `ResultBadArg` | `servo/pulse/center` 子命令越界时收到错误码，不写 PCA9685 |

### 5.9 配置（CFG）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| CFG-001 | P1 | 控制参数集中在各自 `config.go`；引脚表集中在各自 `main.go` | 修改 level 上限、PID、舵机范围、速度环参数无需改逻辑文件 |
| CFG-002 | P1 | 协议可在线设置 mode、level、PID、速度 PID、闭环开关、满速脉冲、舵机角度/脉宽/回中 | `host/ioctrl` 对应子命令（含 `speedpid`/`closedloop`/`maxpulses`）均收到 `result=0` |
| CFG-003 | P1 | 配置变更必须记录到文档与验证清单 | 每次参数变更在 `docs/verification.md` 有日期、旧值/新值、验证结果；闭环参数另见 `docs/known-limitations.md` 第 3 节 |

---

## 6. 非功能需求（NFR）

| ID | 优先级 | 需求 | 验收标准 / 当前证据 |
|---|---|---|---|
| NFR-001 | P0 | akeman Flash ≤63,000 字节；arcade ≤62,000 字节 | 当前 43,580 / 37,212 字节（`-size short`，驱动层重写后） |
| NFR-002 | P0 | RAM ≤12,288 字节 | 当前 7,000 / 6,992 字节 |
| NFR-003 | P1 | 基础调度 10ms；控制 20ms；输入/声呐/速度环 50ms；遥测默认 100ms；OLED 250ms | 代码中 tick/分频与本节一致；速度环固定 50ms |
| NFR-004 | P1 | I2C 400kHz；实车不稳定可回退 100kHz 并将 OLED 调到 500ms；OLED 优先 DMA 刷新 | 两车 I2C 配置 400_000；DMA1_Channel6 可用时 `Flush` 非阻塞，不可用时回退阻塞发送 |
| NFR-005 | P0 | 纯逻辑包可在电脑上 `go test`，不依赖 `machine` | `go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link` 通过，共 73 项（drivers 17、car 31、protocol 17、pid 3、tool 2、link 3） |
| NFR-006 | P0 | 协议在噪声/截断/错误 CRC 下能重同步 | `pkg/protocol` 重同步测试通过 |
| NFR-007 | P0 | 两车可独立编译、独立烧录，互不依赖构建标签 | 两条 `tinygo build` 命令分别成功 |
| NFR-008 | P1 | 文档可让新开发者完成构建、烧录、调试与参数调整 | README、`docs/verification.md` 已具备；实现/协议/硬件/限制见 `docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/known-limitations.md` |

---

## 7. 接口需求（IF）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| IF-001 | P0 | 两车引脚表见 `docs/hardware.md`，当前以 `app/stm32/*/main.go` 为准 | 文档与代码一致；差异（循迹第 5 路、红外、MPU）明确标注 |
| IF-002 | P0 | UART 帧：`AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD CRC8 ED` | `pkg/protocol` 编解码与 golden 帧测试一致 |
| IF-003 | P0 | 命令表见 `docs/protocol.md`；`SetPulse` 参数单位为微秒（推荐 500–2500），固件乘 1000 后按目标通道配置范围夹紧 | CLI `pulse` 子命令范围 500–2500；越界/未知通道返回错误 |
| IF-004 | P0 | 遥测 16 字节布局见 `docs/protocol.md` 与 8.5 节 | Go/Python 解析一致；golden 帧通过 |
| IF-005 | P1 | 上位机 CLI 为 `host/ioctrl`，支持 ping/status/stop/mode/ready/level/drive/wheel/pid/speedpid/closedloop/maxpulses/servo/pulse/center/sonar/tracker/yaw/reset-yaw/monitor | 帮助信息完整；无串口时给出明确错误 |
| IF-006 | P1 | 上位机 GUI 为 `host/desktop`（Tkinter，依赖 Python 系统 `tkinter`、`pyserial`、`matplotlib`）；功能覆盖连接、驾驶、调参、舵机/传感器、监视日志与曲线；UART 驾驶须显式 Link + Ready 并 150ms 保活 | `python3 -m py_compile host/desktop/*.py`（legacy `host/gui/*.py` 一并检查）通过；`python3 host/desktop/main.py --self-test` PASS；`--list-ports` 可用；协议常量与 Go 一致 |
| IF-007 | P2 | 蓝牙 HC-05 115200、从机模式、配对码 1234 | 与 `utils/bluetooth/Configuration.md` 一致；`/dev/rfcomm0` 可收发 |
| IF-008 | P0 | `Chassis.SetSpeedPID(0x05)`：载荷 3×i16（Kp,Ki,Kd），非负原始系数 | 固件拒绝负值（`ResultBadArg`）；设置后速度环 PID 与积分状态复位 |
| IF-009 | P0 | `Chassis.SetClosedLoop(0x06)`：载荷 u8，0=开环、非 0=闭环 | 设置后速度环锁定/堵转计数清零；默认闭环 |
| IF-010 | P0 | `Chassis.SetMaxPulses(0x07)`：载荷 u16 左、u16 右（每 50ms 满速脉冲数） | 任一侧为 0 返回 `ResultBadArg`；设置后速度环状态复位 |
| IF-012 | P0 | 电机驱动接口 `drivers/motor.Driver`：`SetSpeed(left,right)`、`Stop()`（滑行）、`Brake()`（短路刹车）；TB6612 构造接受 PWM/方向/STBY/周期 | 两车以 `motor.Driver` 持有驱动；`Stop`/`Brake` 输出符合真值表；`NewTB6612` 初始化后立即 `Stop()` |
| IF-013 | P0 | OLED 接口 `drivers/oled.Screen`：`Clear`/`ClearLine`/`ShowText`/`ShowLine`/`Flush() bool`/`Display`/`Wait`/`Size`；`Flush` 非阻塞 | `Display` 等价 `Flush`；DMA 忙时 `Flush` 返回 false 并丢帧；`Wait` 阻塞到传输完成；`SetDMA(false)` 回退阻塞 I2C |

> `host/pi4b` 与 `host/gamepad` 仍基于旧 `pkg/ioctrl`（22 字节/8 字节帧），**与当前固件不兼容**，已归档到 `archive/host/`；新控制请使用 `host/ioctrl` 或 `host/desktop`。`host/gui` 为旧版 GUI（legacy），仅作参考并复用 `host/desktop/protocol.py`。

---

## 8. 状态机与数据字典

### 8.1 模式定义

| 值 | 模式 | 适用车型 | 进入后 ready | 说明 |
|---:|---|---|---|---|
| 0 | Manual | 两车 | 保持原值（上电为 false） | PS2 手动驾驶 |
| 1 | Tracker | 两车 | 保持原值 | 5 路循迹 PID |
| 2 | Auto | 仅 akeman | 保持原值 | 超声波 + 红外自动避障 |
| 3 | Link | 两车 | 强制 true | UART 远程控制 |

### 8.2 模式转换表

| 当前模式 | 触发 | 目标模式 | 条件 / 副作用 |
|---|---|---|---|
| 任意（上电） | 初始化完成 | Manual | `ready=false`，电机停，akeman 前轮回中 |
| Manual | PS2 L1 / `SetMode(0)` | Manual | 复位避障（akeman），无其他副作用 |
| Manual / Tracker / Auto | PS2 L2 / `SetMode(1)` | Tracker | `trackerPID.Reset()`；akeman 复位避障 |
| Manual / Tracker / Auto（akeman） | PS2 Square / `SetMode(2)` | Auto | 复位避障；arcade 返回 `ResultBadArg` |
| 任意 | `SetMode(3)` | Link | `ready=true`、`lastLink=now`、下发值清零 |
| Manual / Tracker / Auto | PS2 失联 | 不变 | 若 `StopOnLinkLoss` 或 Manual，则 `ready=false` |
| Link | `SetMode(0/1/2)` | 对应模式 | akeman 离开 Link 时 `clearLink()`；arcade 仅切换模式（`lastLink` 保留）；恢复 PS2 控制 |
| Link | 500ms 无 SetDrive/SetWheel（仅 `ready=true` 时评估） | Manual | `ready=false`、停车；akeman `clearLink()`，arcade 保留 `lastLink` |
| Link | PS2 L1/L2/Square | 对应模式 | PS2 模式键优先，退出 Link；两车直接改 `mode`，不调用 `clearLink()`，`lastLink` 保留（清除 `lastLink` 的路径为 SELECT、`Stop`、`SetMode` 退出 Link、`Reset`、Link 超时与 failSafe；其中 `SetMode`、`Reset`、Link 超时、failSafe 仅 akeman 清）；残留下发值在下次 `SetMode(3)` 时清零 |
| Link | PS2 SELECT / `System.Stop` / `Chassis.Stop` | Link（ready=false） | 清下发值与 `lastLink`；`control()` 因 `!ready` 提前返回，超时分支不执行：保持 Link（遥测 mode=3、FlagLink=1、FlagReady=0）。之后 START/SetReady 重新使能时：若无新 SetDrive/SetWheel，下一控制周期超时回 Manual；`ready=false` 期间的 SetDrive/SetWheel 会被接受并刷新 lastLink、保存下发值，但不产生运动；重新使能后，仅当最后一次命令距使能不超过 500ms 时才继续执行，否则 Link 超时回 Manual 且不运动；`SetMode(3)` 重新进入 Link |
| 任意 | `System.Reset` | Manual | `ready=false`、清下发值；akeman `clearLink()` 并复位避障；arcade 不清 `lastLink` |
| 任意 | 内部模式值非法 | Manual | `ready=false`，停车 |
| 任意（闭环启用） | 连续 `StallCycles+1` 个 50ms 周期 PWM ≥ `StallPWM` 且无脉冲 | 不变 | 速度环锁定、PWM 清零、`ready=false`、油门/转向清零；目标 0、关闭闭环或 `SetSpeedPID`/`SetMaxPulses` 清除锁定 |
| Auto | PS2 START 使能 | Auto | `avoider.Reset()`，从 Idle 重新开始 |
| Auto | PS2 Square | Auto | `avoider.Reset()`（重新触发扫描） |

### 8.3 模式输出表

| 模式 | throttle | turn | 备注 |
|---|---|---|---|
| Manual | `stickY × level / 100` | `stickX × SteeringGainPct / 100` | akeman 红外触发时前进油门 ≤30 |
| Tracker | `level` | `PID(0, err)/1000`，限幅 `clamp(level×2,30,100)` | 丢线 err=0，直行 |
| Auto | 状态机 `out.Throttle` | 状态机 `out.Turn`（Tank 时由 app 执行） | 仅 akeman |
| Link | `linkThrottle` 限幅 | `linkTurn` 限幅 | 仅 `ready=true` 时：500ms 无刷新回 Manual |
| 任意（ready=false） | 0 | 0 | akeman 前轮回中 |

### 8.4 避障状态表（akeman）

| 状态 | 动作 / 输出 | 转换条件 | 超时 / 兜底 |
|---|---|---|---|
| Idle | `throttle=level`，舵机 90° | `IRLeft/IRRight` 或 `0 ≤ dist < 350mm` → Stop | 无 |
| Stop | 油门/转向 0，舵机指向第一个扫描角 | 无条件 → ScanServo | 无 |
| ScanServo | 输出当前扫描角，记录 `scanSeq=SampleSeq` | 无条件 → Settle | 无 |
| Settle | 保持扫描角，等待舵机到位 | `NowMs-phaseMs ≥ 300ms` → Measure | 300ms |
| Measure | 等待 `SampleSeq` 变化且距离有效 | 得到样本 → 记录并进入下一 ScanServo 或 Decide | 150ms 无新样本按 999mm 处理 |
| Decide | 红外融合 + 选向，立即输出转向驱动 | 无条件 → Turn | 无 |
| Turn | 弧线：`ArcThrottle=60`、`turn=±100`；坦克：app 执行 | 偏航到角（±5°）或超时（45°=2.5s、90°=3s、180°=4s）→ SettleAfterTurn | 时长兜底 |
| SettleAfterTurn | 油门/转向 0，舵机 90° | 300ms → Cooldown | 300ms |
| Cooldown | `throttle=level`、`turn=0` | 300ms → Idle，`Done=true` | 300ms |
| 未知状态 | `Reset()` 回 Idle | 无条件 | 无 |

> 扫描顺序为左 90 / 左 45 / 右 45 / 右 90；舵机角度为 180 / 135 / 45 / 0。Cooldown 期间不再检测障碍，这是当前的固定行为。

### 8.5 遥测字段表（16 字节，大端）

| 偏移 | 长度 | 类型 | 字段 | 含义 / 无效值 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | mode | 0 Manual、1 Tracker、2 Auto、3 Link |
| 1 | 1 | u8 | flags | 见 8.6 |
| 2 | 1 | i8 | throttle | -100..100 |
| 3 | 1 | i8 | turn | -100..100 |
| 4 | 2 | u16 | distance_mm | 0xFFFF 表示无效/过期 |
| 6 | 2 | u16 | ir_mask | bit0 左、bit1 右；arcade 固定 0 |
| 8 | 2 | u16 | tracker_mask | bit0..bit4 对应 5 路循迹 |
| 10 | 2 | i16 | yaw_centi_deg | 0.01°；积分回绕；arcade 固定 0 |
| 12 | 2 | i16 | speed_l | 左轮 50ms 速度环缓存的实际脉冲数（已乘 `EncoderSignL`） |
| 14 | 2 | i16 | speed_r | 右轮 50ms 速度环缓存的实际脉冲数（已乘 `EncoderSignR`） |

### 8.6 标志位（flags）

| 位 | 名称 | 置位条件 |
|---:|---|---|
| 0 | Ready | `ready=true` |
| 1 | PS2 | 最近一次 PS2 读取成功 |
| 2 | Avoiding | akeman 处于 Auto 且避障状态 ≠ Idle；arcade 恒 0 |
| 3 | Obstacle | akeman：任一红外触发，或 `0 ≤ dist < Avoid.ThresholdMM`；arcade 恒 0（未注册 IR/未按距离置位） |
| 4 | IMU | akeman `mpu != nil`；arcade 恒 0 |
| 5 | LineActive | 循迹掩码非 0 |
| 6 | Link | 当前 mode=3 |
| 7 | Error | 协议保留；当前实现不置位 |

### 8.7 结果码（响应首字节）

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | OK | 成功 |
| 1 | BadFrame | 坏帧（解析层通常直接丢帧，不经响应） |
| 2 | BadCmd | 未知设备/命令 |
| 3 | BadArg | 参数缺失、越界或模式不支持 |
| 4 | Busy | 保留，当前未使用 |
| 5 | NotReady | 条件不满足（如非 Link 下 SetDrive、失效保护模式） |

### 8.8 协议命令表（v1）

所有响应第 1 字节为结果码；下表“响应”列省略结果码。

| DEV | CMD | 名称 | 请求载荷 | 响应 | 说明 |
|---|---|---|---|---|---|
| 0x00 System | 0x00 | Stop | 无 | 结果码 | `ready=false`、清 Link |
| 0x00 | 0x01 | Ping | 无 | 结果码 | 存活检查 |
| 0x00 | 0x02 | Status | 无 | 结果码 + 16B 遥测 | 同 TELEM-003 |
| 0x00 | 0x10 | SetMode | u8 mode | 结果码 | 0/1/2/3；arcade 的 2 返回 BadArg |
| 0x00 | 0x11 | SetTelemetry | u16 毫秒 | 结果码 | 有效 10–1000ms（div=ms/10 夹 1..100） |
| 0x00 | 0x12 | SetReady | u8 | 结果码 | 0=false，非 0=true |
| 0x00 | 0xFF | Reset | 无 | 结果码 | Manual + ready=false + 复位避障 |
| 0x01 Chassis | 0x00 | Stop | 无 | 结果码 | `ready=false`、清 Link |
| 0x01 | 0x01 | SetDrive | i8 throttle, i8 turn | 结果码 | 仅 Link 生效，否则 NotReady；`ready=false` 时接受并刷新 lastLink，但不运动 |
| 0x01 | 0x02 | SetWheel | i8 left, i8 right | 结果码 | 仅 Link；反解为油门/转向；`ready=false` 时同上 |
| 0x01 | 0x03 | SetPID | 3×i16（Kp,Ki,Kd） | 结果码 | 循迹 PID；设置后 `PID.Reset()` |
| 0x01 | 0x04 | SetLevel | u8 level | 结果码 | 夹到 0..MaxLevel |
| 0x01 | 0x05 | SetSpeedPID | 3×i16（Kp,Ki,Kd） | 结果码 | 速度环 PID；非负，负值 BadArg；设置后复位 |
| 0x01 | 0x06 | SetClosedLoop | u8 0/1 | 结果码 | 0=开环，非 0=闭环；默认闭环 |
| 0x01 | 0x07 | SetMaxPulses | u16 左, u16 右 | 结果码 | 每 50ms 满速脉冲数；0 返回 BadArg |
| 0x02 Steering | 0x01 | SetAngle | u8 ch, u8 angle | 结果码 | ch≤15；角度 0–180 |
| 0x02 | 0x02 | SetPulse | u8 ch, u16 微秒 | 结果码 | ch≤15；固件 ×1000 后按通道配置夹紧 |
| 0x02 | 0x03 | Center | u8 ch | 结果码 | 等价于 SetAngle(ch, 90) |
| 0x03 Sonar | 0x01 | Read | 无 | u16 毫米 / 0xFFFF | 最近有效距离 |
| 0x03 | 0x02 | SetServoAngle | u8 angle | 结果码 | 写超声波舵机（配置通道） |
| 0x04 Tracker | 0x01 | Read | 无 | i16 误差 + u16 掩码 | 最近一次控制周期结果 |
| 0x05 IMU | 0x01 | ReadYaw | 无 | i32 0.01° | 仅 akeman；arcade 返回 BadCmd |
| 0x05 | 0x02 | ResetYaw | 无 | 结果码 | 仅 akeman |
| 0x00 System（Type=EVT 0x03） | 0x20 | Telemetry | 16B 遥测 | — | 默认 100ms 主动上报 |
| 0x00 System（Type=EVT 0x03） | 0x21/0x22/0x23 | Obstacle/ModeChanged/Error | — | — | 已定义，当前未发送 |

> `SetPulse` 的推荐输入范围为 500–2500µs；转向通道（akeman 通道 0）实际会被 `TurnServo` 限制在 1.166–1.833ms，超声波通道限制在 0.5–2.5ms。协议层只校验通道号，不单独校验脉宽。

### 8.9 配置字段表

| 参数 | akeman 默认 | arcade 默认 | 单位 / 范围 | 说明 |
|---|---:|---:|---|---|
| `Servo.MinPulseNs/MaxPulseNs` | 500,000 / 2,500,000 | 同左 | ns | 超声波舵机 |
| `Servo.PeriodUs` | 20,000 | 20,000 | µs | 50Hz |
| `Servo.TickResolution` | 4096 | 4096 | tick | PCA9685 12 位 |
| `TurnServo` | 1,166,666 / 1,833,333 | 无 | ns | 前轮转向 |
| `TurnChannel` | 0 | 无 | 0–15 | 前轮舵机通道 |
| `UltrasonicChannel` | 1 | 1 | 0–15 | 超声波舵机通道 |
| `PeriodNs` | 20,000,000 | 20,000,000 | ns | PCA9685 周期 |
| `MaxLevel` | 90 | 90 | 0–100 | level 上限 |
| `LevelStep` | 10 | 10 | — | 三角/叉步进 |
| `SteeringGainPct` | 100 | 100 | 0–100 | 手动转向增益 |
| `ManualObstacleThrottleCap` | 30 | 30 | 0–100 | 前进油门上限（arcade 当前不启用红外） |
| `Tracker.MaxTurnMin/Max` | 30 / 100 | 同左 | -100..100 | 循迹限幅 |
| `Tracker.TurnPerLevel` | 2 | 2 | — | 限幅 = clamp(level×2, min, max) |
| `Tracker.PID.Kp/Ki/Kd` | 300 / 0 / 800 | 同左 | 放大 1000 倍 | `Compute/1000` 后使用 |
| `Tracker.PID.MaxIntegral` | 100000 | 100000 | — | 积分限幅 |
| `LinkTimeout` | 500ms | 500ms | ms | 无新控制命令判定 |
| `StopOnLinkLoss` | true | true | bool | PS2 失联停车策略 |
| `MPUYawAxis/Sign` | Y / +1 | 无 | 枚举 / ±1 | 垂直安装 |
| `Avoid.ThresholdMM` | 350 | 无 | mm | 触发/选向阈值 |
| `Avoid.ScanAngles` | {180,135,45,0} | 无 | 度 | 左90/左45/右45/右90 |
| `Avoid.SettleMs` | 300 | 无 | ms | 舵机到位等待 |
| `Avoid.MeasureTimeoutMs` | 150 | 无 | ms | 单方向测量超时 |
| `Avoid.Prefer45HysteresisMM` | 100 | 无 | mm | 45° 优先阈值 |
| `Avoid.ArcThrottle/TankSpeed` | 60 / 50 | 无 | 0–100 | 转向驱动量 |
| `Avoid.Turn45/90/180Ms` | 2500/3000/4000 | 无 | ms | 时间兜底 |
| `Avoid.YawToleranceCenti` | 500 | 无 | 0.01° | 5° 容差 |
| `Avoid.CooldownMs` | 300 | 无 | ms | 回 Idle 前直行时间 |
| `Avoid.SettleAfterTurnMs` | 300 | 无 | ms | 转向后停车时间 |
| `Avoid.UseYaw` | true | 无 | bool | 是否用偏航结束转向 |
| `Avoid.TurnMode` | TurnArc | 无 | 枚举 | Arc/Tank |
| `STBY` | `machine.Pin(0)` | `machine.Pin(0)` | GPIO | TB6612 待机引脚；`HasSTBY=false` 时不使用 |
| `HasSTBY` | false | false | bool | false=STBY 硬件拉高；true=由 `STBY` GPIO 控制 |
| `MotorPeriodNs` | 50,000 | 50,000 | ns | TB6612 PWM 周期，20kHz |
| `Speed.Enabled` | true | true | bool | 编码器闭环默认开启 |
| `Speed.MaxPulsesL/R` | 370 / 370 | 370 / 370 | 脉冲/50ms | 满速脉冲，必须实车标定 |
| `Speed.EncoderSignL/R` | 1 / 1 | 1 / 1 | ±1 | 编码器方向修正 |
| `Speed.MinPWM` | 5 | 5 | 0–100 | 电机死区补偿 |
| `Speed.Kp/Ki/Kd` | 500 / 800 / 0 | 同左 | 放大 1000 倍 | 增量式速度 PID |
| `Speed.SlewLimit` | 30 | 30 | 0–100 | 每 50ms PWM 最大变化量 |
| `Speed.StallPWM` | 60 | 60 | 0–100 | 堵转检测的 PWM 下限 |
| `Speed.StallCycles` | 20 | 20 | 周期 | 连续无脉冲周期数（约 1s） |
| `Speed.ControlPeriodMs` | 50 | 50 | ms | 速度环周期（固定） |

---

## 9. 现状基线 vs 目标差异

| 项目 | 重构前基线（`ab1ee67`） | 重构后目标/最终（含 2026-11-22 闭环/DWT/归档补充） | 影响 | 验证 |
|---|---|---|---|---|
| level 缩放 | 手动 `stickY×level/100` 后再在 `UpdateCarState` 乘 level；循迹/自动 `throttle=level` 后再乘 level，等效 `level²` | 模式层只缩放一次；底盘混控不再乘 level | 同 level 车速明显变快，低速档可用 | `TestManualOutput`/`TestTrackerOutput`；实车对比 |
| 转向增益 | 手动 `turn=stickX×level/100`，低速打不动方向 | `turn=stickX×SteeringGainPct/100`，默认 100 | 低速转向更灵敏；可下调增益 | `TestManualOutput`；实车手感 |
| 避障转向 | 编译期 `AvoidTurnUseTank=true`（坦克式） | 默认 `TurnMode=TurnArc`（弧线），Tank 可配 | 通过性/轨迹变化 | `TestAvoidScanAndArcTurn`/`TestAvoidTankMode`；实车 |
| 扫描等待 | `UltrasonicServoSettleMs=500ms`，预触发耦合 | `SettleMs=300ms`，连续 50ms Ping + `SampleSeq` | 单方向扫描更快、时序确定 | `TestAvoidScanAndArcTurn`；实车 |
| PS2 失联 | 手动/自动停车，循迹继续行驶 | 默认所有非 Link 模式停车；手动始终停车；Link 500ms 超时 | 安全性提升，循迹可能被短暂掉线打断 | 实车拔手柄测试 |
| ready 按键 | akeman START 切换；arcade START 只置 true、SELECT 置 false | 两车 START 切换、SELECT 强制停车 | 操作一致 | 实车按键测试 |
| 协议 | 固件 22B `0x55 0xAA` XOR；pi4b 8B；GUI 旧模拟器 AA55...CC；两车舵机载荷宽度不同 | v1 `AA 55 ... CRC8 ED`，最大 42B；主机工具同步 | 三端互通，解析可重同步 | 协议单测 + CLI/GUI |
| 调度 | 5 个 `time.Ticker`（100/50/50/10/100ms），OLED 100ms 全屏阻塞 | 两车均为单 10ms DWT 节拍 + 1ms 轮询 + 失效保护；OLED 250ms + 双缓冲 DMA（不可用回退阻塞） | 控制抖动降低；Flash 大降；`time.NewTicker` 已从两车移除 | 编译尺寸；实车长跑 |
| 编码器 | 仅遥测，遥测周期读取原始增量 | 50ms 闭环速度环：目标轮速 → 前馈 + 增量 PID → 限幅/斜率/死区 → TB6612；遥测读缓存；默认开启 | 轮速可跟随目标（待标定）；堵转保护 | `pkg/car` 速度环单测；HW-13..HW-16 |
| 代码归档 | 实验目录、旧上位机、旧二进制散落仓库 | 统一移入 `archive/`（保留原路径、独立 `archive/go.mod`、不参与构建） | 活跃树更清晰；`go test ./pkg/...` 不误入 | HW-17 |
| I2C/OLED | akeman 100kHz，100ms 刷新约 90ms 阻塞 | 400kHz，250ms 刷新 | 控制环更稳定 | 实车示波器/长跑 |
| 超声波 | 预触发 + `isTriggered` 跨环耦合；`dist=-1` 被当作障碍 | 50ms 连续触发；150ms 无新样本判无效；只在 `0≤dist<350` 触发 | 减少误触发 | 实车无回波/近障碍测试 |
| 上电安全 | arcade 默认 Tracker；两车 ready=false | 两车默认 Manual、ready=false | 上电不动作 | 实车上电 |
| 底盘驱动 | L298N `-1` 被哨兵忽略；PWM 100Hz | `drivers/motor` 接口 + TB6612（`-1` 输出反向 1%，PWM 20kHz，Stop/Brake 分离） | 极低速可控、可闻啸叫降低、接口可替换 | `TestNormalize`/`TestDuty`；HW-18/HW-19 |
| 驱动组织 | 驱动散落在 `sensor/*`、`pkg/remote`、`pkg/display` | 统一根目录 `drivers/{motor,tracking,sonar,imu,gamepad,oled}`，接口+纯逻辑+`//go:build tinygo` 实现；旧路径归档 | 可在主机测试、依赖清晰；Flash 需实测 | `go test ./drivers/...`（17 项）；AC-017 |
| 负值显示 | `tool.Itoa` 对负数返回空串 | 支持负数 | OLED 调试信息完整 | `TestItoa` |

---

## 10. 验收标准（AC）

| ID | 优先级 | 验收项 | 方法 | 通过条件 | 当前状态 |
|---|---|---|---|---|---|
| AC-001 | P0 | 两车独立编译与尺寸 | 两条 `tinygo build -target=bluepill -size short` | 编译成功；akeman ≤63,000B、arcade ≤62,000B | 已通过（驱动层重写后 43,580 / 37,212） |
| AC-002 | P0 | 电脑侧测试与格式 | `gofmt -l drivers pkg/car pkg/protocol pkg/pid pkg/tool app/stm32 host/link host/ioctrl`（`archive/` 不在范围）、`go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link`、`go build ./host/link`、`go build -o ./ioctrl ./host/ioctrl`、`python3 -m py_compile host/desktop/*.py host/gui/*.py`（`host/gui` 为 legacy）、`python3 host/desktop/main.py --self-test` | 变更目录无格式输出；测试 PASS；构建/语法检查/桌面协议自检通过 | 已通过（73 项；桌面 `--self-test` PASS；驱动层重写后复验） |
| AC-003 | P0 | 上电与自检 | 实车上电；观察 OLED、UART、LED；拔手柄上电 | 1s 后初始化；PS2 失败有提示；akeman 有 MPU 校准提示；LED 状态正确 | 实车待验证 |
| AC-004 | P0 | 手动模式 | 实车：摇杆、level、START/SELECT、红外（akeman） | 油门/转向方向正确；level 单次缩放；SELECT 立即停；红外限速 30 | 实车待验证 |
| AC-005 | P0 | 循迹模式 | 实车：直道、左右弯、全白丢线 | 不脱线；PID 限幅有效；丢线直行；切模式无积分残留 | 实车待验证 |
| AC-006 | P0 | 自动避障（akeman） | 实车：正前/左/右/双侧障碍、45°/90°/180° | 扫描顺序正确；选向合理；到角或超时停止；不进入不可达状态 | 实车待验证 |
| AC-007 | P0 | Link 模式 | `./ioctrl -p <port> mode 3`、`drive/wheel`；停止发送 | 车辆受控；500ms 后停车；L1 恢复 PS2 | 实车待验证 |
| AC-008 | P0 | 协议健壮性 | 单元测试 + CLI 端到端（有串口时） | 请求/响应/遥测互通；错误 CRC/尾字节后能重同步；越界参数被拒绝 | 单测已通过；端到端待执行 |
| AC-009 | P1 | 遥测一致性 | `./ioctrl -p <port> monitor` 与 OLED 对比 | 100ms 周期；字段一致；距离无效为 0xFFFF | 实车待验证 |
| AC-010 | P0 | 安全联锁 | 实车：不按 START、拔手柄、`SetMode(9)`、越界舵机命令 | 电机停/akeman 回中；失联停车；`SetMode(9)` 返回 BadArg 且模式不变；越界返回错误码 | 实车待验证 |
| AC-011 | P1 | OLED 显示 | 实车观察 4 分钟；对比 DMA 与阻塞模式 | 250ms 刷新；8/7 行字段完整；负值正常；无明显闪烁；DMA 忙时丢帧不撕裂 | 实车待验证 |
| AC-012 | P1 | 回归与记录 | 连续运行 10 分钟；检查复位/I2C 死锁/PS2 掉线；记录配置变更 | 无异常复位；控制可用；配置变更与结果写入 `docs/verification.md` | 实车待验证 |
| AC-013 | P0 | 驱动层重写后的两车构建与尺寸 | 两条 `tinygo build -target=bluepill -size short` | 编译成功；akeman Flash 43,580 / RAM 7,000；arcade Flash 37,212 / RAM 6,992；均在约束内 | 已通过（2026-11-23 实测） |
| AC-014 | P0 | 纯逻辑测试（含驱动层与速度环） | `go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link` | 73 项全部 PASS（drivers 17、pkg/car 31、pkg/protocol 17、pkg/pid 3、pkg/tool 2、host/link 3） | 已通过（2026-11-23） |
| AC-015 | P0 | 编码器闭环标定 | 架空车轮，开环确认方向，读 `SpeedL/SpeedR` 标定 `maxpulses`，再闭环调 `speedpid` | 两轮同向；20%/50%/80% 速度稳定无明显振荡；参数记录到 `docs/verification.md` | 实车待验证 |
| AC-016 | P0 | 闭环与归档实车/隔离验证 | 执行 `docs/known-limitations.md` 的 HW-01..HW-21（含堵转、低速、方向、TB6612、OLED DMA、归档隔离） | 全部记录结果；未通过项登记，不声称“已通过” | 待实车/编译已验证 |
| AC-017 | P0 | 驱动层纯逻辑测试 | `go test ./drivers/...` | 17 项 PASS（motor 2、tracking 2、sonar 3、imu 4、gamepad 4、oled 2）；纯逻辑文件不依赖 `machine` | 已通过（2026-11-23） |
| AC-018 | P0 | TB6612 STBY/刹车与 OLED DMA | 实车/示波器验证 STBY 拉低停转、Stop 滑行/Brake 刹车；OLED 对比 DMA 与阻塞 | STBY 行为正确；Stop/Brake 符合真值表；DMA 下 250ms 刷新稳定，阻塞回退可用 | 实车待验证 |

---

## 11. 追溯矩阵

### 11.1 功能需求追溯

| FR | 实现文件 / 函数 | 测试 | 验收 |
|---|---|---|---|
| BOOT-001 | `app/stm32/{akeman,arcade}/main.go:main/setup` | — | AC-003 |
| BOOT-002 | `drivers/oled/ssd1306.go:RecoverI2C`；两车 `setup` | — | AC-003 |
| BOOT-003 | `app/stm32/akeman/main.go:setup`；`drivers/imu/mpu6050.go:Calibrate` | `drivers/imu/yaw_test.go`（积分器） | AC-003、AC-006 |
| BOOT-004 | 两车 `initPS2` | — | AC-003 |
| BOOT-005 | 两车 `app` 零值；`control` | — | AC-010 |
| BOOT-006 | `app/stm32/akeman/main.go:main/failSafe/handleUARTFailSafe` | — | AC-010 |
| MAN-001 | 两车 `pollPS2` | — | AC-004 |
| MAN-002 | `drivers/gamepad/ps2.go:Stick`；`drivers/gamepad/decode.go:StickPercent`；`pollPS2` | `TestStickPercent`、`TestDecode` | AC-004 |
| MAN-003 | 两车 `pollPS2` | — | AC-004 |
| MAN-004 | `pkg/car/mode.go:ManualOutput` | `TestManualOutput` | AC-004 |
| MAN-005 | `pkg/car/mode.go:ManualOutput`；akeman `irState` | `TestManualOutput` | AC-004 |
| MAN-006 | 两车 `pollPS2` | — | AC-004、AC-010 |
| TRK-001 | 两车 `pollPS2`；`execute(SetMode)` | — | AC-005 |
| TRK-002 | `drivers/tracking/calc.go:Compute` | `TestCompute` | AC-005 |
| TRK-003 | `pkg/car/control.go:TrackerTurn` | `TestTrackerTurn` | AC-005 |
| TRK-004 | `pkg/car/mode.go:TrackerOutput` | `TestTrackerOutput` | AC-005 |
| TRK-005 | `drivers/tracking/calc.go:Compute`；`TrackerOutput` | `TestCompute` | AC-005 |
| AUTO-001 | 两车 `pollPS2`；`execute(SetMode)` | — | AC-006 |
| AUTO-002 | `pkg/car/avoid.go:Update(Idle)` | `TestAvoidIdleAndTrigger` | AC-006 |
| AUTO-003 | `pkg/car/avoid.go:ScanServo/Settle/Measure`；akeman 主循环 50ms | `TestAvoidScanAndArcTurn`、`TestAvoidMeasureTimeout` | AC-006 |
| AUTO-004 | `pkg/car/avoid.go:ChooseDirection` | `TestChooseDirection` | AC-006 |
| AUTO-005 | `pkg/car/avoid.go:ChooseDirection` | `TestChooseDirection` | AC-006 |
| AUTO-006 | `pkg/car/avoid.go:ChooseDirection` | `TestChooseDirection` | AC-006 |
| AUTO-007 | `pkg/car/avoid.go:turnCommand`；akeman `controlAuto/doTankTurn` | `TestAvoidScanAndArcTurn`、`TestAvoidTankMode` | AC-006 |
| AUTO-008 | `pkg/car/avoid.go:turnReached/turnDurationMs` | `TestAvoidTurnTimeoutWithoutIMU`、`TestAvoidScanAndArcTurn` | AC-006 |
| AUTO-009 | `pkg/car/avoid.go:SettleAfterTurn/Cooldown` | `TestAvoidScanAndArcTurn` | AC-006 |
| AUTO-010 | `pkg/car/avoid.go:Update`；akeman `controlAuto` | `TestAvoidScanAndArcTurn` | AC-006 |
| LINK-001 | 两车 `execute(CmdSystemSetMode)` | — | AC-007 |
| LINK-002 | 两车 `execute(SetDrive/SetWheel)`；`pkg/car/motion.go:WheelToArcade` | `TestWheelToArcade` | AC-007 |
| LINK-003 | 两车 `control`（Link 超时分支）；`pkg/car/control.go:LinkExpired` | `TestLinkExpired` | AC-007 |
| LINK-004 | 两车 `execute(SetMode)`；akeman `clearLink` | — | AC-007 |
| TELEM-001 | 两车 `sendTelemetry`；主循环 `telemetryDiv` | — | AC-009 |
| TELEM-002 | 两车 `currentTelemetry` | `TestTelemetryRoundTrip` | AC-009 |
| TELEM-003 | 两车 `execute(CmdSystemStatus)`；`host/ioctrl:printTelemetry` | — | AC-008、AC-009 |
| TELEM-004 | `pkg/protocol/protocol.go:Telemetry.Payload/ParseTelemetry` | `TestTelemetryGoldenFrame`、`TestTelemetryRoundTrip` | AC-008、AC-009 |
| UI-001 | 两车 `draw`；主循环 `tick%25` | — | AC-011 |
| UI-002 | `app/stm32/akeman/main.go:draw` | — | AC-011 |
| UI-003 | `app/stm32/arcade/main.go:draw` | — | AC-011 |
| SAFE-001 | 两车 `control(!ready)`；akeman `stop` | — | AC-010 |
| SAFE-002 | 两车 `pollPS2`；`control` 入口 `car.DriveAllowed`；`control` Link 超时 | `TestDriveAllowed`、`TestLinkExpired` | AC-007、AC-010 |
| SAFE-003 | `pkg/car/motion.go:Clamp100/PulseToTick`；`drivers/motor/logic.go:Normalize/Duty`（活跃电机路径） | `TestClamp100`、`TestPulseToTick`、`TestNormalize`、`TestDuty` | AC-010、AC-017 |
| SAFE-004 | 两车 `control(default)`（协议不可达，需注入测试）；`execute` 默认分支 | — | AC-010 |
| SAFE-005 | `pkg/protocol/protocol.go:Parser` | `TestParserResync`、`TestParserBadCRC`、`TestParserBadTail`、`TestParserRejectsOversizeLenAndResyncs` | AC-008 |
| SAFE-006 | `pkg/car/*`、`pkg/protocol/*`、两车 UART 通道与定长缓冲 | 代码审查；`go test` | AC-002 |
| SAFE-007 | `pkg/car/avoid.go:Update` | `TestAvoidMeasureTimeout`、`TestAvoidTurnTimeoutWithoutIMU`、`TestAvoidReset` | AC-006 |
| SAFE-008 | 两车 `execute` 舵机分支（`ch > 15`） | — | AC-008、AC-010 |
| CFG-001 | `app/stm32/*/config.go` | — | AC-002 |
| CFG-002 | 两车 `execute`；`host/ioctrl` | — | AC-007、AC-008、AC-014 |
| CFG-003 | `config.go`；`docs/verification.md` | — | AC-012、AC-015 |
| FR-SPEED-001 | 两车 `config.go:Speed.Enabled`；`defaultConfig` | `TestSpeedOpenLoopAndDeadzone` | AC-013、AC-015 |
| FR-SPEED-002 | `pkg/car/speed.go:SetTarget/step` | `TestSpeedTargetMappingAndSlew` | AC-014、AC-015 |
| FR-SPEED-003 | 两车 `main.go` 主循环 `tick%5` → `speedTick` | — | AC-015 |
| FR-SPEED-004 | `pkg/car/speed.go:step/applyDeadzone` | `TestSpeedPIDConverges`、`TestSpeedOpenLoopAndDeadzone` | AC-014、AC-015 |
| FR-SPEED-005 | `pkg/car/speed.go:Update`；两车 `speedTick` | `TestSpeedStallLockAndReset` | AC-015、AC-016 |
| FR-SPEED-006 | `pkg/car/speed.go:SetMaxPulses/SetEncoderSigns`；两车 `config.go` | `TestSpeedSetPIDAndMaxPulses`、`TestSpeedDirectionSign` | AC-015 |
| FR-SPEED-007 | 两车 `sendTelemetry`；`pkg/car/speed.go:Speeds` | `TestTelemetryRoundTrip` | AC-009、AC-014 |
| FR-SPEED-008 | 两车 `execute(CmdChassisSetSpeedPID/SetClosedLoop/SetMaxPulses)`；`host/ioctrl` | `TestSpeedSetPIDAndMaxPulses`、`TestSpeedDisableClearsLock` | AC-014、AC-015 |

### 11.2 非功能需求证据

| NFR | 证据 |
|---|---|
| NFR-001 | `docs/verification.md` 最终尺寸表；AC-001 |
| NFR-002 | 同上 RAM 列；AC-001 |
| NFR-003 | 两车主循环代码；AC-009、AC-011 |
| NFR-004 | 两车 `setup` 的 I2C 400kHz；AC-003、AC-011 |
| NFR-005 | `go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link`（73 项）；AC-002、AC-017 |
| NFR-006 | `pkg/protocol` 重同步测试；AC-008 |
| NFR-007 | 两条独立构建命令；AC-001 |
| NFR-008 | README 与 `docs/verification.md` 已有；实现/协议/硬件/限制见 `docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/known-limitations.md`；AC-002、AC-012 |

### 11.3 闭环命令追溯

| 命令 | 固件处理 | CLI | 协议文档 | 验收 |
|---|---|---|---|---|
| `Chassis.SetSpeedPID(0x05)` | 两车 `execute` → `SpeedController.SetPID`；负值 BadArg | `speedpid <kp> <ki> <kd>` | `docs/protocol.md` 5.20 | AC-014、AC-015 |
| `Chassis.SetClosedLoop(0x06)` | 两车 `execute` → `SpeedController.SetEnabled` | `closedloop <0\|1>` | `docs/protocol.md` 5.21 | AC-014、AC-015 |
| `Chassis.SetMaxPulses(0x07)` | 两车 `execute` → `SpeedController.SetMaxPulses`；0 BadArg | `maxpulses <left> <right>` | `docs/protocol.md` 5.22 | AC-014、AC-015 |

### 11.4 驱动层追溯

| 需求 | 实现 | 测试 | 验收 |
|---|---|---|---|
| HR-002/013/014、IF-012 | `drivers/motor/driver.go`、`logic.go`、`tb6612.go`；两车 `main.go:setup` 构造 TB6612 | `TestNormalize`、`TestDuty` | AC-001、AC-017、AC-018 |
| HR-006、TRK-002/005 | `drivers/tracking/{sensor,calc,digital}.go`；两车 `tracker` | `TestCompute`、`TestPinState` | AC-005、AC-017 |
| HR-004、AUTO-002 | `drivers/sonar/{sensor,distance,hcsr04}.go`；两车 `sonar` | `TestPulseNanosToMM`、`TestMedian3`、`TestValidMM` | AC-006、AC-017 |
| HR-008、AUTO-008 | `drivers/imu/{sensor,yaw,mpu6050}.go`；akeman `updateIMU` | `TestYawIntegrator`、`TestYawDeadzone`、`TestYawDtCap`、`TestYawReset` | AC-006、AC-017 |
| HR-007、MAN-002/006 | `drivers/gamepad/{gamepad,decode,ps2}.go`；两车 `pollPS2` | `TestDecode`、`TestDecodeInvalid`、`TestStickPercent`、`TestPressed` | AC-004、AC-017 |
| HR-015、UI-001、IF-013 | `drivers/oled/{screen,ssd1306,dma}.go`；两车 `draw` | `TestLineY`、`TestFit` | AC-011、AC-017、AC-018 |

---

## 12. 开放问题与已知限制

| ID | 问题/限制 | 影响 | 建议/后续 |
|---|---|---|---|
| Q-01 | arcade 无红外，MAN-005 的“障碍限速”仅在 akeman 生效 | 两车手动安全策略不对称 | 明确 arcade 是否需要加装红外，或在需求中限定 MAN-005 只适用于 akeman |
| Q-02 | 无独立看门狗；主循环若被 I2C/PS2 阻塞卡死，PWM 保持最后值 | 失控风险 | 启用 IWDG 或在长阻塞路径加超时复位 |
| Q-03 | 编码器闭环已实现并默认开启，但 `MaxPulsesL/R`/PID 只是估算，尚未实车标定；低速每周期脉冲少、分辨率有限 | 未标定前无法声称速度稳定；低速可能轻微顿挫 | 执行 `docs/known-limitations.md` 第 3 节标定流程（HW-13..HW-16） |
| Q-04 | `host/pi4b`、`host/gamepad` 仍用旧 `pkg/ioctrl`，与新固件不兼容 | 旧工具不可用 | 已归档到 `archive/host/`；迁移到 `pkg/protocol` 或明确弃用 |
| Q-05 | MPU 偏航存在积分漂移；构造函数不返回错误，运行时无法识别 MPU 缺失，`HasIMU` 实际恒为 true | 无 IMU 时可能按错误偏航结束转向 | 增加探测/健康标志；保留 `UseYaw=false` 的时间兜底 |
| Q-06 | I2C 400kHz 依赖线长与上拉；长线可能 NACK/死锁 | OLED/MPU/PCA9685 异常 | 实车不稳定时回退 100kHz 并降低 OLED 刷新到 500ms |
| Q-07 | **已解决**：两车均使用 DWT 10ms 节拍 + 1ms 轮询 + DWT 失效保护；`time.NewTicker` 已从 `app/stm32` 移除 | — | 保持两车调度实现一致，回归时检查 `grep time.NewTicker app/stm32` 为空 |
| Q-08 | OLED 部分行在极端数值下超过 21 个半角字符，被 SSD1306 裁剪 | 调试信息不完整 | 固定列宽或缩短字段名 |
| Q-09 | PS2 按键采用 50ms 轮询 + 边沿检测，极短点按可能漏检 | 操作手感 | 提高轮询频率或改用中断 |
| Q-10 | 配置只存在于 RAM，复位后恢复默认 | 调参结果不持久 | 可选 EEPROM/Flash 参数区，需评估写寿命 |
| Q-11 | 协议无重传/认证；8 位 seq 回绕；UART 命令队列满时丢弃新包 | 高噪声/高负载下命令丢失 | 主机侧重试；评估增加确认/重传 |
| Q-12 | 驱动层重写后 Flash 余量：akeman 19,420B（43,580 / 63,000）、arcade 24,788B（37,212 / 62,000） | 新功能仍有空间，但接口/反射依赖可能吞掉 Flash | 新功能先测 Flash/RAM；保持定长缓冲 |
| Q-13 | 避障 Cooldown 300ms 内不再检测障碍 | 转向后可能短暂盲行 | 将 Cooldown 做成可配，或在 Cooldown 恢复距离检测 |
| Q-14 | EVT Obstacle/ModeChanged/Error 已定义但未发送 | 主机只能轮询状态 | 后续按需实现主动事件 |
| Q-15 | `StopOnLinkLoss=true` 时手柄短暂掉线会中断循迹 | 循迹连续性 | 按场景选择策略；可增加去抖/重连窗口 |
| Q-16 | LED 6 次闪烁自检未实现 | 启动提示弱于需求原文 | 可选补自检，不影响控制 |
| Q-17 | **所有实车项（AC-003..AC-018 / HW-01..HW-21）尚未执行** | 控制效果、TB6612 STBY 与 OLED DMA 均未知 | 按 `docs/verification.md` 与 `docs/known-limitations.md` 清单逐项验证并记录 |
| Q-18 | 旧驱动已全部移入 `archive/`：`archive/sensor/motor/l298n.go`、`archive/sensor/tracking/track.go`、`archive/sensor/ultrasonic/hcsr04.go`、`archive/sensor/mpu6050/*`、`archive/pkg/remote/playstation.go`、`archive/pkg/display/oled.go`；混合包遗留文件此前已归档 | 已解决；活跃代码只导入 `drivers/*`，不再导入 `sensor/*`、`pkg/remote`、`pkg/display` | 见 `archive/README.md` 与 `docs/known-limitations.md` |
| Q-19 | TB6612 STBY 默认按硬件上拉；若模块 STBY 悬空/接 GPIO 而未配置，电机不转；20kHz 相比旧 100Hz 改变了电流纹波与可闻噪声 | 首次接线易误判为驱动故障 | 按 `docs/hardware.md` 4.1 检查 STBY；示波器确认 20kHz；见 HW-18/HW-19 |
| Q-20 | OLED DMA 刷新仅在主机/编译层验证，尚未实车长跑；DMA 忙时新帧被丢弃 | 极端情况下可能掉帧 | 可 `SetDMA(false)` 回退阻塞 I2C；见 HW-20 |

> 完整、可执行的限制与待实车清单以 `docs/known-limitations.md` 为准；本节仅保留需求层面的开放问题。

---

## 13. 编码器闭环补充需求

本节记录 2026-11-22 在重构基线上新增的编码器闭环速度控制需求。实现说明见 `docs/implementation.md` 第 3.5 节，协议见 `docs/protocol.md` 第 5.20–5.22 节，标定见 `docs/known-limitations.md` 第 3 节。

### 13.1 功能需求（FR-SPEED）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| FR-SPEED-001 | P0 | 速度环默认开启（`Speed.Enabled=true`）；可通过协议或 `config.go` 关闭 | 上电遥测 `SpeedL/SpeedR` 来自闭环；`closedloop 0` 后 PWM 直接跟随目标（开环 + 死区） |
| FR-SPEED-002 | P0 | 目标为轮速百分比 -100..100；映射到脉冲设定值 `target × MaxPulses / 100` | 单元测试 `TestSpeedTargetMappingAndSlew`；100% 目标对应 `MaxPulses` |
| FR-SPEED-003 | P0 | 速度环固定 50ms；20ms 控制周期只更新目标，TB6612 PWM 仅由速度环写出 | 主循环 `tick%5` 调用 `speedTick`；`control` 不直接写 TB6612 |
| FR-SPEED-004 | P0 | 输出 = 目标前馈 + 增量 PID；带斜率限制、电机死区和限幅 -100..100 | `SlewLimit=30`/周期；`MinPWM=5`；单元测试 `TestSpeedPIDConverges`、`TestSpeedOpenLoopAndDeadzone` |
| FR-SPEED-005 | P0 | 堵转保护：PWM ≥ `StallPWM` 且实际脉冲 < `MaxPulses/10` 连续超过 `StallCycles` 时锁定、PWM 清零、`ready=false` | 目标 0 / `Reset` / 关闭闭环 / 重设 PID 或满速脉冲可清除锁定；单元测试 `TestSpeedStallLockAndReset` |
| FR-SPEED-006 | P0 | `MaxPulsesL/R` 与 `EncoderSignL/R` 可配置；方向不一致时用符号修正 | `maxpulses` 命令可在线设置；单元测试 `TestSpeedDirectionSign`、`TestSpeedSetPIDAndMaxPulses` |
| FR-SPEED-007 | P0 | 编码器每 50ms 只读一次；遥测 `SpeedL/SpeedR` 使用速度环缓存，不在遥测中再读编码器 | 代码审查；`sendTelemetry` 仅调用 `speed.Speeds()` |
| FR-SPEED-008 | P0 | 协议支持在线设置速度 PID、闭环开关、满速脉冲 | `Chassis.SetSpeedPID(0x05)`、`SetClosedLoop(0x06)`、`SetMaxPulses(0x07)` 返回 OK；非法参数 BadArg |

### 13.2 接口补充（IF）

| ID | 优先级 | 需求 | 验收标准 |
|---|---|---|---|
| IF-008 | P0 | `Chassis.SetSpeedPID` 载荷 3×i16（Kp,Ki,Kd），非负 | 负值 `ResultBadArg`；设置后速度环 PID 复位 |
| IF-009 | P0 | `Chassis.SetClosedLoop` 载荷 1 字节，0=开环、非 0=闭环 | 设置后锁定/堵转计数清零；默认闭环 |
| IF-010 | P0 | `Chassis.SetMaxPulses` 载荷 u16 左、u16 右 | 0 返回 `ResultBadArg`；设置后速度环状态复位 |
| IF-011 | P1 | CLI 子命令 `speedpid <kp> <ki> <kd>`、`closedloop <0\|1>`、`maxpulses <left> <right>` | `host/ioctrl` 帮助与 `build()` 分支齐全；参数范围校验 |

### 13.3 验收标准补充（AC）

| ID | 优先级 | 验收项 | 方法 | 通过条件 | 当前状态 |
|---|---|---|---|---|---|
| AC-013 | P0 | 两车构建与尺寸（驱动层重写后） | `tinygo build -target=bluepill -size short` | akeman 43,580 / 7,000；arcade 37,212 / 6,992 | 已通过 |
| AC-014 | P0 | 纯逻辑测试（含驱动层与速度环） | `go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link` | 73 项 PASS（drivers 17、pkg/car 31） | 已通过 |
| AC-015 | P0 | 闭环标定（方向、满速脉冲、PID） | 架空车轮 + `closedloop 0` + `speedpid`/`maxpulses` | 两轮同向；20/50/80% 稳定；参数记录 | 实车待验证 |
| AC-016 | P0 | 硬件与归档验证 | 执行 HW-01..HW-21 | 全部有结果；未通过项登记 | 待实车/编译已验证 |

### 13.4 追溯

| FR | 实现 | 测试 | 验收 |
|---|---|---|---|
| FR-SPEED-001..008 | `pkg/car/speed.go`；两车 `main.go:speedTick`；两车 `config.go:Speed` | `pkg/car/speed_test.go`（7 项） | AC-013..AC-016 |

---

## 14. 变更控制

1. 需求 ID 一经发布保持稳定；废弃需求标记“已废弃”，不复用编号。
2. 修改 `config.go` 默认值必须在 `docs/verification.md` 记录日期、旧值/新值、验证结果（CFG-003）。
3. 修改 `pkg/protocol` 帧格式或命令表必须提升 `Version` 并同步 `host/link`、`host/ioctrl`、`host/desktop/protocol.py`（旧 `host/gui` 复用同一实现）。
4. 任何影响控制输出的改动必须先通过 AC-001、AC-002、AC-013、AC-014，再进入实车 AC-003..AC-012 与 AC-015、AC-016。
5. 未经实车验证的参数不得在文档或提交信息中表述为“已调好/已通过”。
6. 闭环相关参数（`MaxPulsesL/R`、`EncoderSign`、`speedpid`）变更后必须重新执行 HW-13..HW-16。
