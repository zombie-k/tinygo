# 06 — 从现有实现反推的需求规格（Requirements-from-Code）

> **用途：** 独立阅读后可重新设计需求并重写实现。  
> **来源：** 仅正式固件路径行为（含注释掉/未接线能力）。  
> **版本：** 2026-11-20（含 Arcade 启用转向舵机、AkeMan 避障拆分、双重 level 修复后的行为）。

---

## 1. 产品概述

系统包含两辆基于 **STM32F103C8T6 + PCB V2** 的差分驱动小车固件，使用 **TinyGo** 构建（target `bluepill`）。

| 产品名 | 入口 | 定位 |
|--------|------|------|
| **AkeMan** | `app/stm32/akeman` | 全功能：手动遥控、循迹、自动避障；姿态与轮速显示 |
| **Arcade** | `app/stm32/arcade` | 精简：手动遥控、循迹；默认循迹模式；UART 遥测开启 |

共享：电机驱动接口、超声波、PCA9685 双舵机、OLED、PS2、UART 协议栈、大部分引脚。

---

## 2. 硬件需求

### 2.1 MCU 与电源

- MCU：STM32F103C8T6，主频以 TinyGo bluepill 默认为准（通常 72MHz）。
- 调试：SWD 必须可用；固件启动时关闭 JTAG、保留 SWD。
- 用户 LED：板载 LED，启动闪烁 6 次；手柄连接时 LED Low。

### 2.2 执行器

| 执行器 | 接口 | 需求 |
|--------|------|------|
| 左右直流电机 | TIM4 PWM PB8/PB9 + 四方向脚 PB15..PB12 | 速度指令 -100..100；可停车 |
| 前轮转向舵机 | PCA9685 ch0 @ I2C 0x40 | 约 60°–120° 机械行程（脉宽 TurnMin–TurnMax） |
| 超声波云台舵机 | PCA9685 ch1 | 0°–180° 逻辑角（含机械偏置，见下） |

**电机驱动芯片：** 软件按「PWM + 双 IN 方向」模型（类型名 `L298N`）。若实物为 TB6612FNG，视为引脚兼容驱动，不改变控制语义。

**PWM 现状：** 配置 Period=10ms（100Hz）。需求重写时可规定目标频率（如 1–20kHz）并验收噪声/发热。

### 2.3 传感器

| 传感器 | AkeMan | Arcade | 行为需求 |
|--------|--------|--------|----------|
| HC-SR04 PB10/11 | 必需 | 必需 | mm 级距离；无新数据返回无效；依赖 DWT |
| IR 避障×2 PC15/PB1 | 已启用 | 代码存在但注册注释 | Active Low；进入数字掩码 bit0/bit1 |
| 5 路循迹 | 必需；T5=PC1 | 必需；T5=PC14 | Active Low；中心权重误差 |
| MPU6050 I2C 0x68 | 必需 | 不需要 | 垂直安装偏航积分；开机静止校准 |
| 正交编码器 L:TIM3 PA6/7 R:TIM2 PA1/0 | 已接显示 | 引脚定义未用 | AkeMan 仅显示脉冲差，不闭环 |

### 2.4 人机与通信

- PS2 手柄：CLK/SEL/CMD/DAT = PA5/PA4/PA3/PA2；需模拟摇杆模式。
- OLED 128×64 I2C 0x3C：显示模式、连接、距离、油门、转向、level、循迹等。
- UART1 115200：日志；Arcade 周期遥测 TX；双向协议帧可设舵机角。

### 2.5 舵机机械约定

- 转向中位约 1.5ms；逻辑 stick∈[-100,100] 映射到全行程后 **钳位到 TurnMin/Max**。
- AkeMan 转向额外 **+50µs** 偏置（机械中位校准）。
- 超声波舵机逻辑角相对安装偏置 **+90°**（`UltrasonicAngleShift`）：  
  正前=90°；扫描角为 180/135/45/0（对应左90/左45/右45/右90 相对车头）。

---

## 3. 功能需求

### 3.1 系统状态：`ready` / `level` / `operateMode`

| 状态 | 范围 | 含义 |
|------|------|------|
| `ready` | bool | false：强制电机停、不输出有效驱动（AkeMan 仍可能写舵机中位逻辑） |
| `level` | 0..90，步进 10 | 全局速度档；R1/R2 立刻清 0；△+10 / ×-10 |
| `operateMode` | Manual=0, Tracker=1, Auto=2, Config=3 | Config **未实现** |

**默认：** AkeMan=`Manual`；Arcade=`Tracker`。

### 3.2 模式切换（手柄）

| 按键 | AkeMan | Arcade |
|------|--------|--------|
| L1 | Manual | Manual |
| L2 | Tracker | Tracker |
| SQUARE | Auto | （无） |
| START | **切换** ready | ready=true |
| SELECT | （注释掉：曾 ready=false） | ready=false |
| △ / × | level±10 | 同 |
| R1/R2 | level=0 | 同 |

**断连：** `ReadGamepad` 失败 → `conn=0`，`UpdateCarState(0, 中位/0)`。

### 3.3 ModeManual

**公共：**

- 右摇杆 Y（取反）→ 油门；左摇杆 X → 转向。  
- `throttle = stickY * level / 100`；`turn = stickX * level / 100`。  
- 仅当 `conn==1` 且模式为 Manual 时更新（AkeMan）；Arcade 同。

**AkeMan 附加：**

- 左摇杆 Y → 超声波舵机姿态（全行程）。  
- 若 IR 左或右触发且 `throttle>30`，则 `throttle=30`（限速不刹停）。

**Arcade 附加：** 无超声波摇杆控制；无 IR 限速（IR 未注册）。

### 3.4 ModeTracker

- 周期：10ms。  
- `err = Tracker.GetErrors()`；`raw = PID.Compute(0, err)`；`turn = raw/1000`。  
- `throttle = level`。  
- `maxTurn = clamp(level*2, 30, 100)`；限制 `|turn|≤maxTurn`。  
- PID：AkeMan Kp=300 Ki=0 Kd=800 maxI=100000；Arcade Kp=300 Ki=0 Kd=0 maxI=100000。  
- **丢线（全传感器未触发）：** 误差=0（不记忆上一方向）——隐含需求：丢线直行。

### 3.5 ModeAuto（仅 AkeMan）

**进入条件：** 模式 Auto 且手柄连接。断连则 FSM 复位 `avoidNone`。

**巡航（avoidNone）：**

- 超声波舵机回正前（逻辑 90°）。  
- `throttle=level`，转向中立前进。  
- 触发避障：`(有效距离 dist≥0 且 dist < 350mm) OR IR左 OR IR右`。

**避障 FSM：**

1. 停车。  
2. 依次指向 4 向，每向等待 **500ms** 舵机到位后采样距离；无效距记为 999mm。  
3. 若 IR 左：左两向距离置 0；IR 右：右两向置 0。  
4. 选距离最大方向；若最大仍 `<350mm` → 180° 调头（默认左转）。  
5. 否则按索引：0/1 左转 90°/45°；2/3 右转 45°/90°。  
6. 转向实现：  
   - **坦克（默认 `AvoidTurnUseTank=true`）：** 舵机打满对应侧 + 左右轮对转，速度 50%。  
   - **弧线（可选）：** 油门 90% + 转向 ±100。  
7. 结束条件：时间（45°→2500ms，90°→3000ms，180°→4000ms）**或**（若 `UseYawToEndAvoidTurn`）偏航变化达 ±45°/±90°/±180°（centideg）。  
8. 超声波舵机回正，回到巡航。

**编译期开关需求：** `AvoidTurnUseTank`、`UseYawToEndAvoidTurn` 可改后重编译对比。

### 3.6 底盘输出语义

**AkeMan：** 转向舵机 + 内侧轮减速差速（见实现说明）；**不再**对 throttle 二次乘 level。

**Arcade：** 转向舵机（已启用，无 +50µs）+ `SetArcadeDrive(throttle, turn)`。

### 3.7 显示需求（OLED）

两车均约 100ms 刷新整屏。显示字段包括：车名/模式、conn、ready、dist、IR 位、throttle、turn、level、循迹脚状态、PID 误差；AkeMan 另有 yaw、左右编码器速度。

### 3.8 UART 协议需求

**帧：** 22 字节；`55` + magic + type + cmd + 16B payload + XOR(type..payload) + `ED`。

**设备类型：** System/Servo/Motor/Ultrasonic/LED/Telemetry 等枚举已定义；固件 RX **当前仅实现 Servo SetAngle**。

**遥测 Payload：** 4×uint16 测距槽 + uint32 sensor mask + uint32 reserved。

| 车 | 遥测 TX |
|----|---------|
| Arcade | 每 100ms 发送 |
| AkeMan | **禁止默认发送**（构造包但不写 UART） |

**隐含：** Motor/Ultrasonic 等命令枚举存在但固件未处理——重写时可列为扩展或删除。

### 3.9 启动与失败行为

| 场景 | 行为 |
|------|------|
| DWT 失败 | 超声波不可用（距恒无效）；PS2 时序可能异常 |
| MPU 校准 | 阻塞等待；无显式失败中止 |
| 手柄未找到 | 打印后继续；conn 保持 0，车不驱动 |
| I2C 从机失败 | 无统一错误处理；可能空白屏/舵机不动 |
| ready=false | 电机输出 0 |
| 手柄断连 | 立即停车指令 |

---

## 4. 非功能需求

| 类别 | 现状反推 |
|------|----------|
| 实时性 | 主循环事件驱动；避障步长 50ms；循迹 10ms |
| 并发 | 1 个 goroutine 收 UART；其余单线程 select |
| 内存 | 避免热路径堆分配（遥测 Serialize 仍 `make`） |
| 可调试性 | UART 文本日志；MPU 周期性 println |
| 安全 | ready 联锁；断连停车；无看门狗需求体现 |
| 可移植 | 引脚集中 `pkg/board`；舵机公式 `pkg/servoctrl` |

---

## 5. 配置常量清单（可调参数）

| 常量 | 值 | 作用 |
|------|-----|------|
| TelemetryInterval | 100ms | UI/遥测 |
| PS2Interval | 50ms | 手柄 |
| AvoidLoopInterval | 50ms | 避障 |
| ObstacleDistThresholdMM | 350 | 触发/选向阈值 |
| UltrasonicServoSettleMs | 500 | 扫描等待 |
| ArcTurn* / TankTurnSpeedPct | 见 avoid.go | 转向时长与速度 |
| TurnMin/MaxPulseNs | 1.167–1.833ms | 转向机械限 |
| Min/Mid/MaxPulseNs | 0.5/1.5/2.5ms | 通用舵机 |
| PeriodNs | 20ms | PCA9685 |
| Tracker PID | 见上 | |
| GetStick 死区 | 118–138 | 摇杆 |

---

## 6. 两车差异矩阵

| 项 | AkeMan | Arcade |
|----|--------|--------|
| tracking5 | PC1 | PC14 |
| I2C 速率 | 100kHz | 400kHz |
| RecoverI2C | 否 | 是 |
| MPU | 是 | 否 |
| 编码器 | 显示 | 无 |
| ModeAuto | 是 | 否 |
| 默认模式 | Manual | Tracker |
| IR | 注册 | 未注册 |
| 遥测 TX | 关 | 开 |
| 转向舵机 | 开，+50µs | 开，无偏置 |
| 电机混合 | 内侧减速 SetSpeed | ArcadeDrive |
| 超声波手动舵机 | LY | 无 |
| Manual IR 限速 | 有 | 无 |
| ready 控制 | START 切换 | START/SELECT |
| Servo 角解析 | Uint32 | Uint16 |
| 循迹 Kd | 800 | 0 |

---

## 7. 接口需求（对上位机 / 重写者）

### 7.1 手柄语义（必须保持或显式变更）

见 §3.2–3.3。摇杆输出归一化约 **-90..90**（实现为 `(val-128)*90/128`），死区后为 0。

### 7.2 UART 舵机命令（现状）

- Type=`DevServo`，Cmd=`ServoCmdSetAngle`。  
- Payload：channel 大端 u32 + angle 大端（AkeMan u32 / Arcade u16）——**重写必须统一**。

### 7.3 遥测（Arcade）

周期 ≤100ms；字段见 SensorHub Snapshot。

---

## 8. 状态机（Auto）正式规格

状态集合：`None, Stop, ScanServo, ScanWait, ScanTrigger, ScanWaitMeas, ScanMeasure, Choose, ArcTurn, Turn180, Done`。

其中 `ScanTrigger`/`ScanWaitMeas` 为遗留态，现行路径 **ScanWait 后直接 Measure**（预触发在主循环）。重写时可删除遗留态。

转移条件与动作见 §3.5；实现文件：`avoid.go`。

---

## 9. 明确的「非需求 / 未实现」

- `ModeConfig`：无 UI/无逻辑。  
- `bluetooth` 变量（Arcade）：死代码。  
- `motor.Controller` 速度闭环 + 堵转保护：库已有，**两车未接入**。  
- 循迹丢线记忆转向：代码注释保留，未启用。  
- AkeMan SELECT 关 ready：注释保留。  
- AkeMan 遥测 TX：刻意关闭。  
- ioctrl 中 Motor/Ultrasonic 命令：未在 RX 处理。  
- SensorHub 风暴抑制常量：未使用。

---

## 10. 验收用例建议（重写对照）

1. 上电：LED 闪 6 次；UART 有 boot 日志；SWD 仍可连接。  
2. 无手柄：车不转；OLED 可显示传感器。  
3. 手柄连接：START 使 ready；Manual 摇杆控制油门转向与（AkeMan）超声波舵机。  
4. level 边界：0 / 90；R1 清零。  
5. Tracker：沿线行驶；丢线直行。  
6. Auto：前方障碍→扫描→转向绕行；四面堵→调头。  
7. 断连：立即停。  
8. Arcade：UART 抓包可见 22B 遥测帧；转向舵机随 turn 变化。  
9. AkeMan：UART **无**周期遥测帧（除非改需求）。  
10. 编译：`tinygo build -target=bluepill` 两入口成功。

---

## 11. 重写时的建议决策点

1. 统一底盘模型（阿克曼 vs ArcadeDrive）。  
2. 统一 ready/模式按键。  
3. 统一协议数值宽度。  
4. 确认电机芯片与 PWM 频率。  
5. 是否闭环轮速 / 是否启用丢线记忆。  
6. Auto 扫描时长与距离阈值标定表。  
7. 是否看门狗、I2C 错误恢复策略。

本文档描述的是 **代码所实现的契约**，不是理想产品规格；理想规格应在本稿上增删改后冻结，再重写。
