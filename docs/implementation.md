# 实现说明

- 日期：2026-11-22
- 适用固件：`app/stm32/akeman`、`app/stm32/arcade`
- 目标硬件：STM32F103C8T6（Blue Pill，72MHz，64KB Flash / 20KB RAM）
- 验证口径：编译与纯逻辑单元测试已执行；**实车行为待验证**，见 `docs/verification.md` 与 `docs/known-limitations.md`。

本文面向需要阅读、修改或复刻固件的开发者。协议字节级细节见 `docs/protocol.md`，接线与标定见 `docs/hardware.md`，需求与追溯见 `docs/requirements.md`，未完成事项见 `docs/known-limitations.md`。

---

## 1. 阅读指南与文件地图

### 1.1 推荐阅读顺序

1. 本文第 2–3 节：两车上电做了什么、主循环如何调度。
2. 本文第 4–6 节：控制数学、模式与避障状态机（核心行为）。
3. `pkg/car/*.go`：纯逻辑，可脱离硬件阅读。
4. `pkg/protocol/protocol.go` + `docs/protocol.md`：通信。
5. 两个 `main.go`：把上述模块接到引脚与硬件。

### 1.2 文件地图

| 文件 / 目录 | 职责 | 进入哪辆车 |
|---|---|---|
| `app/stm32/akeman/main.go` | 引脚表、初始化、调度、UART、模式/避障、OLED | akeman |
| `app/stm32/akeman/config.go` | akeman 全部可调参数 | akeman |
| `app/stm32/arcade/main.go` | 引脚表、初始化、调度、UART、模式、OLED | arcade |
| `app/stm32/arcade/config.go` | arcade 全部可调参数 | arcade |
| `pkg/car/motion.go` | 限幅、差速/阿克曼混控、轮速反解、脉宽换算 | 两车 |
| `pkg/car/control.go` | 循迹转向、偏航转向/到角判断 | 两车 |
| `pkg/car/mode.go` | Manual/Tracker/Link 输出 | 两车 |
| `pkg/car/speed.go` | 编码器闭环：前馈 + 增量 PID + 斜率/死区 + 堵转锁定 | 两车 |
| `pkg/car/avoid.go` | 选向与非阻塞避障状态机 | akeman |
| `pkg/protocol/protocol.go` | v1 帧编解码、CRC-8、遥测布局 | 两车 |
| `pkg/dwt/dwt_fix_coldstart.go` | DWT 冷启动修复、延时、Ticker、周期换算 | 两车 |
| `pkg/pid/pid.go` | 整数 PID（放大 1000 倍）、积分限幅、Reset | 两车 |
| `pkg/tool/tool.go` | 支持负数的 `Itoa`、`BoolStr` | 两车 |
| `pkg/tool/utils.go` | `DisableJTAG()`（释放 PA15/PB3/PB4） | 两车 |
| `pkg/display/oled.go` | SSD1306 封装、I2C 总线恢复 | 两车 |
| `pkg/device/sensor_hub.go` | 数字量中断掩码、测量值原子存储 | akeman |
| `pkg/remote/playstation.go` | PS2 软件 SPI、按键/摇杆解析 | 两车 |
| `pkg/encoder/hardware.go` | TIM2/TIM3 硬件正交编码器 | 两车 |
| `sensor/motor/l298n.go` | L298N PWM/方向驱动 | 两车 |
| `sensor/tracking/track.go` | 5 路循迹误差与掩码 | 两车 |
| `sensor/ultrasonic/hcsr04.go` | HC-SR04 中断计时与距离换算 | 两车 |
| `sensor/mpu6050/*.go` | MPU6050 驱动、零偏校准、偏航积分 | akeman |
| `host/link/link.go` | Go 串口客户端与帧队列 | 上位机 |
| `host/ioctrl/cmd.go` | Go CLI | 上位机 |
| `host/desktop/protocol.py` | Python 协议库（唯一实现；旧 `host/gui` 复用） | 上位机（规范） |
| `host/desktop/client.py` | pyserial 连接、读线程、事件队列、发送/序号、TX/RX 统计 | 上位机（规范） |
| `host/desktop/app.py` | Tkinter 界面：连接/驾驶/调参/舵机/传感器/监视/曲线 | 上位机（规范） |
| `host/desktop/main.py` | 入口与 `--self-test`、`--list-ports`、`--port`、`--baud` | 上位机（规范） |
| `host/gui/ui.py`、`pid.py`、`simulator.py` | 旧版 GUI、PID 调参、虚拟手柄（legacy，复用 `../desktop/protocol.py`） | 上位机（参考） |
| `archive/` | 旧工程、实验目录、旧上位机与旧二进制（保留原相对路径，独立 `archive/go.mod`） | 不进入固件 |
| `archive/host/pi4b`、`archive/host/gamepad`、`archive/pkg/ioctrl` | 旧协议遗留工具，**与当前固件不兼容** | 不进入固件 |

`pkg/car` 与 `pkg/protocol` 不导入 `machine`，可在电脑上直接 `go test`。控制/协议路径使用定长数组与值类型，不做堆分配。

> `archive/` 仅作历史参考，不保证可编译；根目录 `go test ./pkg/...`、`go build ./app/...` 不会进入该目录。原混合包中的未使用文件已全部移入 `archive/`，活跃包只保留入口实际使用的文件；完整清单见 `archive/README.md` 与 `docs/known-limitations.md`。

---

## 2. 两车启动顺序

`main()` 首先 `time.Sleep(1s)` 等待电源与串口稳定，然后调用 `setup()`、启动 `uartReceiver` goroutine，最后进入主循环。

### 2.1 公共步骤（两车）

> 下表是逻辑步骤，不是严格行号顺序：akeman 在 MPU 校准后先初始化 L298N/编码器，再初始化 PCA9685/OLED；arcade 先 PCA9685/OLED，再 L298N/编码器。确切顺序以各自 `setup()` 为准。

| 顺序 | 代码 | 目的 |
|---:|---|---|
| 1 | `tool.DisableJTAG()` | 关闭 JTAG，释放 PA15/PB3/PB4 给循迹（保留 SWD） |
| 2 | `uart.Configure(115200)` | 上位机通信 |
| 3 | `led.Configure(output); led.High()` | 运行/失联指示 |
| 4 | `dwt.Enable()` | 微秒延时、超声波计时、PS2 时序；两车还用于 10ms 主节拍 |
| 5 | `display.RecoverI2C(PB6, PB7)` | 9 个时钟脉冲 + STOP，解除从机拉死 |
| 6 | `time.Sleep(50ms)` | 总线恢复后稳定 |
| 7 | `i2c.Configure(400_000, PB6, PB7)` | OLED/PCA9685/MPU 共用总线 |
| 8 | `pca9685.New(i2c, 0x40)` + `Configure(Period=20ms)` | 50Hz 舵机输出 |
| 9 | `display.NewOLED(i2c, 0x3C)` + `ShowLine(0,"System Init...")` | 显示启动提示 |
| 10 | `motor.NewL298N(TIM4, PB8, PB9, PB15, PB14, PB13, PB12)` + `Stop()` | 电机 PWM 100Hz，立即停机 |
| 11 | `encoder.NewHardwareEncoder(3, PA6, PA7)`、`(2, PA1, PA0)` | 左右编码器 |
| 12 | `ultrasonic.Register(PB10, PB11)` + `Trigger()` | 启动一次测距 |
| 13 | `tracking.NewTracker(PA15, PB3, PB4, PB5, <第 5 路>)` | 5 路循迹 |
| 14 | `pid.New(300, 0, 800)` + `SetMaxIntegral(100000)` | 循迹 PID |
| 15 | `remote.NewPlayStation(PA5, PA4, PA3, PA2)` + `initPS2()` | 手柄握手（6 次 × 500ms） |
| 16 | `mode = Manual`、`ready = false` | 上电安全状态 |
| 17 | `uartCmd = make(chan protocol.Packet, 4)` | UART 命令通道 |
| 18 | `telemetryDiv = 10` | 默认 100ms 遥测 |
| 19 | 超声波舵机 90° | 云台回中 |

### 2.2 akeman 额外步骤

紧跟 I2C 配置（公共步骤第 7）之后：

1. `time.Sleep(200ms)`；
2. `mpu = mpu6050.New(i2c)`，`SetYawAxis(YawAxisY, +1)`（垂直安装，Y 轴）；
3. 串口输出 `[STM32] MPU6050: calibrating, keep still...`；
4. `time.Sleep(2s)` 等待静止；
5. `mpu.Calibrate()` 采样 256 次求三轴陀螺零偏。

其余额外步骤（按实际顺序穿插在公共步骤中）：

6. 超声波注册之后：`device.NewSensorHub()` 注册红外 PC15（bit0）/PB1（bit1），`EnableDigitalInterrupts()`；
7. PS2 创建前后：`car.NewAvoider(cfg.Avoid)`；
8. `setup()` 末尾：`start = time.Now()`（避障状态机的毫秒时钟原点）、超声波舵机 90°、前轮舵机回中；
9. `main()` 检查 `dwt.Enable()` 的返回值：失败则直接 `failSafe("DWT FAIL")`。

### 2.3 arcade 差异

- 不创建 MPU、红外、`SensorHub`、`Avoider`；
- 与 akeman 一样检查 `dwt.Enable()` 返回值：失败进入 `failSafe("DWT FAIL")`；主循环同样由 `dwt.NewTicker(10_000)` 驱动并带停摆检测；
- PCA9685 与 OLED 在 L298N/编码器之前初始化；
- 只初始化超声波舵机 90°，无前轮转向通道。

### 2.4 启动时序（文字）

```text
上电
  | 1s 电源/串口稳定
  | DisableJTAG → UART/LED → DWT
  | I2C 恢复 → 50ms → I2C 400kHz
  | [akeman] 200ms → MPU 创建 → 提示 → 2s 静止 → 校准
  | PCA9685 → OLED "System Init..."
  | L298N 停机 → 编码器
  | 超声波注册/触发 → 循迹 → PID
  | PS2 握手（最多 6 次 × 500ms；失败显示 No PS2）
  | mode=Manual, ready=false
  | 启动 uartReceiver goroutine
  v
主循环 10ms（DWT，两车）
```

---

## 3. 调度与任务划分

### 3.1 10ms 单节拍

两车共用一套任务划分：一个 10ms 基础节拍，通过计数器分频得到 20/50/100/250ms 任务。

| 周期 | 分频 | akeman 任务 | arcade 任务 |
|---:|---|---|---|
| 10ms | 每 tick | 取一次 `time.Now()`；`handleUART` | 同左 |
| 20ms | `tick%2` | `updateIMU()`、`control(now)`（只更新速度目标/舵机） | `control(now)`（只更新速度目标） |
| 50ms | `tick%5` | `pollPS2()`；读取超声波新样本；`ultrasonic.Trigger()`；`speedTick()` | 同左（无 IMU/红外） |
| >150ms 无新距离 | `tick-lastDistTick>15` | `dist = -1`（无效） | 同左 |
| 100ms（默认） | `tick%telemetryDiv` | `sendTelemetry()` | 同左 |
| 250ms | `tick%25` | `draw()` OLED 整屏刷新 | 同左 |
| 1ms | 未到 tick 时 | `time.Sleep(1ms)` 轮询 DWT | 同左 |

> **实时性**：tick 只用于分频；Link 超时和避障 `NowMs` 使用真实时间 `now`（`time.Now`），避免节拍抖动导致截止时间漂移。`NowMs = now - a.start` 在 akeman 的 `controlAuto` 中计算。
>
> **输出路径**：20ms `control()` 只计算油门/转向、写舵机并调用 `speed.SetTarget(left,right)`；L298N PWM 只在 50ms `speedTick()` 中写出。同一 tick 同时满足 `tick%2` 与 `tick%5`（即每 100ms 的 10ms 倍数）时，`control()` 先执行、`speedTick()` 后执行，因此新目标会立即参与该周期速度环。

### 3.2 为什么不用多个 Ticker

重构前使用 5 个独立 `time.Ticker`（10/50/50/100/100ms）。在 TinyGo 下：

- 每个 ticker 都依赖 `time.Now → Local → tzdata` 及 `reflectlite`/`sync`/`hashmap` 等运行时，akeman 实测因此多出约 28KB Flash；
- 多个 ticker 的控制环相互抢占，OLED 全屏刷新（I2C 400kHz 下约 23ms；旧 100kHz 配置约 90ms）会拉长 50ms/10ms 任务，造成采样与控制抖动。

最终方案：

- **两车**：`dwt.NewTicker(10_000)`（参数单位为微秒，即 10ms）驱动主循环，未到期时睡 1ms 轮询；`dwt.Enable()` 失败或 tick 停摆时进入失效保护。
- 迁移 DWT 时 akeman Flash 从 62,804 降到 37,356；加入编码器闭环后为 39,420。arcade 迁移 DWT 后从 58,000 降到 34,092，`time.NewTicker` 已从 `app/stm32` 完全移除。
- 两车任务划分保持一致；新增 50ms 速度环任务见 3.1 与 3.5。

### 3.3 DWT 失效保护（两车）

| 触发 | 行为 |
|---|---|
| `dwt.Enable()` 返回 false | 不构造 Ticker（避免 period=0 热循环），`failSafe("DWT FAIL")` |
| 连续 1000 次 Tick 未到期（约 1s） | `failSafe("DWT STALL")` |
| 进入 `failSafe` 后 | 停车、前轮回中、`ready=false`、`conn=false`、距离无效；每 10ms 轮询 UART |

失效保护循环只接受：

- `System.Ping`
- `System.Status`
- `System.Stop` / `Chassis.Stop`
- `System.SetTelemetry`

其余命令回 `ResultNotReady`；遥测继续按分频上报（距离 `0xFFFF`）。**该函数不返回，恢复正常运行只能复位。**

### 3.4 并发单元

| 单元 | 类型 | 职责 |
|---|---|---|
| `uartReceiver` | goroutine | 只做字节解析：`uart.Buffered()` → `ReadByte` → `Parser.Feed`；解析成功向容量 4 的通道**非阻塞**投递，满则丢弃新包 |
| 主循环 | goroutine | 唯一执行 I2C、UART 发送、电机/舵机写出的上下文 |
| HC-SR04 Echo | GPIO 中断 | 上升沿记录 DWT 周期，下降沿算宽度并原子发布 |
| 红外 PC15/PB1 | GPIO 中断（akeman） | 原子更新 `SensorHub` 掩码 |
| TIM2/TIM3 | 硬件外设 | 正交计数，`Get()` 返回自上次读取以来的增量 |
| 速度环 | 主循环内 50ms 任务（非独立 goroutine） | 每个周期读一次左右编码器，运行闭环，写 L298N；遥测只读缓存 |

### 3.5 编码器闭环速度控制

#### 3.5.1 文件与职责

| 文件 | 职责 |
|---|---|
| `pkg/car/speed.go` | `SpeedConfig`、`SpeedController`；纯逻辑，可在主机侧单测 |
| `app/stm32/{akeman,arcade}/config.go` | `Speed` 默认参数（两车相同） |
| `app/stm32/{akeman,arcade}/main.go` | `speedTick()`：50ms 读编码器、更新闭环、写 L298N；`control()` 只设置目标 |
| `pkg/car/speed_test.go` | 7 项速度环单元测试 |

#### 3.5.2 50ms 循环顺序

```text
tick%2 == 0（20ms control）
  Manual/Tracker/Link/Auto → 油门/转向
    → 本车混控（AckermannMix / ArcadeMix）→ speed.SetTarget(left, right)
    → akeman 同时写前轮舵机

tick%5 == 0（50ms speedTick）
  ready=false:
    speed.SetTarget(0,0); speed.Update(0,0); driver.SetSpeed(0,0); return
  ready=true:
    rawL, rawR := encL.Get(), encR.Get()      // 每个周期只读一次
    pwmL, pwmR := speed.Update(rawL, rawR)    // 前馈 + 增量 PID
    driver.SetSpeed(pwmL, pwmR)
    if speed.Locked() { ready=false; throttle=0; turn=0 }
```

- 编码器只在 `speedTick()` 读取；`sendTelemetry()` 调用 `speed.Speeds()` 取缓存，避免吞掉速度环的脉冲。
- `ready=false` 时速度环仍执行一次 `Update(0,0)`，用于清状态并确保 PWM 为 0。

#### 3.5.3 目标 → PID → PWM

```text
target（-100..100）
  → setpoint = target × MaxPulses / 100          // 本周期期望脉冲数
  → inc = incrementalPID(setpoint, actual)       // 系数内部放大 1000
  → out = target + inc/1000                      // 目标前馈 + PID 修正
  → clamp(-100..100)
  → slew：每周期相对上一次 PWM 最多变化 SlewLimit
  → deadzone：非零但 |out| < MinPWM 时抬到 ±MinPWM
  → L298N PWM 百分比
```

- 增量 PID 使用 `pid.Controller.ComputeIncremental`；`SetPID` 后左右 PID 都 `Reset()`。
- 目标由正转负或由负转正时，对应侧 PID 与堵转计数复位，避免积分反向拖拽。
- 目标为 0 时 PID 复位、输出 0；左右目标都为 0 时调用 `Reset()`（清 PWM、速度缓存、锁定）。

#### 3.5.4 配置字段

| 字段 | 默认 | 说明 |
|---|---:|---|
| `Enabled` | true | 闭环默认开启；false 时 `openLoop = target + deadzone` |
| `MaxPulsesL/R` | 370 | 50ms 满速脉冲数（JBG520 估算，必须标定） |
| `EncoderSignL/R` | 1 | 编码器方向修正（1 或 -1） |
| `MinPWM` | 5 | 电机死区补偿 |
| `Kp/Ki/Kd` | 500/800/0 | 增量 PID 系数（原始值，内部 ×1000） |
| `SlewLimit` | 30 | 每 50ms PWM 最大变化量 |
| `StallPWM` | 60 | 堵转检测的 PWM 下限 |
| `StallCycles` | 20 | 连续无脉冲周期数（约 1s） |
| `ControlPeriodMs` | 50 | 文档用途；实际由主循环固定 50ms |

#### 3.5.5 堵转锁定

- 判定：`|out| ≥ StallPWM` 且 `|actual| < MaxPulses/10` 连续 `StallCycles` 个周期。
- 锁定时左右 PWM 清零，`SpeedController.Locked()` 为 true；app 在 `speedTick()` 中把 `ready=false`、油门/转向清零。
- 清除：目标 0（`SetTarget(0,0)` → `Reset()`）、`SetEnabled`、`SetPID`、`SetMaxPulses`、`Reset()`。重新使能前请先排除机械卡死。

#### 3.5.6 遥测与 OLED

- 遥测 `SpeedL/SpeedR` = `speed.Speeds()`，即应用 `EncoderSign` 后的实际脉冲数（每 50ms 更新）；默认 100ms 遥测会重复最近 1–2 个速度环缓存值。
- akeman OLED 第 7 行 `Spd L:<speedL> R:<speedR>` 与遥测同源。
- 遥测值不是 mm/s；轮径/减速比变化后需重新标定 `MaxPulsesL/R`。

---

## 4. 控制数学

### 4.1 level 只缩放一次

手动：`throttle = stickY × level / 100`；循迹/自动：`throttle = level`。底盘混控**不再乘 level**。重构前手动与循迹都会在 `UpdateCarState` 再乘一次 level，等效 `level²`，低速档几乎不可用；现在同一 level 下车速明显更高（行为变化需实车验证）。

### 4.2 摇杆映射

```text
stickY = -GetStick(RY)   // 前推为正
stickX =  GetStick(LX)   // 右为正
GetStick: 原始 0..255；118..138 为死区输出 0；
          否则 (val-128)*90/128，约 -90..+90
```

### 4.3 混控

**差速（arcade）**：

```text
left  = clamp100(throttle + turn)
right = clamp100(throttle - turn)
```

**阿克曼（akeman）**：转向内侧轮降速，外侧轮保持：

```text
turn > 0（右转）：left = t,            right = t*(100-turn)/100
turn < 0（左转）：left = t*(100+turn)/100, right = t
turn = 0：        left = right = t
```

**轮速反解**（Link `SetWheel`）：

```text
throttle = clamp100((left + right) / 2)
turn     = clamp100((left - right) / 2)
```

反解后再按本车混控输出，限幅顺序会导致最终轮速与输入不完全一致。

### 4.4 模式输出

| 模式 | throttle | turn |
|---|---|---|
| Manual | `stickY × level / 100` | `stickX × SteeringGainPct / 100` |
| Tracker | `level` | `clamp(PID(0, err)/1000, ±maxTurn)` |
| Auto | 状态机输出（Idle/Cooldown 时 `level`） | 状态机输出（弧线 ±100；Tank 由 app 执行） |
| Link | `linkThrottle` 限幅 | `linkTurn` 限幅 |
| `ready=false` | 0 | 0（akeman 前轮回中） |

手动转向不再乘 level，而是乘 `SteeringGainPct`（默认 100），低速转向更灵敏；需要柔和手感时下调该值。

### 4.5 循迹 PID

- 5 路误差权重 `[+200, +100, 0, -100, -200]`，多路触发取平均；全白为 0。
- PID 系数内部放大 1000 倍：默认 `Kp=300, Ki=0, Kd=800`，积分限幅 100000。
- `Compute(0, err)` 返回 `-Kp*err + ...`，再除以 1000 得到 turn。
- 限幅：`maxTurn = clamp(level × TurnPerLevel, MaxTurnMin=30, MaxTurnMax=100)`，turn 再夹到 `±maxTurn`。
- 符号：左侧压线 → err 为正 → turn 为负（左转），与转向约定一致。
- 仅在进入 Tracker（`SetMode(1)` / PS2 `L2`）或 `SetPID` 后调用 `Reset()` 清积分与历史误差；其他模式切换不重置。

### 4.6 偏航

- MPU6050 垂直安装，使用 Y 轴；`MPUYawSign=+1`，右转为正（方向不对改为 -1）。
- 上电静止校准 256 次，陀螺死区 1.5°/s，每 20ms `Update()` 积分。
- `YawReached(delta, target, tol, left)`：右转要求 `delta ≥ target-tol`，左转要求 `delta ≤ -(target-tol)`；容忍 5°（`YawToleranceCenti=500`）。
- `YawTurn(err, gainP)` 提供比例转向辅助（`err*gainP/100`），当前避障使用的是“固定弧线驱动 + 偏航到角结束”，不是连续偏航闭环。

### 4.7 舵机脉宽

```text
ServoTurnPulse(turn):  min + (max-min)*(turn+100)/200   // -100..100
ServoAnglePulse(angle): min + (max-min)*angle/180        // 0..180，夹紧
PulseToTick(ns):       先夹到 [min,max]；
                       tick = (ns/1000) * 4096 / 20000   // µs → tick
```

- akeman 前轮：min=1,166,666ns、max=1,833,333ns；中心 1.5ms。
- 超声波舵机：min=500,000ns、max=2,500,000ns。
- `PulseToTick` 参考值：500µs→102、1500µs→307、2500µs→512（周期 20ms、4096 tick）。

### 4.8 电机输出

L298N 的 PWM 只由 50ms 速度环写出：`control()` 通过混控设置 `SpeedController` 的左/右目标，`speedTick()` 得到闭环输出的 PWM 百分比后调用 `driver.SetSpeed(pwmL, pwmR)`。开环（`closedloop 0`）时速度环直接把目标（经死区）当作 PWM。

`NormalizeMotorSpeed` 把 -100..100 拆成方向与幅值：

- `dir=1`：IN1 高、IN2 低；
- `dir=-1`：IN1 低、IN2 高；
- `dir=0`：两脚低（滑行）；
- 占空比 = `mag × TIM4.Top() / 100`。

`-1` 不再被旧哨兵忽略，会输出反向 1%。

---

## 5. 模式实现

### 5.1 模式常量

| 值 | 模式 | 两车 |
|---:|---|---|
| 0 | Manual | 支持 |
| 1 | Tracker | 支持 |
| 2 | Auto | 仅 akeman |
| 3 | Link | 支持 |

### 5.2 PS2 按键（`pollPS2`，50ms）

| 按键 | 行为 |
|---|---|
| `L1` | 切 Manual；akeman `avoider.Reset()` |
| `L2` | 切 Tracker；`trackerPID.Reset()`；akeman `avoider.Reset()` |
| `Square` | 切 Auto；`avoider.Reset()`（仅 akeman） |
| `START` | `ready = !ready`；akeman 在 Auto 下重新使能时 `avoider.Reset()` |
| `SELECT` | `ready=false`、油门/转向清零、`clearLink()` |
| 三角 / 叉 | level +10 / -10，夹在 0..MaxLevel（90） |
| R1 / R2 | level = 0 |

只有 `ReadGamepad` 成功时才处理按键；失联时 `conn=false`、LED 高。非 Link 模式下若 `StopOnLinkLoss=true` 或当前是 Manual，则 `ready=false`（默认所有非 Link 模式失联停车）。

### 5.3 模式转换

| 当前 | 触发 | 目标 | 副作用 |
|---|---|---|---|
| 任意（上电） | 初始化完成 | Manual | `ready=false`，停车，前轮回中 |
| 任意 | `SetMode(0)` | Manual | akeman 复位避障 |
| 任意 | `SetMode(1)` | Tracker | PID Reset；akeman 复位避障 |
| 任意（akeman） | `SetMode(2)` | Auto | 复位避障；arcade 返回 BadArg |
| 任意 | `SetMode(3)` | Link | `ready=true`、`lastLink=now`、下发值清零 |
| 任意 | PS2 失联 | 不变 | 非 Link 且策略要求时 `ready=false` |
| Link | 500ms 无新 SetDrive/SetWheel（仅 `ready=true`） | Manual | `ready=false`、停车；akeman 清 Link |
| Link | PS2 L1/L2/Square | 对应模式 | PS2 优先；两车直接改 `mode`，不调用 `clearLink()`（残留下发值在下次 `SetMode(3)` 时清零） |
| Link | Stop/SELECT | Link（ready=false） | 清 lastLink；超时分支不评估，保持 Link |
| 任意 | `System.Reset` | Manual | `ready=false`、清下发值；akeman 复位避障/清 Link |
| 任意 | 内部模式非法 | Manual | `ready=false`，停车 |

### 5.4 Manual

1. `irL, irR := irState()`（akeman；arcade 恒 false）；
2. `ManualOutput` 计算油门/转向；任一红外触发且前进油门 > 30 时压到 30；
3. akeman `applyAckermann` 同时写前轮舵机并设置左右轮目标；arcade `ArcadeMix` 设置左右轮目标；
4. 实际 PWM 由下一个 50ms `speedTick()` 写出；
5. akeman 用左摇杆 Y 控制超声波云台（`ServoTurnPulse(sonarStick, Servo)`）。

### 5.5 Tracker

1. `tracker.GetErrors()` 读 5 路；
2. `TrackerOutput(err, level, trackerPID, cfg)`；
3. 输出经本车混控后设置速度目标；
4. 实际 PWM 由 50ms 速度环写出；
5. akeman 把超声波云台回 90°。

丢线时 err=0，车辆按 level 直行；“丢线停车”未实现。

### 5.6 Auto（仅 akeman）

`controlAuto` 每个 20ms 控制周期调用 `avoider.Update`：

- 输入：`NowMs`、`DistanceMM`、`SampleSeq`、左右红外、`YawCentiDeg`、`HasIMU`、`BaseThrottle=level`；
- 输出：`Throttle`、`Turn`、`SonarAngle`、`TurnLeft`、`State`、`Done`。

app 侧：

- `setSonarAngle(out.SonarAngle)`；
- `TurnMode=Tank` 且处于 `AvoidTurn` 时调用 `doTankTurn`，遥测显示 `throttle=0, turn=±100`；
- 其余情况 `applyAckermann(out.Throttle, out.Turn)`。

### 5.7 Link

- 进入：仅 `SetMode(3)`；`ready=true`。
- 刷新：`SetDrive`、`SetWheel`（`SetMode(3)` 也刷新）。
- `ready=false` 时 `SetDrive/SetWheel` 仍被接受并刷新 `lastLink`、保存下发值，但不产生运动；重新使能后，仅当最后一次命令距使能不超过 500ms（在使能后的首个控制周期判定）时才会继续执行，否则 Link 超时回 Manual 且不运动。
- 输出：`LinkOutput` 限幅后混控，写入速度环目标；PWM 由 50ms 速度环写出。
- 超时：`ready=true` 且 `now-lastLink>500ms` → Manual、`ready=false`、停车。
- Stop/SELECT 后 `ready=false`，超时分支不评估，模式保持 Link；重新使能后是否超时取决于 `lastLink`：若已被清零或最后一次命令距使能超过 500ms，下一次控制超时回 Manual；只有 `ready=false` 期间收到的新 `SetDrive/SetWheel` 距使能不超过 500ms 时才会继续执行。
- 详细时序见 `docs/protocol.md` 第 7 节。

---

## 6. 避障状态机（akeman）

### 6.1 状态表

| 状态 | 输出 | 转换条件 | 超时/兜底 |
|---|---|---|---|
| `AvoidIdle` | 油门=`level`，舵机 90° | 任一红外触发或 `0 ≤ dist < 350mm` → Stop | 无 |
| `AvoidStop` | 油门/转向 0，舵机指向第一个扫描角 | 无条件 → ScanServo | 无 |
| `AvoidScanServo` | 记录当前扫描角；`scanSeq=SampleSeq` | 无条件 → Settle | 无 |
| `AvoidSettle` | 保持扫描角 | `NowMs-phaseMs ≥ 300ms` → Measure | 300ms |
| `AvoidMeasure` | 等待新样本 | `SampleSeq` 变化且距离有效 → 记录；下一方向或 Decide | 150ms 无新样本按 **999mm** 处理 |
| `AvoidDecide` | 选向，立即输出转向驱动 | 无条件 → Turn | 无 |
| `AvoidTurn` | 弧线：`throttle=60`、`turn=±100`；Tank：0/0 由 app 执行 | 偏航到角（±5°）或超时 → SettleAfterTurn | 45°=2.5s、90°=3s、180°=4s |
| `AvoidSettleAfterTurn` | 0/0，舵机 90° | 300ms → Cooldown | 300ms |
| `AvoidCooldown` | 油门=`level`、转向 0，舵机 90° | 300ms → Idle，`Done=true` | 300ms |
| 未知 | `Reset()` 回 Idle | 无条件 | 无 |

### 6.2 扫描时序

```text
Stop → [左90°(180)] Scan → Settle 300ms → Measure(≤150ms)
     → [左45°(135)] Scan → Settle 300ms → Measure(≤150ms)
     → [右45°(45)]  Scan → Settle 300ms → Measure(≤150ms)
     → [右90°(0)]   Scan → Settle 300ms → Measure(≤150ms)
     → Decide → Turn → SettleAfterTurn 300ms → Cooldown 300ms → Idle
```

- 超声波每 50ms 触发一次；`SampleSeq` 每得到新样本 +1，Measure 只在序号变化后接受样本，避免用扫描前的旧距离。
- 单方向最长约 450ms（300+150），四方向约 1.8s；转向另计。
- 无回波时 Measure 超时按 999mm 处理（视为无遮挡），保证状态机不死锁。

### 6.3 选向（`ChooseDirection`）

输入顺序：`[左90, 左45, 右45, 右90]`。

1. 左红外触发：左 90/45 距离置 0；右红外触发：右 45/90 置 0；
2. 取最大距离方向；
3. 若四向最大距离 < 350mm：**180° 调头，默认向左**；
4. 45° 优先：若最优是左 90° 且左 45° ≥ 左 90°−100mm，改选左 45°；右侧对称；
5. 目标角 90°/45°/180°，`TurnLeft` 决定转向方向。

### 6.4 转向模式

| 模式 | 行为 | 配置 |
|---|---|---|
| `TurnArc`（默认） | 前轮打角 + 差速前行（`ArcThrottle=60`，`turn=±100`） | `Avoid.TurnMode=TurnArc` |
| `TurnTank` | 前轮打满 + 左右轮反向原地转（`TankSpeed=50`），由 app 的 `doTankTurn` 执行 | `Avoid.TurnMode=TurnTank` |

### 6.5 偏航门控与时间兜底

- `turnReached` 仅在 `UseYaw && HasIMU` 时按偏航增量判断；否则始终返回 false，由 `turnDurationMs()` 的 2.5/3/4s 兜底。
- akeman 的 `HasIMU = a.mpu != nil`；由于 `mpu6050.New` 总是返回非 nil，即使硬件缺失也会被视为“有 IMU”（已知限制，见 `docs/requirements.md` Q-05）。无 IMU 时可把 `UseYaw` 置 false 使用纯时间兜底。
- Cooldown 300ms 内不重新检测障碍（固定行为），转向后可能短暂盲行。

---

## 7. 协议调用链

### 7.1 接收与执行

```text
UART1 RX 字节
   │
   ▼
uartReceiver goroutine
   uart.Buffered() → ReadByte → protocol.Parser.Feed(byte)
   │ 完整帧且 CRC/尾字节通过
   ▼
chan protocol.Packet（容量 4，非阻塞投递，满则丢弃新包）
   │
   ▼
主循环每 10ms：handleUART(now) 排空通道
   │
   ▼
execute(packet, now)
   ├─ System/Chassis/Steering/Sonar/Tracker/IMU 分支
   ├─ 参数校验（长度、通道 ≤15、模式）
   ├─ 修改 app 状态（mode/ready/level/link*/PID/舵机）
   └─ sendResponse(req, result, payload)
         │
         ▼
      UART1 TX（同一 10ms 节拍内）
```

- `uartReceiver` 只解析，不写 I2C/UART；所有硬件写操作在主循环。
- 响应帧 TYPE=RSP，原样回填请求的 `DEV/CMD/SEQ`，载荷首字节为结果码。
- `System.Status` 的载荷 = 结果码 + `currentTelemetry().Payload()`（16 字节）。
- 遥测由主循环按 `telemetryDiv` 主动发送 EVT（默认 10 tick = 100ms），与响应独立。

### 7.2 命令处理要点

| 分支 | 要点 |
|---|---|
| `SetMode` | 0/1/2/3；arcade 的 2 返回 BadArg；进入 Link 强制 ready |
| `SetDrive/SetWheel` | 非 Link 返回 NotReady；Link 下即使 `ready=false` 也接受并刷新 `lastLink`，但不运动 |
| `SetPID` | 循迹 PID，3×i16；写入后 `Reset()` |
| `SetLevel` | u8，夹到 0..MaxLevel |
| `SetSpeedPID` | 3×i16；负值 BadArg；写入 `SpeedController` 后左右 PID/堵转状态复位 |
| `SetClosedLoop` | u8，非 0=闭环；`SetEnabled` 清锁定/堵转/PID |
| `SetMaxPulses` | u16 左/右；任一为 0 BadArg；设置后速度环状态复位 |
| `SetTelemetry` | u16 ms → div=ms/10 夹 1..100 |
| `SetReady` | 0=false，非 0=true |
| `SetAngle/SetPulse/Center` | 通道 ≤15；`SetPulse` 的 µs ×1000 后按通道夹紧 |
| `Sonar.Read` | 结果码 + u16；无效 0xFFFF |
| `Tracker.Read` | 结果码 + i16 err + u16 mask |
| `IMU.*` | akeman 支持；arcade 返回 BadCmd |
| 未知命令 | BadCmd；载荷不足 | BadArg |

### 7.3 遥测生成

`currentTelemetry()` 汇总：模式、flags（Ready/PS2/Avoiding/Obstacle/IMU/LineActive/Link）、油门/转向、距离（无效 0xFFFF）、红外掩码、循迹掩码、偏航、左右轮速。左右轮速来自 50ms 速度环缓存（`SpeedController.Speeds()`，已乘编码器方向符号），遥测本身不再读取编码器。编码为 16 字节大端载荷后由 `NewTelemetryPacket` 包装成 `EVT/System/Telemetry`。

---

## 8. OLED 仪表盘

每 250ms `Clear()` 后整屏刷新；字体 Proggy Tiny 8pt，行高 8px，第 `row` 行基线 `y=row*8+7`；每行约 21 个半角字符宽度，极端数值可能被裁剪。

### 8.1 akeman（8 行）

| 行 | 内容 | 示例 |
|---:|---|---|
| 0 | `AkeMan M:<mode>` | `AkeMan M:0` |
| 1 | `Conn:<bool> Rdy:<bool>` | `Conn:true Rdy:false` |
| 2 | `Dist:<mm> OL:<bool> OR:<bool>` | `Dist:45 OL:false` |
| 3 | `Thr:<throttle> Turn:<turn>` | `Thr:45 Turn:-10` |
| 4 | `Yaw:<centideg> Lvl:<level>` | `Yaw:9000 Lvl:50` |
| 5 | `Err:<trackerErr> Avo:<state>` | `Err:0 Avo:0` |
| 6 | `T:<5 路电平>` | `T: 1 1 0 1 1` |
| 7 | `Spd L:<speedL> R:<speedR>`（50ms 速度环缓存） | `Spd L:12 R:-8` |

> 完整一行为 `Dist:<mm> OL:<bool> OR:<bool>`；`BoolStr` 输出 `true/false`，两个布尔字段会使该行超过约 21 个字符，实车右侧（`OR` 字段）会被裁剪，表中示例为可见前缀。

### 8.2 arcade（7 行）

| 行 | 内容 |
|---:|---|
| 0 | `Arcade M:<mode>` |
| 1 | `Conn:<bool> Rdy:<bool>` |
| 2 | `Dist:<mm>` |
| 3 | `Thr:<throttle> Turn:<turn>` |
| 4 | `Lvl:<level>` |
| 5 | `Err:<trackerErr>` |
| 6 | `T:<5 路电平>` |
| 7 | 未使用 |

OLED 字段与遥测同源（同一 `app` 状态），可用于对照 `./ioctrl monitor` 检查一致性与时序。

---

## 9. 构建、烧录与上位机

### 9.1 构建与尺寸

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

当前最终尺寸（2026-11-22 闭环 + arcade DWT + 归档后实测）：

```text
akeman: code 34916  data 4504  bss 2528 | flash 39420  ram 7032
arcade: code 29596  data 4496  bss 2528 | flash 34092  ram 7024
```

约束：akeman Flash ≤ 63,000、arcade ≤ 62,000；RAM ≤ 12,288。arcade 迁移 DWT 后余量约 27.9KB；新增功能仍应先测尺寸。

### 9.2 烧录

```bash
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade
```

也可用 ST-Link + SWD（PA13/PA14）；`DisableJTAG()` 只关闭 JTAG，保留 SWD。

### 9.3 测试

```bash
go test ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link   # 56 项
gofmt -l pkg/car pkg/protocol pkg/pid pkg/tool app/stm32 host/link host/ioctrl
python3 -m py_compile host/desktop/*.py host/gui/*.py  # host/gui 为 legacy，仅做语法检查
python3 host/desktop/main.py --self-test   # 协议自检，无需显示器/硬件
python3 host/desktop/main.py --list-ports  # 串口列表（无 pyserial 时回退 glob）
go build ./host/link
go build -o ./ioctrl ./host/ioctrl   # 生成可执行文件；多包 go build 只做编译检查
```

测试分布：`pkg/car` 31（含 `speed_test.go` 7 项）、`pkg/protocol` 17、`pkg/pid` 3、`pkg/tool` 2、`host/link` 3。

### 9.4 串口与 CLI

```bash
# 任意串口终端
screen /dev/ttyUSB0 115200

# 新 CLI（默认 /dev/rfcomm0）；先执行 go build -o ./ioctrl ./host/ioctrl，
# 或把下面的 ./ioctrl 换成 go run ./host/ioctrl
./ioctrl -p /dev/ttyUSB0 ping
./ioctrl -p /dev/ttyUSB0 status
./ioctrl -p /dev/ttyUSB0 monitor
./ioctrl -p /dev/ttyUSB0 mode 3
./ioctrl -p /dev/ttyUSB0 drive 50 0
./ioctrl -p /dev/ttyUSB0 wheel 40 60
./ioctrl -p /dev/ttyUSB0 pid 300 0 800
./ioctrl -p /dev/ttyUSB0 speedpid 500 800 0
./ioctrl -p /dev/ttyUSB0 closedloop 0
./ioctrl -p /dev/ttyUSB0 maxpulses 370 370
./ioctrl -p /dev/ttyUSB0 level 50
./ioctrl -p /dev/ttyUSB0 servo 1 90
./ioctrl -p /dev/ttyUSB0 pulse 0 1500
./ioctrl -p /dev/ttyUSB0 sonar
./ioctrl -p /dev/ttyUSB0 tracker
./ioctrl -p /dev/ttyUSB0 yaw
```

Link 模式需要持续发送：单条 `drive/wheel` 只续期 500ms；连续驾驶请用 `host/desktop` 的 150ms 保活，或自行循环。

### 9.5 上位机 GUI：`host/desktop`（规范）

```bash
# 依赖：系统 tkinter + pip 包 pyserial、matplotlib
python3 -m pip install -r host/desktop/requirements.txt
sudo apt install python3-tk          # Debian/Ubuntu 若缺 tkinter

python3 host/desktop/main.py         # 启动 GUI，自动列出串口
python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200
python3 host/desktop/main.py --list-ports
python3 host/desktop/main.py --self-test   # 只做协议编解码回归
```

- 文件分工：`protocol.py` 唯一协议实现（v1 编解码、CRC-8、流式解析、遥测）；`client.py` 负责 pyserial 连接、读线程、事件队列、发送/序号与 TX/RX 统计；`app.py` 为 Tkinter 界面；`main.py` 为入口与命令行参数。
- 界面覆盖：连接（端口刷新、115200、状态、TX/RX/ERR）；驾驶（油门/转向、左右轮、level、模式按钮、Ready、急停、WASD/空格）；调参（循迹 `SetPID`、速度环 `SetSpeedPID`、`SetClosedLoop`、`SetMaxPulses`、遥测周期、Ping/Status/Reset/ResetYaw）；舵机/传感器（转向角度/脉宽/回中、超声波云台角度、读距离/循迹/偏航）；监视日志（TX/RX 帧、结果码、保存日志、CSV 遥测）；曲线（速度 L/R、距离、偏航滚动 60s）。
- 安全：UART 驾驶必须显式“启用 UART 驾驶”（`SetMode(3)` + `SetReady(1)`），之后每 150ms 仅用 `SetDrive`/`SetWheel` 续期；收到 `ResultNotReady`、遥测离开 Link、断线或急停时停止续期并发 `Chassis.Stop`，不覆盖 PS2 接管。
- 设置持久化：界面参数保存在 `~/.tinygo_car_ui.json`（仅本机界面状态；固件参数仍只影响当前开机周期）。
- 依赖注意：PyPI 的 `serial` 0.0.97 是无关库；若 `serial.tools` 缺失，安装 `pyserial`。

### 9.6 旧版 GUI 与遗留工具

`host/gui` 的 `ui.py`（连接/遥测/波形/急停）、`pid.py`（PID 调参与速度波形）、`simulator.py`（虚拟 PS2 手柄）为旧版 GUI（legacy），仅作参考；三者已改为复用 `host/desktop/protocol.py`，新功能只在 `host/desktop` 维护。旧版的保活行为为：`ui.py`/`pid.py` 仅在目标速度非 0 时每 200ms 重发 `SetMode(3)+SetWheel`，`simulator.py` 连接时发一次 `SetMode(3)` 后每 50ms 发 `SetDrive`。

`host/pi4b`、`host/gamepad` 已随其他历史工程归档到 `archive/host/`，仍使用旧 `pkg/ioctrl`（22 字节 `0x55 0xAA` XOR 帧/8 字节帧），**不能控制当前固件**；请使用 `host/ioctrl` 或 `host/desktop`。归档目录不参与构建，详见 `archive/README.md`。

---

## 10. 参数调优

所有参数集中在各车 `config.go`；协议可在线修改部分运行时参数。任何默认值变更需在 `docs/verification.md` 记录日期、旧值/新值、验证结果。

### 10.1 速度与转向

| 参数 | 默认 | 作用 | 调法 |
|---|---:|---|---|
| `MaxLevel` | 90 | level 上限 | 需要更快时提高，注意机械与安全 |
| `LevelStep` | 10 | 三角/叉步进 | 想更细可改 5 |
| `SteeringGainPct` | 100 | 手动转向增益 | 低速过灵/高速过冲时下调（如 70–80） |
| `ManualObstacleThrottleCap` | 30 | 红外触发时前进上限 | 按刹车距离调整 |

### 10.2 PID（循迹）

| 参数 | 默认 | 调法 |
|---|---:|---|
| `Kp` | 300 | 过小压不住线、过大左右摆动 |
| `Ki` | 0 | 有稳态偏移时小幅增加（如 20–50） |
| `Kd` | 800 | 抑制摆动；过大对噪声敏感 |
| `MaxIntegral` | 100000 | 积分限幅 |
| `MaxTurnMin/Max` | 30/100 | 最低/最高转向限幅 |
| `TurnPerLevel` | 2 | 限幅 = clamp(level×2, 30, 100) |

在线调整：`./ioctrl pid <kp> <ki> <kd>`（写入后自动 Reset），或在 `host/desktop` 的“调参”页设置。

### 10.3 避障

| 参数 | 默认 | 调法 |
|---|---:|---|
| `ThresholdMM` | 350 | 触发/调头阈值；场地小可降到 250 |
| `SettleMs` | 300 | 云台到位等待；抖动大时加大 |
| `MeasureTimeoutMs` | 150 | 无回波等待；环境嘈杂可加大 |
| `Prefer45HysteresisMM` | 100 | 45° 优先的容差；越大越容易选 45° |
| `ArcThrottle` | 60 | 弧线转向速度；地面滑时降低 |
| `TankSpeed` | 50 | 坦克转向速度 |
| `Turn45/90/180Ms` | 2500/3000/4000 | 无 IMU 或偏航无效时的时间兜底 |
| `YawToleranceCenti` | 500 | 到角容差（5°） |
| `CooldownMs` | 300 | 转向后直行时间 |
| `SettleAfterTurnMs` | 300 | 转向后停车时间 |
| `UseYaw` | true | 无 IMU 时置 false 走时间兜底 |
| `TurnMode` | `TurnArc` | 通过性差时改 `TurnTank` |

### 10.4 舵机与链路

| 参数 | 默认 | 说明 |
|---|---|---|
| `Servo.MinPulseNs/MaxPulseNs` | 500k/2500k | 超声波云台；按机械极限调整 |
| `TurnServo.MinPulseNs/MaxPulseNs` | 1166666/1833333 | 前轮；中心约 1.5ms |
| `TurnChannel` / `UltrasonicChannel` | 0 / 1 | 通道分配 |
| `LinkTimeout` | 500ms | 主机保活间隔应明显小于该值 |
| `StopOnLinkLoss` | true | 循迹/自动是否因 PS2 掉线停车；手动始终停车 |

### 10.5 编码器闭环

| 参数 | 默认 | 调法 |
|---|---:|---|
| `MaxPulsesL/R` | 370 | 开环 100% 跑稳定后读 `SpeedL/SpeedR`，填入每个 50ms 周期的脉冲数；左右分别标定 |
| `EncoderSignL/R` | 1 | 前进时速度为负则改为 -1（需改 `config.go` 重新编译） |
| `Kp/Ki/Kd` | 500/800/0 | 先确认方向与满速；振荡先降 `Kp`/`Ki`，稳态误差再小幅加 `Ki`；`Kd` 默认 0 |
| `SlewLimit` | 30 | 起步过猛/电流冲击大时降低；太小会跟不上目标 |
| `MinPWM` | 5 | 电机不转的最小 PWM；按实车死区调整 |
| `StallPWM` | 60 | 堵转判定的 PWM 下限；太低会误判低速 |
| `StallCycles` | 20 | 连续无脉冲周期数；20 × 50ms ≈ 1s |

标定顺序：架起车轮 → `closedloop 0` 确认两轮同向 → `maxpulses` → 闭环 20%/50%/80% 调 `speedpid` → 落地复测。完整步骤与通过标准见 `docs/known-limitations.md` 第 3 节与 HW-13..HW-16。

调参建议顺序：先机械与舵机中位 → level 与手动手感 → 循迹 PID → 避障阈值/转向参数 → 编码器闭环（满速脉冲 → PID → 堵转）。每次只改一组参数并记录。

---

## 11. 常见问题

硬件类（OLED/I2C/PS2/超声波/舵机/电机/蓝牙）见 `docs/hardware.md` 第 10 节。固件层常见问题：

| 现象 | 排查 |
|---|---|
| 上电车辆不动 | 默认 `ready=false`；按 START 或 `ready 1` |
| `SetDrive` 返回 5（NotReady） | 不在 Link 模式；先 `mode 3` |
| Link 0.5s 后自动停 | 主机未按 ≤500ms 保活；用 `host/desktop` 或循环发送 |
| Stop 后遥测 mode 仍为 3 | 设计行为（Link + ready=false）；重新 `SetMode(3)` |
| 循迹车原地来回摆 | PID 过大或 `MaxTurnMax` 过大；降低 Kp/Kd，先确认循迹方向 |
| 循迹丢线后直行 | 设计行为（err=0）；无“丢线停车” |
| 自动避障不停 | 距离无效（>150ms 无新样本）或红外未触发；看 OLED `Dist` |
| 自动避障转不停 | 偏航未到角且时间未到；检查 IMU 安装/符号；临时 `UseYaw=false` |
| 遥测距离恒 0xFFFF | 超声波无回波/DWT 未启用；见硬件文档 |
| 手柄按键偶尔无反应 | 50ms 轮询 + 边沿检测，极短点按可能漏检；多按一次或改用 UART |
| 烧录后 Flash 超限 | 当前余量充足；仍应先用 `-size short` 检查，超限时降 OLED/遥测频率或裁剪功能 |
| 串口显示 `DWT FAIL/STALL` | 两车 DWT 不可用/停摆，进入失效保护；复位重试，仍失败检查时钟配置 |
| 前进时 `SpeedL/SpeedR` 为负 | `EncoderSign` 方向错误；先 `closedloop 0`，改符号后重新编译 |
| 闭环起步/低速顿挫 | 低速每周期脉冲少、分辨率有限；可降低 `MinPWM` 或提高 `MaxPulses` 标定精度 |
| 闭环速度跟不上或振荡 | 先确认 `maxpulses` 准确；振荡降 `Kp`/`Ki`，跟不上适当加 `Kp`，并检查 `SlewLimit` |
| 车辆突然停转且 `ready=0` | 可能触发堵转锁定；架空车轮检查是否卡死，`stop`/`closedloop 1` 或重新使能清除 |
| 闭环开启后上电突然转动 | 未标定方向/PID；首次烧录必须架起车轮或先 `closedloop 0` |

---

## 12. 关键代码段（带注释）

### 12.1 差速与阿克曼混控（`pkg/car/motion.go`）

```go
// ArcadeMix 差速混控：左 = 油门 + 转向，右 = 油门 - 转向。
func ArcadeMix(throttle, turn int16) (left, right int16) {
	return Clamp100(int32(throttle) + int32(turn)),
		Clamp100(int32(throttle) - int32(turn))
}

// AckermannMix 阿克曼混控：转向内侧轮降速，外侧轮保持。
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := Clamp100(int32(throttle))
	s := Clamp100(int32(turn))
	switch {
	case s > 0: // 右转：右轮是内侧，按 (100-s)% 降速
		return t, int16(int32(t) * int32(100-s) / 100)
	case s < 0: // 左转：左轮是内侧
		return int16(int32(t) * int32(100+s) / 100), t
	default:
		return t, t
	}
}
```

### 12.2 脉宽换算（`pkg/car/motion.go`）

```go
// ServoTurnPulse：-100..100 线性映射到舵机最小/最大脉宽。
func ServoTurnPulse(turn int16, cfg ServoConfig) int {
	t := int64(Clamp100(int32(turn)))
	return int(int64(cfg.MinPulseNs) +
		int64(cfg.MaxPulseNs-cfg.MinPulseNs)*(t+100)/200)
}

// PulseToTick：纳秒 -> PCA9685 比较值；先按通道范围夹紧，防止越界打坏舵机。
func PulseToTick(pulseNs int, cfg ServoConfig) uint32 {
	if cfg.TickResolution == 0 || cfg.PeriodUs <= 0 {
		return 0
	}
	if pulseNs < cfg.MinPulseNs {
		pulseNs = cfg.MinPulseNs
	}
	if pulseNs > cfg.MaxPulseNs {
		pulseNs = cfg.MaxPulseNs
	}
	tick := uint32(pulseNs/1000) * cfg.TickResolution / uint32(cfg.PeriodUs)
	if tick >= cfg.TickResolution {
		tick = cfg.TickResolution - 1
	}
	return tick
}
```

### 12.3 手动输出：level 只缩放一次（`pkg/car/mode.go`）

```go
func ManualOutput(stickY, stickX int16, obstacle bool, cfg ManualConfig) (throttle, turn int16) {
	level := cfg.Level
	if level < 0 { level = 0 }
	if level > 100 { level = 100 }
	// 油门随 level 缩放；转向只受 SteeringGainPct 影响，低速也能打方向。
	throttle = Clamp100(int32(stickY) * int32(level) / 100)
	turn = Clamp100(int32(stickX) * int32(cfg.SteeringGainPct) / 100)
	// 前方有障碍时限制前进油门（倒车不受限）。
	if obstacle && cfg.ObstacleThrottleCap > 0 && throttle > cfg.ObstacleThrottleCap {
		throttle = cfg.ObstacleThrottleCap
	}
	return throttle, turn
}
```

### 12.4 循迹转向与限幅（`pkg/car/control.go`）

```go
func TrackerTurn(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) int16 {
	if level < 0 { level = 0 }
	if level > 100 { level = 100 }
	turn := Clamp100(ctrl.Compute(0, err) / 1000) // PID 输出放大 1000 倍
	maxTurn := int16(int32(level) * int32(cfg.TurnPerLevel))
	if maxTurn < cfg.MaxTurnMin { maxTurn = cfg.MaxTurnMin }
	if maxTurn > cfg.MaxTurnMax { maxTurn = cfg.MaxTurnMax }
	if turn > maxTurn { turn = maxTurn }
	if turn < -maxTurn { turn = -maxTurn }
	return turn
}
```

### 12.5 避障选向（`pkg/car/avoid.go`）

```go
func ChooseDirection(dists [AvoidScanCount]int32, irLeft, irRight bool, cfg AvoidConfig) AvoidChoice {
	d := dists
	// 红外融合：触发侧的两个方向视为 0，禁止向障碍侧转。
	if irLeft { d[0], d[1] = 0, 0 }
	if irRight { d[2], d[3] = 0, 0 }

	best := 0
	for i := 1; i < AvoidScanCount; i++ {
		if d[i] > d[best] { best = i }
	}
	// 四面都小于阈值：180° 调头（默认向左）。
	if d[best] < cfg.ThresholdMM {
		return AvoidChoice{TurnLeft: true, TargetCentiDeg: 18000, TargetDeg: 180}
	}
	// 45° 与最优 90° 差距不大时优先 45°，避免过度转向。
	if best == 0 && d[1] >= d[0]-cfg.Prefer45HysteresisMM { best = 1 }
	if best == 3 && d[2] >= d[3]-cfg.Prefer45HysteresisMM { best = 2 }
	switch best {
	case 0: return AvoidChoice{TurnLeft: true, TargetCentiDeg: 9000, TargetDeg: 90}
	case 1: return AvoidChoice{TurnLeft: true, TargetCentiDeg: 4500, TargetDeg: 45}
	case 2: return AvoidChoice{TurnLeft: false, TargetCentiDeg: 4500, TargetDeg: 45}
	default: return AvoidChoice{TurnLeft: false, TargetCentiDeg: 9000, TargetDeg: 90}
	}
}
```

### 12.6 避障测量与转向结束（`pkg/car/avoid.go`）

```go
case AvoidMeasure:
	out.SonarAngle = a.currentScanAngle()
	got := false
	// 只接受扫描开始后的新样本；SampleSeq 变化说明拿到新距离。
	if in.SampleSeq != a.scanSeq && in.DistanceMM >= 0 {
		a.dists[a.angle] = in.DistanceMM
		got = true
	} else if in.NowMs-a.phaseMs >= a.cfg.MeasureTimeoutMs {
		a.dists[a.angle] = 999 // 无回波按“无遮挡”处理，避免卡死
		got = true
	}
	// ...
case AvoidTurn:
	out.TurnLeft = a.turnLeft
	out.Throttle, out.Turn = a.turnCommand()
	// 有 IMU 时按偏航到角结束；否则由 45/90/180 的时长兜底。
	if a.turnReached(in) || in.NowMs-a.phaseMs >= a.turnDurationMs() {
		a.state = AvoidSettleAfterTurn
		a.phaseMs = in.NowMs
		out.Throttle, out.Turn = 0, 0
	}
```

### 12.7 协议 CRC 与编码（`pkg/protocol/protocol.go`）

```go
func crc8Update(crc, b byte) byte {
	crc ^= b
	for i := 0; i < 8; i++ {
		if crc&0x80 != 0 {
			crc = (crc << 1) ^ 0x07
		} else {
			crc <<= 1
		}
	}
	return crc
}

func (p *Packet) Encode(dst []byte) int {
	if p.Len > MaxPayload { return 0 }
	n := FrameOverhead + int(p.Len)
	if len(dst) < n { return 0 }
	dst[0], dst[1] = Sync0, Sync1
	dst[2] = Version
	dst[3] = p.Type
	dst[4] = p.Dev
	dst[5] = p.Cmd
	dst[6] = p.Seq
	dst[7] = p.Len
	copy(dst[8:], p.Payload[:p.Len])
	dst[8+int(p.Len)] = packetCRC(*p) // CRC 覆盖 VER..PAYLOAD
	dst[9+int(p.Len)] = Tail
	return n
}
```

### 12.8 解析器重同步（`pkg/protocol/protocol.go`）

```go
case psLen:
	if b > MaxPayload { // LEN 越界：丢弃当前帧，重新找 AA 55
		p.reset(b)
		return Packet{}, false
	}
	p.pkt.Len = b
	// ...
case psTail:
	if b == Tail && p.crc == packetCRC(p.pkt) {
		pkt := p.pkt
		p.state = psSync0
		return pkt, true
	}
	p.reset(b) // 尾字节或 CRC 错误：从当前字节重新同步
```

### 12.9 主循环节拍（两车；`app/stm32/*/main.go`）

```go
ticker := dwt.NewTicker(10_000) // 10ms @72MHz，单位 µs
tick := 0
misses := 0
for {
	if !ticker.Tick() {
		misses++
		if misses > 1000 { // 约 1s 没拿到 tick：DWT 停摆
			a.failSafe("DWT STALL")
		}
		time.Sleep(time.Millisecond)
		continue
	}
	misses = 0
	now := time.Now() // 每个调度周期只取一次真实时间
	tick++
	a.handleUART(now)
	if tick%5 == 0 { // 50ms：PS2 + 超声波
		a.pollPS2()
		if d := ultrasonic.GetDistance(); d >= 0 {
			a.dist = d
			a.distSeq++
			a.lastDistTick = tick
			a.hub.UpdateMeasures(d, -1, -1, -1) // akeman
		}
		ultrasonic.Trigger()
	}
	if tick-a.lastDistTick > 15 { // >150ms 无新样本：距离无效
		a.dist = -1
	}
	if tick%2 == 0 { // 20ms：IMU + 控制（只设置速度目标）
		a.updateIMU()
		a.control(now)
	}
	if tick%5 == 0 { // 50ms：读编码器、跑速度环、写 L298N
		a.speedTick()
	}
	if tick%a.telemetryDiv == 0 { // 默认 100ms
		a.sendTelemetry()
	}
	if tick%25 == 0 { // 250ms
		a.draw()
	}
}
```

### 12.10 Link 超时与安全联锁（`app/stm32/akeman/main.go`）

```go
func (a *app) control(now time.Time) {
	if !a.ready { // 未使能：无条件停车，akeman 前轮回中
		a.throttle, a.turn = 0, 0
		a.stop()
		return
	}
	switch a.mode {
	case car.ModeManual:
		irL, irR := a.irState()
		a.throttle, a.turn = car.ManualOutput(a.stickY, a.stickX, irL || irR, car.ManualConfig{...})
		a.applyAckermann(a.throttle, a.turn)
		// ...
	case car.ModeLink:
		if now.Sub(a.lastLink) > a.cfg.LinkTimeout { // 500ms 无新控制命令
			a.mode = car.ModeManual
			a.ready = false
			a.throttle, a.turn = 0, 0
			a.clearLink()
			a.stop()
			return
		}
		a.throttle, a.turn = car.LinkOutput(a.linkThrottle, a.linkTurn)
		a.applyAckermann(a.throttle, a.turn)
		// ...
	default: // 内部模式非法：回 Manual 并停车
		a.mode = car.ModeManual
		a.ready = false
		a.throttle, a.turn = 0, 0
		a.stop()
	}
}
```

注意：`applyAckermann`/`ArcadeMix` 现在只调用 `a.speed.SetTarget(left, right)`，不再直接写 L298N；PWM 在 `speedTick()` 中产生。

### 12.11 速度环核心（`pkg/car/speed.go`）

```go
func (s *SpeedController) step(target int16, actual int32, ctrl *pid.Controller, stall *int, prev int16, maxPulses int32) int16 {
	if target == 0 {
		ctrl.Reset()
		*stall = 0
		return 0
	}
	setpoint := int32(target) * maxPulses / 100
	inc := ctrl.ComputeIncremental(setpoint, actual)
	out := int32(Clamp100(int32(target) + inc/1000)) // 前馈 + PID
	// 斜率限制：每 50ms 最多变化 SlewLimit
	if out > int32(prev)+int32(s.cfg.SlewLimit) {
		out = int32(prev) + int32(s.cfg.SlewLimit)
	}
	if out < int32(prev)-int32(s.cfg.SlewLimit) {
		out = int32(prev) - int32(s.cfg.SlewLimit)
	}
	out = int32(s.applyDeadzone(out)) // 抬到 ±MinPWM
	stallThreshold := maxPulses / 10
	if stallThreshold < 1 {
		stallThreshold = 1
	}
	// PWM 足够但脉冲远低于预期：累计堵转周期
	if abs32(out) >= int32(s.cfg.StallPWM) && abs32(actual) < stallThreshold {
		*stall++
	} else {
		*stall = 0
	}
	if *stall > s.cfg.StallCycles {
		return 0
	}
	return int16(out)
}
```

`Update()` 在启用闭环时对左右轮各调用一次 `step`；任一侧堵转计数超限即置 `locked=true` 并把两轮 PWM 清零。完整实现见文件本身。

---

## 13. 相关文档

- 需求与追溯矩阵：`docs/requirements.md`
- 字节级协议、金帧、Link 时序：`docs/protocol.md`
- 引脚、接线、舵机/编码器标定、故障排查：`docs/hardware.md`
- 构建/测试记录、实车清单模板：`docs/verification.md`
- 已知限制与待实车清单（权威）：`docs/known-limitations.md`
- 重构前问题与最终实现对照：`docs/analysis.md`
- 历史归档说明：`archive/README.md`
