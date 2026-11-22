# 04 — 逐行级实现审查（正式固件调用链）

> 范围：以 `app/stm32/akeman`、`app/stm32/arcade` 为根，覆盖正式 import 链上的相关实现。  
> 审查日期：2026-11-20；含本轮已落地修复。  
> 判定：✅合理 / ⚠️风险或债务 / ❌缺陷（已修或待拍板）

---

## 0. 本轮已修缺陷

| ID | 位置 | 问题 | 处理 |
|----|------|------|------|
| F1 | Arcade `UpdateCarState` | 转向舵机 `SetPulse` 被注释 | ✅ 已启用 |
| F2 | 两车 boot 日志 | 打 “TB6612FNG” 但类型为 `L298N` | ✅ 日志改为 L298N + 注释说明丝印兼容 |
| F3 | AkeMan 遥测 | `uart.Write` 静默注释 | ✅ 明确注释“刻意关闭” |
| F4 | AkeMan `UpdateCarState` | Manual 已 `*level/100` 后又 `*level/100` 双重衰减 | ✅ 去掉二次乘 level |
| F5 | 避障 `yawReached` | `&&`/`\|\|` 优先级可在关 yaw 时误判到达 | ✅ 加括号；顺带 `dist>=0` 才比阈值 |
| F6 | Arcade DWT 日志 | `Enabled.r\n` 缺 `\` | ✅ 已修 |
| F7 | 避障体积 | ~200 行状态机挤在 car.go | ✅ 拆到同包 `avoid.go` |

---

## 1. 入口：`app/stm32/akeman`

### 1.1 `car.go` — 常量与全局

| 块 | 做什么 | 判定 | 说明 |
|----|--------|------|------|
| 舵机常量别名 `servoctrl.*` | 入口可读本地名 | ✅ | 与共享库一致 |
| `pins = board.Akeman` + 本地别名 | 绑定 PCB 引脚 | ✅ | tracking5=PC1 |
| `driver/oled/servos/servoCtl/hub/mpu` | 运行时单例 | ✅ | TinyGo 下全局可接受 |
| `level`/`ready`/`operateMode` | 油门档位、使能、模式 | ✅ | ready 为安全联锁 |
| `Mode*` | 0..3 | ⚠️ | `ModeConfig` 未实现任何逻辑 |

### 1.2 `init` / `main` 初始化顺序

| 步骤 | 做什么 | 判定 | 风险 |
|------|--------|------|------|
| `DisableJTAG` | 释放 PA15/PB3/PB4 | ✅ | 必须在循迹脚使用前 |
| UART1 115200 + LED | 调试与指示 | ✅ | |
| sleep 1s + LED 闪 | 上电稳定/视觉确认 | ✅ | |
| `dwt.Enable` | 周期计数延时 | ✅ | PS2/超声波硬依赖 |
| `go uartReceiverTask` | 协议收包协程 | ⚠️ | 与主循环并发写舵机，无锁 |
| I2C1 100kHz PB6/7 | 总线 | ✅ | AkeMan 故意偏低（挂 MPU） |
| MPU New→SetYawAxisY→2s→Calibrate | 偏航积分 | ⚠️ | 校准失败仍继续；`New` 内 `println("err", err)` 粗糙 |
| `NewL298N(TIM4,…)` + Stop | 电机 | ✅ | PWM 周期 `Period100Hz` 名实不符（见 motor） |
| `NewHardwareEncoder(3/2,…)` | TIM3/TIM2 正交 | ⚠️ | 仅 OLED 显示，未闭环速度 |
| PCA9685 + `servoctrl.New` | 舵机 | ✅ | |
| OLED 0x3C | 显示 | ✅ | 未 RecoverI2C（Arcade 有） |
| ultrasonic Register+Trigger | 测距 | ✅ | 需 DWT |
| SensorHub + IR 中断 | 掩码 | ✅ | ActiveLow=1 |
| Tracker + PID(300,0,800) | 循迹 | ✅ | Kd=800 偏猛，可能抖 |
| PS2 + InitJoyStack | 手柄 | ⚠️ | 失败仍进入主循环 |
| 多 Ticker select | 调度 | ✅ | 见主循环 |

### 1.3 主循环 `select`

| case | 周期 | 做什么 | 判定 |
|------|------|--------|------|
| ticker | 100ms | OLED；构造遥测但不 TX；读编码器显示 | ✅ 遥测关闭已文档化 |
| avoidTicker | 50ms | 读距+mask；`handleModeAuto`；复位预触发 | ✅ |
| 预触发（循环顶） | 距下次 avoid ≤47ms | `ultrasonic.Trigger` | ✅ 与状态机解耦好 |
| ps2Ticker | 50ms | handlePS2 + handModeManual | ✅ |
| trackerTicker | 10ms | handleModeTracker | ✅ |
| mpuTicker | 100ms | Update；偶发 println | ⚠️ 串口刷屏占 CPU |

### 1.4 模式处理函数

| 函数 | 做什么 | 判定 | 建议 |
|------|--------|------|------|
| `handlePS2` | 连线、切模式、toggle ready、调 level | ✅ | SELECT 关 ready 被注释 → 与 Arcade 不一致（待拍板） |
| `handModeManual` | 摇杆→油门/转向；IR 限速 30；LY 控超声波舵机 | ✅ | 限速只砍前进油门，不刹停 |
| `handleModeTracker` | 误差→PID→turn 限幅；throttle=level | ✅ | |
| `UpdateCarState` | 舵机脉宽(+50µs) + 内侧轮减速差速 | ✅（已去双重 level） | 与 Arcade 算法仍不同（有意） |
| `uartReceiverTask` | 解析 DevServo SetAngle | ⚠️ | Payload 用 `Uint32` 读角度；Arcade 用 `Uint16` — **协议不一致**（待拍板统一） |
| `InitJoyStack` | 最多 6 次 ConfigGamepad | ✅ | 无手柄仍可跑 |

### 1.5 `avoid.go` — 避障状态机

| 状态/函数 | 做什么 | 判定 |
|-----------|--------|------|
| `avoidNone` 巡航 | 超声波舵机回中；前进 level；距/IR 触发 stop | ✅ 现要求 `dist>=0` |
| `avoidStop→ScanServo→Wait→Measure×4` | 四向扫描 | ⚠️ Settle 500ms×4 偏慢；`avoidScanTrigger/WaitMeas` 死状态几乎不进 |
| `avoidChoose` | IR 清零左右侧距离；选最大距；不够则 180° | ✅ |
| `avoidArcTurn` / `Turn180` | 坦克或弧线；时间或 yaw 结束 | ✅ 括号已修 |
| `DoTankTurn` | 打满舵机+对转轮 | ⚠️ 注释写“回正”但代码打满；与注释矛盾（已改注释） |
| `AvoidTurnUseTank=true` | 编译期开关 | ✅ |

**拆文件结论：** 合理。同包 `avoid.go` 降低 `car.go` 噪音，无额外抽象成本。

---

## 2. 入口：`app/stm32/arcade`

| 块 | 判定 | 说明 |
|----|------|------|
| 默认 `ModeTracker` | ✅ | 产品定位循迹车 |
| I2C 400kHz + `RecoverI2C` | ✅ | 无 MPU 可更快；恢复总线合理 |
| IR Register 注释掉 | ⚠️ | 掩码恒 0；OLED OL/OR 无意义 |
| 遥测 `uart.Write(Serialize)` | ✅ | 与 AkeMan 相反策略 |
| Manual 无超声波舵机摇杆 | ⚠️ | 能力弱于 AkeMan |
| `UpdateCarState` 现启用转向舵机 | ✅ | 无 +50µs 偏置（两车机械中位可能不同） |
| 无 Auto / 无 MPU / 无编码器 | ✅ | 范围明确 |
| `bluetooth` 全局未用 | ⚠️ | 死字段 |
| Enc* 引脚别名未用 | ⚠️ | 可删或留给未来 |

---

## 3. 共享库审查

### 3.1 `pkg/board/pcbv2.go`

| 项 | 判定 | 说明 |
|----|------|------|
| `Pins` 结构 + Akeman/Arcade | ✅ | tracking5 分叉正确 |
| `MotorPWMTimer=TIM4` | ✅ | 与 PB8/PB9 匹配 |
| UART `*machine.UART` | ✅ | TinyGo 必需 |

### 3.2 `pkg/servoctrl/servo.go`

| 项 | 判定 | 说明 |
|----|------|------|
| 脉宽→tick：`us*4096/20000` | ✅ | 标准 PCA9685 |
| `TurnPulseFromStick` + offset | ✅ | AkeMan +50µs / Arcade 0 |
| `SetFromStick` 全行程 vs Turn 限幅 | ✅ | 超声波舵机全行程，转向限 60–120° |
| `New` 持有 `*pca9685.Dev` | ✅ | 避免拷贝陷阱 |

### 3.3 `sensor/motor/l298n.go`

| 项 | 判定 | 说明 |
|----|------|------|
| 类型名 `L298N` | ⚠️ | 硬件可能是 TB6612；接口兼容则保留类型，日志已对齐代码 |
| `Period100Hz = 10_000_000` | ❌/⚠️ | 注释写 100Hz，但 TinyGo `Period` 单位为 ns → 10ms=100Hz 正确；注释又写“设为 1000Hz”自相矛盾 |
| `SetArcadeDrive` | ✅ | L=th+tu, R=th-tu |
| `SetSingleMotor` clamp 到 ±99 | ⚠️ | 永不达 100；`0xFFFF` 哨兵怪异未使用 |
| 方向脚 + PWM | ✅ | 经典 H 桥/TB6612 用法 |

**建议（待拍板）：** 保持 `L298N` 类型；若用户确认丝印 TB6612，可 `type Driver = L298N` 别名或改名但不改寄存器逻辑。PWM 频率注释改为“100Hz（Period=10ms）”或改 Period 为 1ms（1kHz）——需台架听噪声后再定。

### 3.4 `sensor/motor/motor.go` + `spec.go`

| 项 | 判定 | 说明 |
|----|------|------|
| `Controller` PID+堵转 | ✅ 实现完整 | **正式两入口未使用** |
| Spec JBG520/TT | ✅ | 供未来闭环 |

### 3.5 `sensor/ultrasonic/hcsr04.go`

| 项 | 判定 | 说明 |
|----|------|------|
| Echo 双边沿 + DWT | ✅ | |
| `GetDistance` 一次性消费 `hasNewData` | ✅ | -1=无新数据 |
| Trigger 10µs 高脉冲 | ✅ | |
| 默认 PB12/13 被 Register 覆盖 | ✅ | |
| `startCycle` 非 atomic | ⚠️ | ISR 与 Trigger 竞态（低概率） |

### 3.6 `sensor/tracking/track.go`

| 项 | 判定 | 说明 |
|----|------|------|
| 权重 `200-i*100` → 200,100,0,-100,-200 | ✅ | 中心对称 |
| 全白返回 0 | ⚠️ | 丢线不“记忆”上次方向（记忆代码被注释） |
| Active = `!Get()`（低有效） | ✅ | 与上拉一致 |

### 3.7 `pkg/device/sensor_hub.go`

| 项 | 判定 | 说明 |
|----|------|------|
| 中断 Toggle + atomic mask | ✅ | |
| `StormWindow` 常量未用 | ⚠️ | 预留防抖未实现 |
| `UpdateSystemState` 空函数 | ⚠️ | |
| Snapshot 打包遥测 | ✅ | |

### 3.8 `pkg/ioctrl`

| 项 | 判定 | 说明 |
|----|------|------|
| 22B 帧 Magic/XOR/EOF | ✅ | |
| Parser 状态机 | ✅ | |
| Telemetry Magic1Resp | ✅ | |
| 两车 Servo 角度宽度 Uint16 vs Uint32 | ❌ | **待统一** |

### 3.9 `pkg/remote/playstation.go`

| 项 | 判定 | 说明 |
|----|------|------|
| bitbang + DWT 延时 | ✅ | |
| `GetStick` 死区 + 映射到约 ±90 | ⚠️ | 注释写 ±100，公式 `*90/128` 实际约 ±90 |
| `Button` 低有效掩码 | ✅ | |
| 1.5s 重配 | ✅ | |

### 3.10 `pkg/pid`

| 项 | 判定 | 说明 |
|----|------|------|
| 位置式 `Compute` 系数×1000 | ✅ | 循迹用 |
| 增量式供 motor.Controller | ✅ | 入口未用 |
| `maxIntegral` 默认 0 | ⚠️ | 若未 `SetMaxIntegral`，积分恒被夹到 0 |

### 3.11 `pkg/encoder/hardware.go`

| 项 | 判定 | 说明 |
|----|------|------|
| TIM 编码器模式 3（4 倍频） | ✅ | |
| `Get` 差分计数 | ✅ | |
| 与 PWM TIM4 分离（用 TIM2/3） | ✅ | |

### 3.12 `pkg/display/oled.go`

| 项 | 判定 | 说明 |
|----|------|------|
| ssd1306 + proggy 字体 | ✅ | |
| `RecoverI2C` 9 时钟 | ✅ | Arcade 用 |
| 每 100ms Clear+整屏刷 | ⚠️ | 带宽大；可局部刷新 |

### 3.13 `pkg/dwt` / `pkg/tool`

| 项 | 判定 | 说明 |
|----|------|------|
| CYCCNT Enable/Delay | ✅ | |
| `DisableJTAG` 保留 SWD | ✅ | |
| `Itoa` 仅正数 | ⚠️ | 负 mode 不会出现 |

### 3.14 `sensor/mpu6050`

| 项 | 判定 | 说明 |
|----|------|------|
| 陀螺积分 yaw + 死区 | ✅ | |
| 垂直安装 Y 轴 | ✅ | |
| 未用软件四元数路径于入口 | ✅ YAGNI | |
| 校准期间阻塞 2s+采样 | ✅ 可接受 | |

---

## 4. 风险总表（含争议待拍板）

| # | 议题 | 建议 |
|---|------|------|
| P1 | 两车 UART 舵机角度 Payload Uint16 vs Uint32 | 统一为 Uint16 或文档规定大端 4B |
| P2 | AkeMan SELECT 不关 ready；Arcade 用 SELECT | 统一安全策略 |
| P3 | 电机 PWM 100Hz vs 注释 1kHz；是否改 1kHz | 台架听噪声后改 Period |
| P4 | 是否确认硬件 TB6612 并重命名类型 | 有实物丝印证据再改名 |
| P5 | AkeMan 是否启用遥测 TX | 用户已定：保持注释关闭 |
| P6 | Arcade 是否注册 IR | 硬件接上再开 |
| P7 | 循迹丢线是否恢复“记忆方向” | 产品需求决定 |
| P8 | 编码器闭环（`motor.Controller`）是否接入 AkeMan | 大功能，需单独需求 |

---

## 5. 结论

正式路径整体结构清晰：板级引脚/舵机已共享，应用差异留在入口合理。主要实质问题是 **双重 level（已修）**、**yaw 条件优先级（已修）**、**协议字段宽度不一致（待拍板）**、**电机命名/PWM 注释混乱（日志已对齐代码）**。AkeMan 避障拆到 `avoid.go` 合理；不必再抽独立 package。
