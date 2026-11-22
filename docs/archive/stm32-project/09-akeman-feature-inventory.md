# 09 — AkeMan 已实现功能清单（重写对照基线）

> 入口（重写前）：`app/stm32/akeman/_bak/{car,avoid}.go.pre-rewrite-20261120`  
> 入口（重写后）：见 `10-akeman-rewrite-design.md` 与 `app/stm32/akeman/*.go`  
> 目的：重写对照基线（历史功能与缺陷清单）。  
> 状态图例：**已实现并接线** / **半成品或刻意关闭** / **仅定义未用** / **已知缺陷风险**

---

## 1. 一句话产品画像

AkeMan 是 PCB V2 + STM32F103C8T6 的**全功能小车固件**：PS2 遥控三模式（手动 / 循迹 / 自动避障），带前轮转向舵机、超声波云台、双红外、5 路循迹、MPU 偏航、左右编码器显示、OLED 调试屏、UART 协议收舵机角（遥测发送关闭）。

---

## 2. 硬件能力（已接线使用）

| 模块 | 实现位置 | 状态 |
|------|----------|------|
| 关 JTAG 留 SWD | `tool.DisableJTAG` | 已实现 |
| UART1 115200 日志 | `machine.UART1` | 已实现 |
| 板载 LED 启动闪 + 连手柄灭 | LED | 已实现 |
| DWT 周期计数 | `dwt.Enable` | 已实现（PS2/超声依赖） |
| I2C1 100kHz PB6/7 | 主初始化 | 已实现（未 RecoverI2C） |
| MPU6050 偏航积分 | `sensor/mpu6050`，Y 轴，开机校准 | 已实现；用于显示 + 避障结束角 |
| 双电机 L298N 抽象 TIM4 | `motor.NewL298N` | 已实现（开环，无速度 PID） |
| 左右硬件正交编码器 | TIM3 / TIM2 | **仅 OLED 显示**，未闭环 |
| PCA9685 双舵机 | ch0 转向 / ch1 超声波 | 已实现 |
| OLED 128×64 | `pkg/display` 阻塞刷屏 | 已实现（非 oleddma） |
| HC-SR04 + 预触发 | `ultrasonic` + 主循环 | 已实现 |
| 双路红外避障 | SensorHub 中断 ActiveLow | 已实现 |
| 5 路循迹 | `tracking.Tracker` | 已实现 |
| PS2 手柄 | `pkg/remote` | 已实现 |

---

## 3. 运行模式与操控

### 3.1 全局联锁

| 功能 | 说明 | 状态 |
|------|------|------|
| `ready` | false 时电机强制停；START **切换** | 已实现 |
| `level` 0..90 步进 10 | △+/×−；R1/R2 清零 | 已实现 |
| 断连停车 | `ReadGamepad` 失败 → conn=0，油门中位停 | 已实现 |
| SELECT 关 ready | 代码注释掉 | **半成品** |
| `ModeConfig` | 枚举存在 | **仅定义未用** |

### 3.2 模式切换（需手柄连接）

| 按键 | 模式 |
|------|------|
| L1 | Manual |
| L2 | Tracker |
| SQUARE | Auto |

默认上电：`ModeManual`，`ready=false`，`level=0`。

### 3.3 ModeManual（手动）

| 功能 | 细节 | 状态 |
|------|------|------|
| 右摇杆 Y（取反）→ 油门 | `× level/100` | 已实现 |
| 左摇杆 X → 转向 | `× level/100`；驱动前轮舵机 + 内侧轮减速 | 已实现 |
| 左摇杆 Y → 超声波云台 | 全行程脉宽 | 已实现 |
| IR 限速 | 任一红外触发且油门>30 → 砍到 30 | 已实现（不刹停） |

底盘：`UpdateCarState` = 转向舵机（+50µs 偏置）+ `SetSpeed` 内侧减速（非 ArcadeDrive 混控）。

### 3.4 ModeTracker（循迹）

| 功能 | 细节 | 状态 |
|------|------|------|
| 10ms PID | Kp=300 Ki=0 Kd=800，maxI=1e5 | 已实现 |
| 误差 | 5 路权重均值 | 已实现 |
| 油门 | `throttle = level` | 已实现 |
| 转向限幅 | `maxTurn = clamp(level*2, 30, 100)` | 已实现 |
| 丢线 | 全白误差=0（无记忆方向） | 已实现；记忆代码在库内注释 |

### 3.5 ModeAuto（自动避障）— `avoid.go`

| 功能 | 细节 | 状态 |
|------|------|------|
| 巡航 | 超声波舵机回正；前进 `level`；中位转向 | 已实现 |
| 触发 | `0≤dist<350mm` **或** IR 左/右 | 已实现 |
| 断连复位 FSM | conn=0 → avoidNone | 已实现 |
| 停车 → 四向扫描 | 左90/左45/右45/右90；每向 Settle 500ms | 已实现 |
| 超声波机械偏置 | `UltrasonicAngleShift=90` | 已实现 |
| IR 融合选向 | 左侧有障清零左两距；右侧同理 | 已实现 |
| 选最大距离方向 | 仍都近 → 180° 调头 | 已实现 |
| 坦克转向（默认） | 打满舵机 + 轮对转 50% | 已实现 |
| 弧线转向（编译开关） | `AvoidTurnUseTank=false` | 已实现可选 |
| 结束条件 | 时间 **或** MPU 偏航达标 | 已实现（`UseYawToEndAvoidTurn`） |
| 预触发测距 | 50ms 环前 47ms Trigger | 已实现 |

辅助函数：`TurnFromYawError`、`YawDeltaCentiDeg`、`DoTankTurn`、`setSteeringCenter`（后者几乎未真正调用）。

---

## 4. 人机与通信

| 功能 | 状态 |
|------|------|
| OLED 8 行调试：模式/conn/ready/距/IR/油门/转向/yaw/level/循迹脚/PID/编码器 | 已实现 |
| UART 文本 boot + MPU 周期性 println | 已实现 |
| UART 收包设舵机角（DevServo SetAngle，Payload u32） | 已实现 |
| UART 遥测周期发送 | **刻意关闭**（包会构造） |
| 上位机 Motor/超声命令 | **协议有定义，固件未处理** |
| 手柄握手 InitJoyStack 最多 6 次 | 已实现；失败仍进主循环 |

---

## 5. 调度架构（已实现）

| Ticker | 周期 | 职责 |
|--------|------|------|
| 预触发 | 相对 avoid 提前 47ms | 超声 Trigger |
| avoid | 50ms | 读距 + Auto |
| PS2 | 50ms | 手柄 + Manual |
| Tracker | 10ms | 循迹 |
| UI/遥测 | 100ms | OLED（+构造遥测包） |
| MPU | 100ms | 积分偏航 |

并发：`go uartReceiverTask` 与主循环无锁共写舵机。

---

## 6. 明确「未做 / 半成品」（重写时要决策）

1. **速度闭环**：`motor.Controller` + 编码器 PID 未接入；编码器只显示。  
2. **ModeConfig**：无逻辑。  
3. **遥测 TX**：关闭。  
4. **SELECT 关 ready**：注释。  
5. **循迹丢线记忆**：库内注释，未启用。  
6. **OLED DMA / i2cbus**：仓库另有方案，AkeMan **仍用阻塞 `pkg/display`**。  
7. **I2C Recover**：Arcade 有，AkeMan 注释掉。  
8. **航向保持巡航**：有 `TurnFromYawError` 工具，Manual/巡航未用闭环保向。  
9. **避障遗留态** `avoidScanTrigger/WaitMeas`：现行路径基本不进。

---

## 7. 已知逻辑/实现风险（重写动机）

（详细审查见 `04-line-by-line-review.md`；此处列与 AkeMan 直接相关的）

| 风险 | 说明 |
|------|------|
| I2C 总线争用 | OLED 阻塞刷屏拖住舵机/MPU；无 i2cbus 优先级 |
| UART 与主循环抢舵机 | 无锁 |
| 协议角度宽度 | AkeMan Uint32 vs Arcade Uint16 |
| 默认 level=0 | 进 Manual/Tracker/Auto 先不走，需先加档 |
| 坦克注释 vs 行为 | 注释「回正」实际打满舵机 |
| 扫描慢 | 4×500ms Settle，避障反应偏钝 |
| MPU 校准失败无中止 | 仍进主循环 |
| 无手柄仍跑 | 仅 Auto/Manual 受限 |

---

## 8. 重写建议验收切片（按功能）

后续重写可按模块验收，不必一次到位：

1. 板级启动 + ready/level/模式切换 + Manual 底盘  
2. Tracker PID  
3. 超声预触发 + IR + Auto FSM  
4. MPU 偏航结束转弯  
5. OLED（建议接 oleddma + i2cbus）  
6. UART 协议（统一宽度；遥测是否开启另定）  
7. （可选）编码器速度闭环  

---

## 9. 源文件地图

| 文件 | 职责 |
|------|------|
| `app/stm32/akeman/car.go` | 启动、主循环、Manual/Tracker、底盘、UART RX、OLED |
| `app/stm32/akeman/avoid.go` | Auto 避障 FSM 与常量 |
| `pkg/board.Akeman` | 引脚 |
| `pkg/servoctrl` | 舵机脉宽 |
| `sensor/*`、`pkg/remote`、`pkg/device`、`pkg/ioctrl`… | 驱动与协议 |
