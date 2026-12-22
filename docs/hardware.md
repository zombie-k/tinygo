# 硬件说明（AkeMan / Arcade PCB V2）

- 日期：2026-12-20（双车终极收口 + PCA9685 通道表收归 `board.PCB` 后同步）
- MCU：STM32F103C8T6（Blue Pill，64KB Flash / 20KB RAM）
- 引脚与舵机通道真相：`firmware/board/board.go`（唯一主表 `board.PCB`，兼容别名 `board.Akeman`）
- 本文状态：与当前代码核对；**实车接线/电气未逐项验证**

> 旧副本 `legacy/pkg/board/pcbv2.go` 只是历史归档，**不是**生产路径；
> 修改引脚/接线时只改 `firmware/board`，并同步本文。

---

## 1. 双车配置差异总览

全仓收口为两套全功能固件，共用同一 PCB V2 家族、同一 MCU 与 `board.PCB` 引脚/舵机通道表，通过编译期常量 `control.Caps` 静态裁剪；唯一核心差异为是否启用前轮转向舵机（`CAP_STEER_SERVO`）与默认转向策略：

| 项目 | AkeMan (`firmware/app/akeman`) | Arcade (`firmware/app/arcade`) |
|------|-------------------------------|-------------------------------|
| Tracking5 | **PC14**（启用 5 路循迹） | **PC14**（启用 5 路循迹） |
| 前向 IR | 左 PC15 / 右 PB1，启用 | 左 PC15 / 右 PB1，启用 |
| MPU6050 | I2C1 `0x68`，启用 | I2C1 `0x68`，启用（含巡航航向保持 PID） |
| 编码器 TIM2/3 | 启用（默认闭环 `Enabled=true`） | 启用（默认闭环 `Enabled=true`；无编码器底盘可经 `CMD_CHASSIS_SET_CLOSED_LOOP(0)` 动态切开环） |
| PCA9685 ch0 | **前轮转向舵机**（`CAP_STEER_SERVO`） | **不使用**（`TurnPulseUs` 等编译期 DCE 裁剪） |
| PCA9685 ch1 | **超声扫描舵机**（`CAP_SONAR_SERVO`） | **超声扫描舵机**（`CAP_SONAR_SERVO`） |
| PCA9685 ch2 | **二维云台水平轴 Yaw**（`CAP_GIMBAL`，`10–170°`，`YAW_INVERT=true`） | **二维云台水平轴 Yaw**（同左） |
| PCA9685 ch3 | **二维云台俯仰轴 Pitch**（`CAP_GIMBAL`，`15–175°`，默认居中 `80°`） | **二维云台俯仰轴 Pitch**（同左） |
| 默认模式 / 转向策略 | `MODE_RC` / `STEER_ACKERMANN`（RC 静止可按 `R2` 切 `STEER_ARCADE`） | `MODE_RC` / `STEER_ARCADE`（差速） |
| Auto 避障 / 视觉跟随 | 均支持（`CAP_AUTO_AVOID` + `MODE_OFFBOARD + CAP_GIMBAL`） | 均支持（`CAP_AUTO_AVOID` + `MODE_OFFBOARD + CAP_GIMBAL`） |

其余引脚、电机、超声、PS2、OLED、I2C、UART 完全相同。视觉跟随已回归为任意车型的 `MODE_OFFBOARD + CAP_GIMBAL` 组合能力，不再维护独立 `follow` 固件。

## 2. MCU、调试与启动指示

| 项目 | 说明 |
|------|------|
| MCU | STM32F103C8T6，Cortex-M3，统一 4KB 栈 `targets/bluepill-4k.json` |
| 主频 | TinyGo bluepill 默认（通常 72MHz）；DWT 依赖 `machine.CPUFrequency()` |
| Flash/RAM | 64KB / 20KB；双车最新 `-size short` 实测与余量见唯一真相源 [`verification.md`](verification.md)（另 OLED 堆约 2.1KB） |
| SWD | PA13（SWDIO）/ PA14（SWCLK）保留；固件启动关闭 JTAG |
| JTAG 释放 | `board.DisableJTAG()` 把 SWJ_CFG 设为 `010`（关 JTAG、留 SWD），释放 **PA15/PB3/PB4** 给 Tracking1/2/3 |
| 板载 LED | `machine.LED` = PC13，输出；Blue Pill 板载 LED 通常低电平点亮。启动等待 1s 后翻转 6 次（约 600ms） |
| 串口日志 | UART1 115200，上电打印固件名/DWT/PS2/MPU 状态 |

**为什么必须关 JTAG**：Tracking1=PA15（JTDI）、Tracking2=PB3（JTDO）、
Tracking3=PB4（NJTRST）复位后默认是 JTAG 功能；不关 JTAG 就读不到这三路
循迹，表现为“中间/左侧传感器永远无效”。

## 3. 完整引脚表

### 3.1 两车共用

| 功能 | 引脚 | 模式/复用 | 说明 |
|------|------|-----------|------|
| UART1 TX | PA9 | 复用 AF | 115200 8N1，TTL |
| UART1 RX | PA10 | 复用 AF | 同上 |
| LED | PC13 | 输出 | `machine.LED` |
| 电机 PWM A（左） | PB8 | TIM4_CH3 | `MotorPWMTimer = TIM4`；TB6612 默认 20kHz（须 TinyGo 节拍补丁 TIM4→TIM1） |
| 电机 PWM B（右） | PB9 | TIM4_CH4 | 同上 |
| 左电机方向 AIN1 | PB14 | 输出 | `motor.NewTB6612(motor.Config{...})`（以 `firmware/board/board.go` 为准） |
| 左电机方向 AIN2 | PB15 | 输出 | IN1=1/IN2=0 正转，0/1 反转，0/0 滑行，1/1 刹车 |
| 右电机方向 BIN1 | PB13 | 输出 | 同上 |
| 右电机方向 BIN2 | PB12 | 输出 | 同上 |
| TB6612 STBY（可选） | PB0 | 输出（高有效） | PCB 默认 STBY 硬件上拉，`motorHasSTBY=false` 不配置 |
| 左编码器 A | PA0 | TIM2_CH1，输入上拉 | 4 倍频（以 `firmware/board/board.go` 为准） |
| 左编码器 B | PA1 | TIM2_CH2，输入上拉 | 4 倍频 |
| 右编码器 A | PA6 | TIM3_CH1，输入上拉 | 4 倍频 |
| 右编码器 B | PA7 | TIM3_CH2，输入上拉 | 4 倍频 |
| 超声 Trig | PB10 | 输出 | HC-SR04 触发：2µs 低 + 10µs 高 |
| 超声 Echo | PB11 | 输入下拉 | 回波上升/下降沿中断，DWT 测宽 |
| PS2 CLK | PA5 | 输出 | 软件 SPI 时钟 |
| PS2 SEL/ATT | PA4 | 输出 | 低有效片选 |
| PS2 CMD | PA3 | 输出 | 主机→手柄 |
| PS2 DAT | PA2 | 输入上拉 | 手柄→主机 |
| 循迹 T1 | PA15 | 输入上拉 | 低有效；JTDI，需关 JTAG |
| 循迹 T2 | PB3 | 输入上拉 | 低有效；JTDO |
| 循迹 T3 | PB4 | 输入上拉 | 低有效；NJTRST |
| 循迹 T4 | PB5 | 输入上拉 | 低有效 |
| I2C1 SCL | PB6 | 复用 AF，400kHz | OLED/PCA9685/MPU6050 共用 |
| I2C1 SDA | PB7 | 复用 AF，400kHz | 需上拉、共地 |

### 3.2 车特异与 PCA9685 统一舵机通道表（`board.PCB` 单一真相源）

| 功能 | AkeMan | Arcade | 说明 |
|------|--------|--------|------|
| 循迹 T5 | **PC14** | **PC14** | 低有效、上拉；两车同一自研 PCB，引脚一致 |
| 前向 IR 左 / 右 | PC15 / PB1 | PC15 / PB1 | 输入上拉、低有效；两车均 50ms 轮询（未接模块时因内部上拉恒读无障碍） |
| MPU6050 | I2C1 `0x68` | I2C1 `0x68` | 两车均启用；未接模块时自动降级 `IMUOK=false` 退回时间兜底 |
| PCA9685 **ch0** (`SteerServoChan`) | **前轮转向舵机** | 不使用（DCE 裁剪） | 仅 AkeMan（`CAP_STEER_SERVO`）；1.166–1.833ms + trim `+50µs` |
| PCA9685 **ch1** (`SonarServoChan`) | **超声扫描舵机** | **超声扫描舵机** | 两车共用；`0..180°`，中位 `90°` + trim `+50µs` |
| PCA9685 **ch2** (`GimbalYawChan`) | **云台水平轴 Yaw** | **云台水平轴 Yaw** | 两车共用（`CAP_GIMBAL`）；行程 `[10°, 170°]`，`YAW_INVERT=true`，居中 `90°` |
| PCA9685 **ch3** (`GimbalPitchChan`) | **云台俯仰轴 Pitch** | **云台俯仰轴 Pitch** | 两车共用（`CAP_GIMBAL`）；行程 `[15°, 175°]`，居中 `80°` |

注意：四路舵机通道号统一定义在 `firmware/board/board.go` 的 `board.PCB` 中（旧示例残留的 ch14/ch15 已彻底清理）；四路执行器缓存与协议命令严格分离，互不覆盖。

## 4. I2C1 总线

| 项目 | 值 |
|------|----|
| 引脚 | SCL=PB6，SDA=PB7 |
| 频率 | 400kHz（`firmware/internal/apprun/i2c_stm32.go` `InitI2C1` 配置） |
| 地址（7 位） | SSD1306 OLED `0x3C`；PCA9685 `0x40`；MPU6050 `0x68`（两车共用） |
| 上拉 | 必须有上拉（板载或外置，常见 4.7kΩ 到 3.3V）；所有器件共地 |
| 所有者 | 只有主循环访问；RX goroutine 不碰 I2C |
| 事务上限 | OLED 整帧 `0x40+1024B`（DMA，约 23ms @400kHz）、PCA 写入 4B、MPU 突发读 14B |
| DMA/中断 | I2C1_TX 使用 **DMA1_Channel6**；DMA 在途时其他 I2C 事务必须跳过（`hw.i2cBusy()`） |

### 4.1 OLED（SSD1306 128×64，0x3C）

- 上电初始化前先 `oled.RecoverI2C(PB6, PB7)` 发 9 个时钟 + STOP，解除上一次
  传输中途复位导致的 SDA 死锁。
- 初始化：显示关闭、**水平寻址**（`0x20 0x00`）、列 0..127（`0x21`）、
  页 0..7（`0x22`）、时钟、multiplex 64、偏移 0、起始行 0、电荷泵、段重映射、
  COM 扫描、对比度、预充电、VCOMH、显示 RAM、正常极性、开显示。
- 每帧先用 `0x00` 控制字节重发列 0..127/页 0..7 窗口，再发 `0x40` + 1024
  字节显存；水平寻址自动从页 0 走到页 7；400kHz 下约 23ms。DMA1_Channel6 从内存搬到 I2C1_DR，启动后立即
  返回；`Busy()` 轮询 TC 并等 BTF 后发 STOP。
- DMA 不可用/启动失败/启动后 **100ms 墙钟**仍未完成时，abort DMA 并丢弃本帧（STM32F103 不回退 23ms 阻塞传输，避免拖垮 10ms 主循环）；250ms 全屏重绘，50ms 最小刷新间隔；连续 5 次失败/超时自动关闭显示。
- **总线互斥**：DMA 在途时 PCA9685 的 `SetPulse/SetAngle` 与 MPU6050
  `Update()` 必须由 `hw.i2cBusy()` 拦截并跳过本拍；否则会与 DMA 抢
  I2C1。`FlushPage` 仅保留为调试/回退路径。

### 4.2 PCA9685（0x40）

- 输出 50Hz（周期 20ms）；12 位分辨率；通道映射单一真相源在 `board.PCB`：
  - **ch0**：前轮转向舵机（仅 AkeMan `CAP_STEER_SERVO` 生效；Arcade 裁剪不使用）。
  - **ch1**：超声扫描舵机（两车共用）。
  - **ch2**：二维云台水平轴 Yaw（两车共用）。
  - **ch3**：二维云台俯仰轴 Pitch（两车共用）。
- 逻辑电源按模块要求（3.3V 或 5V），必须与 MCU 的 I2C 电平兼容；舵机
  电源 V+ 用 5V。**不要从 MCU 3.3V 直接给舵机供电**。
- 脉宽→tick：`tick = (pulseNs/1000) * 4096 / 20000`，即 `µs*4096/20000`，
  最大 4095；`SetPulse` 先夹到 0.5–2.5ms。

### 4.3 MPU6050（0x68，两车共用）

- 一次突发读 14B：加速度 X/Y/Z、温度、陀螺 X/Y/Z。
- 驱动选择 yaw 轴与符号：当前 `SetYawAxis(YawAxisY, 1)`；`cfg.YawSign`
  只在控制层应用一次（避免双重取反）。
- 启动先 `Update()` 探测；健康才阻塞 2s 等静止并 `Calibrate()`（256 个
  样本平均零偏）。只有校准成功才锁存 `IMUOK` 可信。
- 无 MPU/未校准：`IMUOK=false`，Auto 转向只用时间兜底。

## 5. UART1

| 项目 | 值 |
|------|----|
| 引脚 | TX=PA9，RX=PA10 |
| 参数 | 115200 8N1，TTL（3.3V） |
| 用途 | 启动日志；协议 REQ/RSP/EVT；100ms 遥测 |
| 默认 host 端口 | 蓝牙 `/dev/rfcomm0`；树莓派 `/dev/serial0` |
| 电平 | 与蓝牙模块/树莓派 UART 共地；若对方 5V TTL，需电平转换 |

协议帧见 [`protocol.md`](protocol.md)。固件只有主循环写 UART；RX
goroutine 只解析字节并入 mailbox。

## 6. 电机与 H 桥

| 项目 | 说明 |
|------|------|
| 驱动模型 | **TB6612FNG**：PWM + 双 IN 方向 + STBY 使能 |
| PWM | TIM4，默认 `PERIOD_20KHZ` → **20kHz**；TinyGo 节拍须改到 TIM1（见 `scripts/patch-tinygo-f103-tick.sh`） |
| 方向 | 左：AIN1/AIN2=PB14/PB15；右：BIN1/BIN2=PB13/PB12（以 `firmware/board/board.go` 为准） |
| 真值表 | IN1=1/IN2=0 正转；0/1 反转；0/0 滑行；1/1 短路刹车 |
| STBY | 高有效；PCB 默认硬件上拉到 3.3V，`HasSTBY=false`；接 GPIO 时用 PB0 并置 true |
| 速度 | -100..100；`>0` 正转、`<0` 反转、`0` 两方向脚低（滑行停车） |
| 特殊值 | **无 `-1` 哨兵**；`-1` 是合法 1% 倒车 |
| 电源 | 电机由电池经 H 桥供电；H 桥地与 MCU 地必须共地 |
| 启动校验 | PWM `Configure` 或通道查询失败时构造期 panic（引脚接错不得静默驱动错误通道） |

左右轮的正方向取决于电机接线；如果整车前进时一侧反转，交换该电机两根
线或调整板级方向脚定义（改前先确认，不要只改控制符号）。

## 7. 编码器

| 项目 | 左 | 右 |
|------|----|----|
| 定时器 | TIM2 | TIM3 |
| 引脚 | PA0（A）/ PA1（B） | PA6（A）/ PA7（B） |
| 模式 | 4 倍频（编码器模式 3） | 同左 |
| 计数 | 16 位，ARR=0xFFFF；`Get()` 增量、`GetTotal()` 累计 | 同左 |
| 采样 | 每 **50ms** 读一次增量，同时供速度环与 counts/s 遥测 | 同左 |

- 输入上拉；AB 相加最大滤波（`CCMR1=0xF1F1`）。
- 构造期校验引脚必须属于所选定时器：TIM1=PA8/PA9、TIM2=PA0/PA1（顺序可
  交换，只改变计数方向）、TIM3=PA6/PA7、TIM4=PB6/PB7；不匹配立即 panic，
  避免运行期恒 0。
- 两车都丢弃启动后第一个 50ms 增量（配置毛刺/不完整窗口）；从第二个
  窗口开始闭环可用。
- 编码器用于 **50ms 闭环速度环**与遥测/UI。`MaxPulsesL/R` 是满速直行
  50ms 的脉冲数（默认 370 为 JBG520 估算），必须实车标定；`EncoderSign`
  修正接线方向。`Get()` 每 50ms 只调用一次，遥测不得再读。

## 8. 舵机与校准

### 8.1 转向舵机（AkeMan ch0）

| 参数 | 值 |
|------|----|
| 周期 | 50Hz（20ms） |
| 最小脉宽 | `1167 µs` ≈ **1.167ms** |
| 中位（未 trim） | `1500 µs` = **1.5ms** |
| 最大脉宽 | `1833 µs` ≈ **1.833ms** |
| 中位 trim | `+50 µs` |
| 实际中位 | 1500 + 50 = **1550 µs**（1.55ms） |
| turn 范围 | -100..100；turn=0 与 Stop/安全帧同一中位 |
| 端点保护 | `TurnPulseUs` 最终夹到 `MinPulseUs..MaxPulseUs`；trim 不会越界 |

`TurnPulseUs` 从“trim 后的中位”向两端线性插值：`turn<0` 靠近 Min，
`turn>0` 靠近 Max；实际左右方向由舵机安装/连杆决定，**用实车确认**，
不要仅凭符号假设。

主机命令：

- `Steering.SetAngle(0..180)`：映射到 turn `(angle-90)*100/90`，再走
  `TurnPulseUs`；90° 是实际中位（含 trim）。
- `Steering.SetPulse(u16)`：**单位 µs**；固件直接按 `SteerServo.Bounds()` 夹到
  1167–1833µs。
- `Steering.Center`：回到 `TurnPulseUs(0)`。

标定步骤：

1. 上电 disarmed，OLED 行 2（0 起，物理第 3 行）的 `Trn:0` 或主机
   `servo 0 90`。
2. 观察前轮是否正前；偏左/偏右以 10–20µs 步长改 `SteerServo.TrimUs`。
3. 左右满舵测试机械端点，确认不顶死、不堵转；必要时调整舵机臂/连杆，
   不要靠改 Min/Max 硬顶。
4. 记录最终 `TrimUs` 到 [`verification.md`](verification.md)。

### 8.2 声呐舵机（两车 ch1）

- 逻辑角 `0..180`，**90° = 车头正前**；按车在 `config.go` 通过 `Config.SonarServo`（`ServoConfig{TrimUs: 50}`）配置中位微调（经 `control.AnglePulseUs` 线性平移 `AngleToPulseUs(angle) + TrimUs` 并夹紧在 `500–2500µs`，当前实车标定 `+50µs` 使 `90° = 1550µs`）。
- Manual（`MODE_RC`）：右摇杆水平轴 `RX` 控制声呐水平扫角 `(100-RX)*180/200`（左推看左 `180°`、居中 `90°`、右推看右 `0°`，与 `avoidScanAngles` 坐标系一致），`±90` 对应约 `171°..9°`；`RY` 留空为安全 no-op。
- Line：保持 90°。
- Auto（AkeMan）：扫描角 `[180,135,45,0]`（左 90/左 45/右 45/右 90）；
  退出/失联回 90°。
- 若角度与车头方向不符，先检查舵机安装/连杆，再考虑改角度表。

## 9. 超声波（HC-SR04）

| 项目 | 值 |
|------|----|
| 引脚 | Trig=PB10（输出），Echo=PB11（输入下拉） |
| 触发 | 2µs 低，10µs 高，再低 |
| 测宽 | Echo 上升沿记录 DWT 周期，下降沿发布脉宽；DWT 中断 |
| 距离 | `pulseNs * 1715 / 10_000_000` mm（声速≈343m/s，往返/2） |
| 最小脉宽 | >500 周期才记录（滤毛刺） |
| 采样 | 每 50ms：先 `TryRead()` 上次结果，再 `Trigger()` 下一次 |
| 有效窗 | 最近一次有效距离保持 150ms；超窗编码 `0xFFFF`/UI `--` |
| 4m 回波 | 约 23ms，小于 50ms 周期 |

- 超声无效（无回波/超时）**不能覆盖**最近有效距离；`TryRead()` 在关中断
  临界区内读取并清除新数据标志，保证每份回波恰好消费一次（exactly-once）。
- Auto 扫描时无效扇区记 `999mm`，不会让“无回波方向”看起来安全。
- DWT 未启用时 `Trigger()` 直接返回，`TryRead()` 不会产生新数据；先看启动
  日志的 DWT 状态。DWT 解锁写 `DWT_LAR=0xE0001FB0`；Cortex-M3 通常未
  实现 LAR，写入被忽略属正常。

## 10. 前向 IR（两车共用）

| 项目 | 左 | 右 |
|------|----|----|
| 引脚 | PC15 | PB1 |
| 模式 | 输入上拉 | 输入上拉 |
| 有效电平 | 低有效（遮挡→低） | 低有效 |
| 采样 | 50ms 轮询（`irReadTicks=5`） | 同左 |

- 固件取反为逻辑有效：`IRLeft = !PC15`，`IRRight = !PB1`；未接传感器时因内部上拉保持高电平（无误触发）。
- Manual：任一 IR 且前进油门 >30 → 限到 30；倒车不受限。
- Auto：IR 触发避障；左 IR 否决左 90/左 45 扇区，右 IR 否决右 45/右 90。
- Offboard：受 `OffboardObstacleGate=true` 门控，净前进时受 `IRThrottleLimit` 限速并置 `FLAG_OBSTACLE`。

## 11. 五路循迹

| 通道 | 引脚 | 说明 |
|------|------|------|
| Tracking1 | PA15 | 最左（默认 `LineTracking1Leftmost`）；JTDI，需关 JTAG |
| Tracking2 | PB3 | JTDO |
| Tracking3 | PB4 | NJTRST |
| Tracking4 | PB5 | |
| Tracking5 | **PC14** | 两车同一自研 PCB，统一为 PC14 |

- 输入上拉，低有效：看到线 → 引脚低 → 逻辑 `true`。
- 每 10ms 读一次；驱动只返回原始电平，应用层取反。
- 权重（默认 Tracking1 最左）：`[-200,-100,0,100,200]`；若 Tracking1
  实际最右，改 `LineOrder` 为 `LineTracking1Rightmost`（权重取反）。
- 标定：线放 Tracking1 下，OLED 行 4（0 起，物理第 5 行）的
  `E:`（AkeMan）/`Trk:`（Arcade）应为负且车向左修正；否则先改
  `LineOrder`，不要改 PID 符号。
- **Tracking5 统一为 PC14**：全车统一引用 `board.PCB`（兼容别名 `board.Akeman`）。

## 12. PS2 手柄

| 信号 | 引脚 | 方向 |
|------|------|------|
| CLK | PA5 | MCU→接收器 |
| SEL/ATT | PA4 | MCU→接收器（低有效） |
| CMD | PA3 | MCU→接收器（MOSI） |
| DAT | PA2 | 接收器→MCU（MISO，上拉） |

- 3.3V 供电/电平；四线软件 SPI（模式 3），依赖 DWT µs 延时。
- 生产上电 `ConfigGamepad(false,false)` 进入模拟模式；失败不致命。
- 示例/自检可用 `ConfigGamepad(false,true)`（开震动映射，0x4D 包固定 5B）和
  `ReadGamepad(motor1,motor2)`（最多 5 次重试 + 坏包重配）。
- 主路径 `ReadGamepadFast` 每 50ms 一次，单次 0x42，不重试、不 reconfig；
  目标 ≤5ms。连续 3 次失败（约 150ms）→ `PS2Lost` failsafe；默认
  `StopOnLinkLoss=true` 同时 disarm。
- 慢路径 `Reconfigure()` 只在 `Armed=false` 且本地无接收器时，≤1 次/秒；
  armed 时绝不重配置，避免长阻塞拖垮 10ms 环。
- 摇杆原始 0..255，中心 128，死区 118..138 → 0；映射
  `(raw-128)*90/128`，所以满杆约 ±90（不是 ±100）。硬件层对 `LY` 与 `RY` 均取反，
  前推为正（`LY` 控制底盘油门，`LX` 控制底盘转向，`RX` 控制声呐水平扫角，`RY`/`L3`/`R3` 为安全 no-op）。
- 未接手柄不算 failsafe；UI 显示 `DISARMED`。重新连接后必须按 START
  （非 Link）才能 arm。
- 手柄类型由 0x45 查询的原始字节映射：`DS2_DualShock2=0x03`、
  `DS2_DualShock=0x01`、`DS2_GuitarHero=0x02`、`DS2_DualShockLegacy=0x0C`；
  不要按名称字符串猜类型。
- Arcade 本地状态拆为 `ps2Present`（握手成功）/`ps2OK`（最近一次快读）/
  `ps2FailCount`：快读失败立即清 `ps2OK`，连续 3 次才清 `ps2Present`，
  之后允许 ≤1 次/秒 `Reconfigure()`；AkeMan 同为 3 次策略（OI-13 关闭）。

## 13. 供电与接地

| 域 | 供电 | 说明 |
|----|------|------|
| MCU/逻辑 | 3.3V | Blue Pill 板载稳压或外部 3.3V；OLED、PS2 接收器同域；PCA9685 逻辑电源按模块要求且与 I2C 电平兼容 |
| 舵机 | 5V | PCA9685 V+；双舵机堵转电流大，需足够线径/去耦 |
| 电机 | 电池经 H 桥 | 与逻辑共地；电机噪声大，避免与 I2C/PS2 走线并行 |
| 公共地 | 所有域必须共地 | 不共地会导致 PS2/I2C/超声随机异常 |

- **禁止**从 MCU 3.3V 直接给舵机供电；舵机电流会拉垮 MCU。
- 双电机 + 双舵机同时动作/堵转时，5V/3.3V 不得跌到 MCU 复位阈值以下；
  建议电池端大电容、舵机/逻辑分开稳压。
- 当前仓库**没有记录**电池化学体系、标称电压、容量、稳压器型号
  （需求 HR-PWR-04 / 开放问题 OI-08）。交付前必须实测并补到本节。
- 固件没有电池电压监测/低电压保护；低压表现为随机复位、OLED 花屏、
  舵机抖动。

## 14. 常见故障

| 故障 | 现象 | 可能原因 | 排查/处理 |
|------|------|----------|-----------|
| I2C 死锁/挂死 | OLED 冻结、舵机不响应、主环卡住 | SDA/SCL 被拉低；器件未供电；上拉缺失；线太长/干扰；DMA 在途时其他事务未拦截 | 断电重启；查 3.3V/共地/上拉；缩短线；确认所有 I2C 访问先查 `hw.i2cBusy()`；必要时降 100kHz |
| OLED 不亮 | 屏幕全黑 | 0x3C 地址错、接线、初始化失败；连续 5 次整帧发送失败后固件关闭显示 | 查 PB6/PB7、上拉；重启；确认 `displayOK`；必要时换屏 |
| 重烧后 OLED Init 失败 | 串口 `Init failed`，卡在 LED 提示 | 上一帧传输中途复位，OLED 仍拉住 SDA | 固件已在 Configure 前 `RecoverI2C`（9 时钟）；仍失败则断电或查上拉/共地 |
| OLED 刷新慢 | 帧率低但控制正常 | DMA 初始化失败回退阻塞（23ms/帧）；I2C 总线被拉死 | 看启动/`Busy()` 超时；查 DMA1_Channel6 冲突与 I2C1 配置 |
| PS2 掉线 | 行驶中突然停车、`PS2Lost` | 3 次坏包（约 150ms）锁存 failsafe；供电/振动/接收器模式 | 查 3.3V/接线/晶振；重新按 START；检查 `StopOnLinkLoss` 配置 |
| PS2 无法识别 | 上电一直 DISARMED、按键无效 | 未进入模拟模式/接线错/接收器损坏 | 看启动日志；disarm 下等待每秒重连；换接收器；确认 DAT 上拉 |
| 超声无回波 | 距离一直 `--`/`0xFFFF` | DWT 未启用、Trig/Echo 接反、无 5V、目标太远/吸音 | 看 DWT 日志；示波器看 PB10/PB11；确认 150ms 有效窗；4m 外无回波正常 |
| 超声距离跳变 | 距离偶尔 999/0 | 无回波/多径；扫描舵机未到位 | 增大 `ScanSettleMs`；检查舵机供电；确认最近有效值窗口 |
| 电源跌落 | 随机复位、OLED 花屏、舵机抖 | 电机/舵机堵转；电池内阻大；未共地 | 分开供电、加电容、查电池；避免长时间堵转 |
| 舵机堵转/发热 | 舵机嗡嗡响、电流大 | 机械端点顶死、trim 过头、连杆卡住 | 立即断电；调 `TrimNs`/装正舵机臂；不要用 Min/Max 硬顶 |
| 循迹某几路无效 | Tracking1/2/3 恒 0 | 未关 JTAG（PA15/PB3/PB4 仍是 JTAG） | 确认启动调用 `board.DisableJTAG()`；检查焊接 |
| 循迹方向反 | 线在左却向右修正 | `LineOrder` 与物理顺序不符 | 改 `LineOrder`，不要改 PID 符号 |
| 电机不转/单侧反转 | 无法前进或原地转 | 未 arm、level=0、failsafe、IR 限速；TB6612 STBY 低；电机线接反 | 看 OLED/遥测；按 START、加 level；查 STBY/PWM；交换电机线 |
| 闭环速度不稳/堵转 | 加速后停车、OLED `Stall` | `MaxPulses`/`EncoderSign` 未标定；轮子被架起/顶死；PID 过大 | 先 `closedloop 0` 开环验证；实测 maxpulses；减小 Kp；检查机械阻力 |
| 编码器无计数 | UI Enc 恒 0 | 定时器/引脚/上拉；首个 50ms 样本被丢弃 | 手转轮看计数；查 PA6/PA7/PA1/PA0；首 50ms 为 0 正常；闭环会因此堵转锁存 |
| Link 一冲一停（旧版） | 旧实现驱动不连续 | 最后驱动已锁存 | 保持最后驱动到 `LinkTimeoutMs`（默认 500ms）/Stop/模式切换；心跳只由 Drive/Wheel、`SetMode(Link)`、`SetReady(true)` 刷新，Ping/Status/调参不保活 |
| Arcade Flash 接近上限 | 构建超 63KB | 功能/字符串增长 | 精简字符串/代码；两车已用 `Sleep` 网格，余量 AkeMan 25,060B、Arcade 28,580B |
| 上电 panic（编码器/电机） | 启动即停 | 编码器引脚不属于定时器；TB6612 PWM Configure/Channel 失败 | 对照 `board.go` 修正接线/引脚；构造期 panic 是刻意校验 |

## 15. 接线检查清单（实车前）

1. 所有地共地；3.3V 与 5V 不混接。
2. I2C SCL/SDA 有上拉，OLED/PCA/MPU 地址正确（0x3C/0x40/0x68）。
3. 电机方向脚/PWM 与 `board.go` 一致；TB6612 STBY 为高（硬件上拉或 PB0 配置）；H 桥电源与地正确。
4. 编码器 A/B 上拉，TIM2 左（PA0/PA1）、TIM3 右（PA6/PA7）；手转轮看 counts，确认 `EncoderSign`。
5. 超声 Trig/Echo 分别为 PB10/PB11；Echo 下拉。
6. PS2 四线顺序 CLK/SEL/CMD/DAT = PA5/PA4/PA3/PA2，DAT 上拉。
7. 循迹 5 路低有效、上拉；Tracking5 统一为 PC14；PA15/PB3/PB4
   已通过电机初始化后的 `board.DisableJTAG()` 释放。
8. 转向舵机 ch0、声呐舵机 ch1；舵机 5V 供电、共地。
9. UART TX/RX 交叉接 host；115200 8N1。
10. 电池电压/容量/稳压器记录到 §13（当前缺失，OI-08）。

## 16. 相关文件

- 引脚：`firmware/board/board.go`
- 板级初始化：`firmware/board/jtag.go`
- 外设构造/采样/执行器：`firmware/internal/apprun/{app.go,peripherals.go,oled_ui.go}`（配合各车 `firmware/app/*/main.go` `AppSpec`）
- 驱动：`firmware/driver/*`
- 协议：[`protocol.md`](protocol.md)
- 外设示例：[`../firmware/examples/README.md`](../firmware/examples/README.md)
- 蓝牙工具：[`../host/bluetooth/Configuration.md`](../host/bluetooth/Configuration.md)
- 验证：[`verification.md`](verification.md)
- 行人跟随：[`person-follow.md`](person-follow.md)

## 17. 二维相机云台（两车共用）

`firmware/app/akeman` 与 `firmware/app/arcade` 均默认开启 `CAP_GIMBAL` 并共享 `board.PCB` 通道映射（不再需要独立的 `follow` 固件）：

| 通道 | `board.PCB` 字段 | 接什么 | 协议与行程 |
|------|------------------|--------|------------|
| ch0 | `SteerServoChan` | 前轮转向舵机（仅 AkeMan） | `DEV_STEERING` `0x01/0x02/0x03`，`1.166–1.833ms` + trim `+50µs` |
| ch1 | `SonarServoChan` | 超声扫描舵机（两车） | RC 右摇杆 `RX` 水平扫角（180°..0°），主机 `DEV_SONAR` `0x02/0x03` |
| ch2 | `GimbalYawChan` | 云台水平舵机 Yaw（两车） | `CMD_STEERING_GIMBAL` (`0x04`)，行程 `[10°, 170°]`，`YAW_INVERT=true`，居中 `90°` |
| ch3 | `GimbalPitchChan` | 云台俯仰舵机 Pitch（两车） | `CMD_STEERING_GIMBAL` (`0x04`)，行程 `[15°, 175°]`，居中 `80°` |

舵机 5V 供电并与逻辑共地。树莓派摄像头单独 5V/3A，UART 仍是 3.3V 交叉加共地，见 [`person-follow.md`](person-follow.md) 与 [`vision-design.md`](vision-design.md)。
