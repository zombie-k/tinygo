# 硬件、接线与调试指南

- 日期：2026-11-22（2026-11-23 更新 TB6612 与 OLED DMA）
- 适用固件：`app/stm32/akeman`（阿克曼）、`app/stm32/arcade`（差速）
- 主控：STM32F103C8T6（Blue Pill，72MHz，64KB Flash / 20KB RAM）
- 引脚表以 `app/stm32/akeman/main.go` 与 `app/stm32/arcade/main.go` 的变量定义为准；本文与代码一致。

> 本文是接线与标定参考，**不代表已完成实车验证**。上电前请先断电检查接线与共地，首次上电建议架空车轮。未完成事项与逐项状态以 `docs/known-limitations.md` 为准。

---

## 1. 硬件清单

| 部件 | akeman | arcade | 接口 |
|---|---|---|---|
| 主控 STM32F103C8T6 | 1 | 1 | — |
| TB6612FNG 双路电机驱动 | 1 | 1 | TIM4 PWM（20kHz）+ 4 路方向 GPIO + STBY |
| PCA9685 16 路舵机驱动 | 1 | 1 | I2C1 0x40 |
| 前轮转向舵机 | 1（通道 0） | 无 | PCA9685 通道 0 |
| 超声波云台舵机 | 1（通道 1） | 1（通道 1） | PCA9685 通道 1 |
| HC-SR04 超声波 | 1 | 1 | Trig/Echo GPIO |
| 红外避障模块 | 2（左/右） | 无 | GPIO 中断 |
| 5 路循迹模块 | 1 | 1 | GPIO 上拉输入 |
| PS2 手柄 + 接收器 | 1 | 1 | 软件 SPI |
| MPU6050 | 1 | 无 | I2C1 0x68 |
| SSD1306 OLED 128×64 | 1 | 1 | I2C1 0x3C |
| 增量编码器 | 左/右各 1 | 左/右各 1 | TIM3 / TIM2 硬件正交 |
| HC-05 蓝牙（可选） | 可选 | 可选 | UART1 透传 |

电机驱动使用 TB6612FNG 的两路 H 桥：左轮 = PWMA + AIN1/AIN2，右轮 = PWMB + BIN1/BIN2；STBY 为整片使能（高有效）。代码在 `drivers/motor/tb6612.go`，构造参数见 `motor.TB6612Config`。

> 旧驱动路径已归档且不参与构建：`archive/sensor/motor/l298n.go`、`archive/sensor/tracking/track.go`、`archive/sensor/ultrasonic/hcsr04.go`、`archive/sensor/mpu6050/*`、`archive/pkg/remote/playstation.go`、`archive/pkg/display/oled.go`。接线仍按本文，但代码路径以 `drivers/*` 为准。

---

## 2. 引脚表

### 2.1 两车公共引脚

| 功能 | 引脚 | 外设/模式 | 说明 |
|---|---|---|---|
| 串口 TX | PA9 | UART1 TX | 115200 8N1 |
| 串口 RX | PA10 | UART1 RX | 115200 8N1 |
| LED | PC13（`machine.LED`） | 推挽输出 | 高=运行/失联，低=PS2 已连接 |
| 电机 PWM 左 | PB8 | TIM4 CH3 | TB6612 PWMA，20kHz |
| 电机 PWM 右 | PB9 | TIM4 CH4 | TB6612 PWMB，20kHz |
| 左电机方向 1 | PB15（AIN1） | 推挽输出 | 高/低决定正反转 |
| 左电机方向 2 | PB14（AIN2） | 推挽输出 | 与 AIN1 组合：00 滑行 / 11 刹车 |
| 右电机方向 1 | PB13（BIN1） | 推挽输出 | 高/低决定正反转 |
| 右电机方向 2 | PB12（BIN2） | 推挽输出 | 与 BIN1 组合：00 滑行 / 11 刹车 |
| TB6612 STBY | 可选 GPIO | 推挽输出 | 高有效；默认不占用（硬件上拉），`HasSTBY=true` 时才配置 |
| 超声波 Trig | PB10 | 推挽输出 | 约 10µs 高脉冲 |
| 超声波 Echo | PB11 | 输入下拉 + 中断 | 回波高电平宽度即距离 |
| PS2 CLK | PA5 | 推挽输出 | 软件 SPI 时钟 |
| PS2 SEL/ATT | PA4 | 推挽输出 | 低有效片选 |
| PS2 CMD | PA3 | 推挽输出 | MOSI |
| PS2 DAT | PA2 | 上拉输入 | MISO（接收器需 3.3V 供电） |
| 循迹 1 | PA15 | 上拉输入 | 低有效 |
| 循迹 2 | PB3 | 上拉输入 | 低有效 |
| 循迹 3 | PB4 | 上拉输入 | 低有效 |
| 循迹 4 | PB5 | 上拉输入 | 低有效 |
| I2C1 SCL | PB6 | 复用开漏 | 400kHz |
| I2C1 SDA | PB7 | 复用开漏 | 400kHz |
| 左编码器 A/B | PA6 / PA7 | TIM3 CH1/CH2 | 硬件正交，4 倍频 |
| 右编码器 A/B | PA1 / PA0 | TIM2 CH2/CH1 | 硬件正交，4 倍频 |

> PA15、PB3、PB4 复位后默认是 JTAG 引脚（JTDI/JTDO/NJTRST）。固件启动时调用 `tool.DisableJTAG()` 关闭 JTAG（保留 SWD），之后才能作为普通 GPIO 读取循迹。烧录仍可用 SWD（PA13/PA14）。

### 2.2 两车差异引脚

| 功能 | akeman | arcade | 备注 |
|---|---|---|---|
| 循迹 5 | PC1 | PC14 | 两车不同，接线勿混 |
| 红外左 | PC15 | 无 | 上拉、低有效、中断 |
| 红外右 | PB1 | 无 | 上拉、低有效、中断 |
| MPU6050 | I2C1 0x68 | 无 | 垂直安装，使用 Y 轴 |
| PCA9685 通道 0 | 前轮转向舵机（1.166–1.833ms） | 未使用 | 由 `TurnChannel=0` 配置 |
| PCA9685 通道 1 | 超声波云台舵机（0.5–2.5ms） | 同左 | 由 `UltrasonicChannel=1` 配置 |

### 2.3 中断与外设占用

| 资源 | 占用者 | 说明 |
|---|---|---|
| TIM4 | TB6612 PWM | 周期 50,000ns = 20kHz（`MotorPeriodNs`） |
| TIM3 | 左编码器 | 编码器模式 3（4 倍频），ARR=0xFFFF |
| TIM2 | 右编码器 | 编码器模式 3（4 倍频），ARR=0xFFFF |
| GPIO 中断 | HC-SR04 Echo（PB11） | 上升沿记 DWT 周期，下降沿算宽度 |
| GPIO 中断 | 红外 PC15/PB1（仅 akeman） | `SensorHub` 原子更新掩码 |
| DWT | 微秒延时、超声波计时、PS2 时序、两车 10ms 主节拍 | 见第 9 节 |
| I2C1 | OLED、PCA9685、MPU6050 | 400kHz |
| DMA1_Channel6 | I2C1_TX（OLED 刷屏） | 仅 `drivers/oled` 使用，轮询 TCIF6，不占中断 |

---

## 3. 供电、接线与共地

### 3.1 供电分配

| 负载 | 电压 | 说明 |
|---|---|---|
| STM32F103C8T6 | 3.3V | Blue Pill 板载稳压，可由 5V 供电 |
| TB6612 逻辑 VCC | 3.3V | 与主控共地；模块板载稳压者按模块说明 |
| TB6612 电机电源 VM | 电池电压（如 7.4–12V，按模块上限） | 按电机额定选择；VM 与 VCC 分开滤波 |
| PCA9685 | 5V（VCC）；舵机电源 V+ 单独 5–6V | 大电流舵机不要从主控 5V 取电 |
| HC-SR04 | 5V | Echo 为 5V 电平，PB11 为 5V 容忍（FT）引脚；不确定时加电阻分压 |
| 红外模块 | **3.3V** | 统一按 3.3V 逻辑设计；PC13–PC15 明确非 FT（非 5V 容忍），其余引脚按数据手册确认；5V 模块需确认电平/开漏（如开漏 + 3.3V 上拉或电平转换） |
| 循迹模块 | 3.3–5V | 低有效；5V 输出建议确认模块为开漏/加分压 |
| PS2 接收器 | **3.3V** | DAT/CMD/CLK/SEL 直接接 3.3V GPIO，禁止 5V 供电 |
| MPU6050 | 3.3V | 模块自带稳压者可接 5V，按模块说明 |
| OLED | 3.3V | SSD1306 模块通常支持 3.3–5V |
| HC-05 | 5V（模块 VCC）；逻辑 3.3V | 与 UART1 交叉连接：模块 TXD→PA10，RXD←PA9 |

### 3.2 共地

- 主控、TB6612、PCA9685、舵机电源、传感器、蓝牙模块**必须共地**。
- 舵机/电机大电流回路与逻辑地建议单点汇合，避免电机启动时拉低逻辑地导致复位。
- 上电前用万用表确认 5V/3.3V 无短路；首次上电先不接电机与舵机，确认 OLED 与串口正常。

### 3.3 PCA9685 与舵机

- PCA9685 使用外部 5–6V 舵机电源（V+ 端子），GND 与主控共地；SDA/SCL 接 PB7/PB6。
- 如果舵机抖动或复位，优先检查舵机电源容量与地线压降，其次在 `config.go` 中把 I2C 降到 100kHz。
- 通道分配：akeman 通道 0 = 前轮转向，通道 1 = 超声波云台；arcade 仅通道 1。

### 3.4 OLED / MPU6050

- OLED 与 MPU6050 共用 I2C1；地址分别为 0x3C 与 0x68，不冲突。
- OLED 刷屏使用 I2C1_TX 的 DMA1_Channel6（内存→外设，地址递增，高优先级，不开 DMA 中断）；每帧 `0x40 + 1024` 字节，双缓冲。DMA 启动后 `Flush()` 立即返回，上一帧未完成时新帧丢弃；`SetDMA(false)` 可回退阻塞 I2C。
- MPU6050 在 akeman 上垂直安装，左右转对应 Y 轴；若转向时偏航符号相反，把 `MPUYawSign` 改为 `-1`。
- 上电后固件会等待 2s 让 MPU 静止，再采样 256 次校准陀螺零偏；**校准期间不要移动小车**。

---

## 4. 电机与编码器

### 4.1 TB6612FNG 接线

```text
STM32                       TB6612FNG
PB8  (PWMA)  -------------> PWMA
PB9  (PWMB)  -------------> PWMB
PB15 (AIN1)  -------------> AIN1
PB14 (AIN2)  -------------> AIN2
PB13 (BIN1)  -------------> BIN1
PB12 (BIN2)  -------------> BIN2
可选 GPIO    -------------> STBY（高有效；默认不接，模块 STBY 上拉）
GND          -------------> GND（与电池负极、主控地共地）
电池 +       -------------> VM（电机电源）
3.3V         -------------> VCC（逻辑电源，按模块说明）
```

真值表（每路 H 桥）：

| IN1 | IN2 | PWM | 结果 |
|---:|---:|---|---|
| 1 | 0 | PWM | 正转 |
| 0 | 1 | PWM | 反转 |
| 0 | 0 | X | 滑行停止（coast） |
| 1 | 1 | X | 短路刹车（brake） |

- **STBY 必须为高**：STBY=0 时整片待机，所有输出关闭。默认 `HasSTBY=false`，假定模块 STBY 已硬件上拉；若模块 STBY 悬空或接到 GPIO，必须在 `config.go` 填 `STBY` 并置 `HasSTBY=true`，否则表现为“代码在跑但电机不转”。
- PWM 频率默认 **20kHz**（`MotorPeriodNs=50_000`），超出人耳听阈；旧 L298N 的 100Hz 会带来可闻啸叫与更大电流纹波，已不再使用。可用示波器测 PB8/PB9 验证周期约 50µs。
- 速度 -100..100；`0` 时 IN1/IN2 均为低（滑行）；负值反向。
- `Stop()` 输出滑行（四路方向低、PWM=0）；`Brake()` 输出短路刹车（四路方向高、PWM=0）。固件上电初始化后立即 `Stop()`。
- `-1` 不再被旧代码的哨兵忽略，会输出反向 1% 占空比（`drivers/motor` 的 `TestNormalize`/`TestDuty`）。

### 4.2 电机方向校正

如果手柄前推时车轮反转：

1. 断电；
2. 交换该电机的两根方向线（左轮交换 `AIN1/AIN2`，即 PB15/PB14；右轮交换 `BIN1/BIN2`，即 PB13/PB12）；
3. 或交换电机输出线（AO1/AO2 或 BO1/BO2）；
4. 或在代码中交换 `NewTB6612` 对应方向参数顺序（不推荐，容易与接线表不一致）。

如果直行时车辆跑偏，先确认左右电机型号与减速比一致，再检查机械装配。编码器闭环会按目标轮速分别调节左右 PWM，可补偿一部分电机差异，但不能修正机械不对中或轮胎差异；标定前不要依赖闭环纠偏。

### 4.3 编码器（闭环测速）

> 编码器驱动仍为 `pkg/encoder/hardware.go`，本次驱动层重写未迁移；新驱动层只覆盖电机、循迹、超声波、IMU、手柄与 OLED。

| 编码器 | 定时器 | A 相 | B 相 | 说明 |
|---|---|---|---|---|
| 左轮 | TIM3 | PA6（CH1） | PA7（CH2） | `NewHardwareEncoder(3, PA6, PA7)` |
| 右轮 | TIM2 | PA1（CH2） | PA0（CH1） | `NewHardwareEncoder(2, PA1, PA0)` |

- 引脚配置为**上拉输入**，适合开漏输出的霍尔/光电编码器。
- 定时器配置：`CCMR1=0xF1F1`（IC1F/IC2F 最大滤波，CC1S/CC2S=01），`SMCR=0x0003`（编码器模式 3，TI1/TI2 双边沿，4 倍频），`ARR=0xFFFF`，`CCER=0`（不反相）。
- `Get()` 返回**自上次调用以来的 16 位有符号增量**。闭环启用后，主循环每 **50ms** 在 `speedTick()` 中读取一次，作为速度环的实际值，并用闭环输出写 TB6612 PWM。
- 遥测 `SpeedL/SpeedR` 来自速度环缓存（已乘 `EncoderSign`），遥测本身不再读取编码器；OLED 第 7 行与遥测同源。
- 闭环默认开启；`MaxPulsesL/R=370` 只是 JBG520 的估算值，**必须实车标定**。
- 编码器计数方向与车轮方向不一致时，可交换 A/B 相接线，或在 `config.go` 把对应 `EncoderSign` 改为 `-1`。当前 `EncoderSign` 只能改配置后重新编译，协议暂不提供在线设置。

### 4.4 编码器闭环标定（方向、满速脉冲、PID）

> 以下 `./ioctrl` 需先在仓库根目录执行 `go build -o ./ioctrl ./host/ioctrl`；也可把 `./ioctrl` 换成 `go run ./host/ioctrl`。完整清单与通过标准见 `docs/known-limitations.md` 第 3 节。

1. **架起车轮**：确认上电后 `ready=false`；首次烧录或更换编码器/电机后必须架空。
2. **开环确认方向**：
   ```bash
   ./ioctrl -p /dev/rfcomm0 closedloop 0
   ./ioctrl -p /dev/rfcomm0 mode 3
   ./ioctrl -p /dev/rfcomm0 ready 1
   ./ioctrl -p /dev/rfcomm0 wheel 100 100
   ```
   观察两轮是否同向。若某轮反向：断电后交换该电机方向线，或调整 `EncoderSignL/R`（若只是测速符号反）。注意：电机转向错误应优先改电机线，编码器符号只修正测速方向。
3. **确认测速符号**：读遥测 `SpeedL/SpeedR`（`monitor`/`status`）。前进时若某侧为负，把对应 `EncoderSign` 设为 `-1` 并重新编译；两侧都应为正。
4. **标定满速脉冲**：保持开环 100%，记录每个 50ms 周期的稳定脉冲数，分别作为 `maxpulses <left> <right>`：
   ```bash
   ./ioctrl -p /dev/rfcomm0 maxpulses <left> <right>
   ```
   脉冲数应随车轮转速线性变化；若饱和/跳变，检查编码器供电、上拉与 A/B 滤波。
5. **闭环调 PID**：
   ```bash
   ./ioctrl -p /dev/rfcomm0 speedpid 500 800 0
   ./ioctrl -p /dev/rfcomm0 closedloop 1
   ./ioctrl -p /dev/rfcomm0 ready 1
   ./ioctrl -p /dev/rfcomm0 wheel 30 30
   ```
   从小到大测试 20%/50%/80%；振荡先降 `Kp`/`Ki`，稳态误差再小幅加 `Ki`；`Kd` 默认 0。
6. **落地复测**：架空通过后落地，检查起步、低速、转向和堵转；每次只改一个参数，并记录到 `docs/verification.md`。

### 4.5 堵转测试

1. 架起车轮或让车轮顶住固定障碍（确保不会突然冲出）。
2. 闭环开启，给 50% 目标（`wheel 50 50` 或 `drive 50 0`）。
3. 观察：连续约 `StallCycles=20` 个 50ms 周期（约 1s）PWM ≥ `StallPWM=60` 且无脉冲后，速度环锁定、PWM 清零、遥测 `FlagReady=0`（`ready=false`）。
4. 清除：先排除机械卡死；发送 `stop`、`closedloop 1`、`maxpulses` 或重新使能。若锁定后仍持续输出，立即断电检查。
5. 记录触发时间、目标值、现象；不通过时不得声称堵转保护已通过。

---

## 5. 舵机标定

### 5.1 两个舵机的范围

| 舵机 | PCA9685 通道 | 脉宽范围 | 配置字段 |
|---|---:|---|---|
| 前轮转向（akeman） | 0 | 1.166–1.833ms（中心 1.5ms） | `TurnServo.MinPulseNs/MaxPulseNs` |
| 超声波云台 | 1（两车） | 0.5–2.5ms（0–180°） | `Servo.MinPulseNs/MaxPulseNs` |

PCA9685 周期 20ms（50Hz），12 位分辨率 4096 tick。`PulseToTick` 把纳秒脉宽换算为比较值；「tick = µs × 4096 / 20000」。

### 5.2 前轮中位与左右极限

> 以下 `./ioctrl` 需先在仓库根目录执行 `go build -o ./ioctrl ./host/ioctrl`；也可把 `./ioctrl` 换成 `go run ./host/ioctrl`。

1. 上电进入 Manual（默认 `ready=false`，前轮应回中）。
2. 用 `./ioctrl center 0` 归中，观察前轮是否机械对正。若不正，微调舵机安装齿位，或把 `TurnServo` 的 `MinPulseNs/MaxPulseNs` 同时平移相同纳秒数（保持中心约 1.5ms）。
3. 用 `./ioctrl servo 0 0` 与 `./ioctrl servo 0 180` 检查左右极限是否卡死或顶到机械限位：
   - 若到不了极限，可扩大范围（例如 `MinPulseNs=1_100_000`、`MaxPulseNs=1_900_000`）；
   - 若顶到限位，缩小范围。**任何调整后都要重新验证左右极限。**
4. `./ioctrl pulse 0 <500..2500>` 可直接写脉宽，但固件会按 `TurnServo` 范围夹紧：通道 0 超出 1166–1833µs 的值会被夹到端点。

### 5.3 超声波云台

- `servo 1 90` / `center 1` 回中；`servo 1 0` 与 `servo 1 180` 对应左右最大扫描角。
- 自动避障使用的扫描角为 180/135/45/0（左 90°/左 45°/右 45°/右 90°）。
- 手动模式下，左摇杆 Y（`PSS_LY`）可直接控制云台扫描，便于观察环境。
- 如果云台方向与预期相反（左转时舵机往右），把 `Servo.MinPulseNs` 与 `MaxPulseNs` 对调或机械翻转安装；对调后属于反转范围，`PulseToTick` 会先归一化上下限，两个端点仍能各自映射。操作与检查清单见 5.4。

### 5.4 舵机方向反转（对调 Min/Max）

适用于 `Servo`（超声波云台）与 `TurnServo`（前轮转向）。反转后的配置数值上 `MinPulseNs > MaxPulseNs`，这是预期状态，不需要额外改代码：

| 映射 | 正常配置 | 反转配置（对调 Min/Max） |
|---|---|---|
| `ServoTurnPulse(-100)` | 数值最小脉宽 | 数值最大脉宽（`MinPulseNs`） |
| `ServoTurnPulse(+100)` | 数值最大脉宽 | 数值最小脉宽（`MaxPulseNs`） |
| `ServoAnglePulse(0)` | 最小脉宽端 | 最大脉宽端 |
| `ServoAnglePulse(180)` | 最大脉宽端 | 最小脉宽端 |

操作与检查清单：

1. 断电，记录原始 `MinPulseNs/MaxPulseNs` 数值。
2. 在对应 `config.go` 中对调两者；只反转方向，中心位置仍应是两端数值的平均值（前轮约 1.5ms、云台约 1.5ms）。
3. 重新编译烧录，首次上电架空车轮，确认不会顶到机械限位。
4. `./ioctrl servo <ch> 0` 与 `./ioctrl servo <ch> 180` 应分别到达反转后的两个机械端点；`./ioctrl center <ch>` 应停在中心。
5. 用 `./ioctrl pulse <ch> 1166` 与 `./ioctrl pulse <ch> 1833` 检查前轮两端动作不同。旧版 `PulseToTick` 会把反转范围夹到同一端，当前版本已修复；若两端动作相同，确认烧录的是新固件。
6. 反转只改变方向映射，不扩大脉宽范围：脉宽仍被夹在数值最小/最大之间，不会超出舵机机械限位。

---

## 6. 传感器

### 6.1 HC-SR04 超声波

| 信号 | 引脚 | 说明 |
|---|---|---|
| Trig | PB10 | 输出，固件输出约 2µs 低 + 10µs 高 + 低 |
| Echo | PB11 | 输入下拉，上升/下降沿中断 |

- 固件每 50ms 触发一次；Echo 中断用 DWT 周期计数计算脉宽，距离 = `脉宽ns × 1715 / 10^7` mm。
- 距离超过 **150ms** 没有新样本时判无效（遥测 `0xFFFF`，自动避障不据此触发）。
- 安装建议：
  - 探头离地高度约 10–20cm，避免地面回波；
  - 前方 2–3cm 内为盲区，太近的目标可能读不到；
  - 软性/斜面材料会吸收或散射声波，可能读不到——这是正常的，固件将无回波视为“无遮挡”，扫描时按 999mm 处理；
  - 避免两个超声波探头对射或云台转动时扫到自身车体。
- Echo 为 5V 电平：PB11 在 STM32F103C8T6 上为 FT（5V 容忍）引脚；如使用其他引脚或不确定，请加 1k/2k 分压。

### 6.2 红外避障（仅 akeman）

| 侧 | 引脚 | 位 | 逻辑 |
|---|---|---|---|
| 左 | PC15 | bit0 | 上拉输入，低=有障碍 |
| 右 | PB1 | bit1 | 上拉输入，低=有障碍 |

- 通过 `pkg/device.SensorHub` 注册为中断，任意电平跳变原子更新掩码。
- **5V 电平约定**：统一按 3.3V 逻辑设计；PC13–PC15 明确非 FT（非 5V 容忍），其余引脚（含 PB1）按数据手册确认；5V 模块需确认电平/开漏。红外模块应用 3.3V 供电；若模块只能 5V 供电，输出必须为开漏并上拉到 3.3V，或经电平转换/分压，禁止直接连接 5V 推挽输出。
- 手动模式：任一红外触发时，前进油门上限 `ManualObstacleThrottleCap=30`，倒车不受限。
- 自动模式：触发直接进入避障；触发侧的两个扫描方向距离置 0，禁止向该侧转。
- 调试：OLED 第 3 行显示 `OL:true/false OR:true/false`；遥测 `ir_mask`。

### 6.3 5 路循迹

| 通道 | akeman | arcade | 权重 |
|---|---|---|---:|
| 1 | PA15 | PA15 | +200 |
| 2 | PB3 | PB3 | +100 |
| 3 | PB4 | PB4 | 0 |
| 4 | PB5 | PB5 | -100 |
| 5 | PC1 | PC14 | -200 |

- 上拉输入、低有效（压线=低）。
- 误差为所有触发通道权重的平均值；全部未触发时误差为 0（直行）。
- 掩码 `bit0..bit4` 对应 1..5 路，`Tracker.Read`、遥测与 OLED 第 7 行均使用该掩码。
- 若左右修正方向相反（压左线反而右转），说明循迹排线顺序接反，交换 1↔5、2↔4 的接线，或确认传感器安装方向。

---

## 7. I2C 总线

| 设备 | 地址 | 说明 |
|---|---:|---|
| SSD1306 OLED | 0x3C | 128×64 |
| PCA9685 | 0x40 | 16 通道 PWM |
| MPU6050 | 0x68 | 仅 akeman |

- 速度 400kHz（`setup()` 中 `Frequency: 400_000`）。
- 启动顺序：`oled.RecoverI2C(PB6, PB7)` → 9 个时钟脉冲 + STOP 解除从机死锁 → 50ms → `i2c.Configure`。
- OLED 刷屏优先走 DMA1_Channel6（I2C1_TX）：每帧 CPU 先发控制字节 `0x40`，DMA 搬运 1024 字节显存；`Flush()` 非阻塞，DMA 忙时新帧丢弃。DMA 不可用或调用 `SetDMA(false)` 时回退 `machine.I2C.Tx` 阻塞发送。
- DMA 只接管 I2C1 的 TX 数据搬运，不改变 400kHz 时钟；若长线/干扰导致 NACK 或花屏，先回退阻塞模式，再降速到 100kHz。
- 400kHz 对线长和上拉敏感：
  - 总线总长建议 < 30cm，使用 4.7kΩ 上拉（多数模块板载）；
  - 出现 NACK/OLED 花屏/启动卡住时，先把 `Frequency` 降到 `100_000`，并把 OLED 刷新周期从 250ms 调到 500ms（修改主循环 `tick%25` 为 `tick%50`）；
  - 线缆与电机线分开走，避免电机 PWM 干扰。
- 地址扫描（树莓派/Linux）：`i2cdetect -y 1`，应看到 0x3C、0x40，akeman 还有 0x68。

---

## 8. PS2 手柄与蓝牙

### 8.1 PS2 接收器

| 信号 | 引脚 | 方向 |
|---|---|---|
| CLK | PA5 | 主控 → 接收器 |
| SEL/ATT | PA4 | 主控 → 接收器 |
| CMD | PA3 | 主控 → 接收器 |
| DAT | PA2 | 接收器 → 主控（上拉） |

- **接收器必须 3.3V 供电**：统一按 3.3V 逻辑设计；PC13–PC15 明确非 FT（非 5V 容忍），其余引脚按数据手册确认；5V 模块需确认电平/开漏，5V 信号可能损坏 MCU。
- 软件 SPI 时序由 DWT 微秒延时保证（`CTRL_CLK=20µs`、`CTRL_BYTE_DELAY=16µs`）；不同副厂接收器可能需要调整，代码在连续失败时会自动把读取间隔从 1ms 加到 10ms，并在 1.5s 未读取后重新配置手柄。
- 上电握手最多 6 次、间隔 500ms；失败后 OLED 第 2 行显示 `No PS2`，系统继续运行（UART/遥测可用），但手柄按键无效。
- LED：PS2 读取成功时 LED 熄灭（低），失联时点亮（高）。
- 克隆手柄兼容性：部分接收器只支持数字模式或时序偏差较大；若握手失败，先换原装/已知兼容接收器验证。

### 8.2 HC-05 蓝牙（可选）

- 目标配置：**115200 8N1、从机（Slave）、配对码 1234**，与固件 UART1 一致。
- AT 模式：断电，KEY/EN 接高，再上电，LED 慢闪（约 2s 一次）；用 USB-TTL 交叉连接 TX/RX，运行 `utils/bluetooth/config_bt.py`。
- Linux 绑定：`rfcomm bind 0 <MAC>` 后使用 `/dev/rfcomm0`；可用 `utils/bluetooth/rfcomm0.sh` 辅助。
- 蓝牙会增加链路延迟与丢包，Link 模式请保持 ≥200ms 的保活频率；HC-05 透传不校验应用层帧，协议层 CRC 负责完整性。

---

## 9. DWT 与调度相关硬件事实

- DWT（Data Watchpoint and Trace）的 `CYCCNT` 每 CPU 周期 +1，72MHz 下约 13.8ns 分辨率；用于微秒延时、HC-SR04 计时、PS2 时序。
- **两车**的主 10ms 节拍均由 DWT 提供（`pkg/dwt.NewTicker`）；若 `dwt.Enable()` 失败或计数停摆约 1s，进入失效保护：停车、前轮回中（akeman）、`ready=false`，只响应 Ping/Status/System.Stop/Chassis.Stop/SetTelemetry，其余命令回 `ResultNotReady`。
- `time.NewTicker` 已从两车 `app/stm32` 移除；arcade 不再是例外。失效保护只能复位恢复；`DWT FAIL`/`DWT STALL` 时先检查时钟配置与供电。
- 两车都没有独立看门狗（IWDG）。若 I2C/PS2 长时间阻塞，PWM 会保持最后值；DWT 停摆检测不能替代看门狗。详见 `docs/known-limitations.md`。

---

## 10. 常见故障排查

| 现象 | 可能原因 | 排查步骤 |
|---|---|---|
| 上电 OLED 无显示 | 3.3V 缺失、I2C 接反、地址不对 | 测 PB6/PB7 电压；`i2cdetect` 看 0x3C；检查 SDA/SCL 是否接反 |
| 启动卡在 `System Init...` | I2C 从机拉死、PCA9685 未接、上拉不足 | 断开 PCA9685/MPU 单独测试 OLED；检查总线上拉；固件已做 9 脉冲恢复 |
| OLED 花屏/偶尔白屏 | 400kHz 线长/干扰 | 降 100kHz、缩短线、OLED 刷新改 500ms |
| 串口无遥测 | 波特率/接线错误、TX/RX 未交叉、蓝牙未连接 | 用 `go run ./host/ioctrl -p <port> monitor`；确认 115200；交换 TX/RX 试 |
| `monitor` 有乱码 | 波特率不匹配或非 v1 帧 | 确认 115200；检查是否旧固件（22 字节帧） |
| 手柄无反应 / `No PS2` | 接收器 5V 供电、SEL 未接低、时序不兼容 | 确认 3.3V 供电与四线顺序；换接收器；观察 LED 是否熄灭 |
| 前轮往反方向打 | 舵机安装方向或 `TurnServo` 范围反向 | 机械翻转舵机臂；或对调 `TurnServo.MinPulseNs/MaxPulseNs`（见 5.4，`PulseToTick` 已支持反转范围） |
| 直行跑偏 | 左右电机差异、机械不对中、轮胎；闭环未标定 | 先检查机械；按 4.4 标定 `maxpulses`/PID；闭环只能补偿部分电机差异 |
| 前进/后退相反 | 电机线或方向线接反 | 交换 AIN1/AIN2 或 BIN1/BIN2 |
| 一侧车轮不转 | TB6612 通道、PWM/方向引脚错、STBY 为低、堵转锁定 | 测 PB8/PB9 有无 20kHz PWM；测 STBY 是否为高；检查 AIN/BIN；`stop` 后重新使能 |
| 两轮都不转但代码运行 | TB6612 STBY 悬空/接 GPIO 未配置 | 模块 STBY 上拉到 3.3V，或填 `config.go` 的 `STBY`+`HasSTBY=true`；测 STBY 电压 |
| OLED 花屏/DMA 后无更新 | DMA 与其他 I2C 事务冲突或线长/上拉不足 | 先 `SetDMA(false)` 回退阻塞；再把 I2C 降 100kHz、缩短线、OLED 刷新改 500ms |
| 编码器计数不变 | A/B 相接错、未上拉、TIM 引脚被占用 | 交换 A/B 看符号；确认 PA6/PA7、PA1/PA0；`monitor` 看 `SpeedL/SpeedR` |
| 前进时 `SpeedL/SpeedR` 为负 | 编码器方向与车轮相反 | 交换 A/B 接线，或改 `EncoderSign` 后重新编译 |
| 闭环速度振荡/跟不上 | `maxpulses` 不准、PID 过大/过小、`SlewLimit` 过小 | 先开环标定满速脉冲，再按 4.4 调 `speedpid` |
| 闭环开启后突然停转、`ready=0` | 堵转锁定或参数未标定 | 架空检查机械；按 4.5 复测；先 `closedloop 0` 确认方向 |
| 超声波总是 `0xFFFF` | Echo 无回波、Trig 时序、DWT 未启用 | OLED 看 `Dist`；示波器看 PB10/PB11；确认 `dwt.Enable` 成功 |
| 超声波距离跳变 | 地面回波、软障碍、云台扫到车体 | 提高安装高度、缩短量程、调整云台角度 |
| 自动避障不触发 | 距离无效（>150ms 无新样本）或红外误判 | 看遥测 `dist` 与 `ir_mask`；确认 `0<=dist<350` |
| 自动避障原地转个不停 | 偏航漂移/IMU 方向错、`UseYaw` 与转向模式不匹配 | 静止校准；修正 `MPUYawSign`；临时 `UseYaw=false` 验证时间兜底 |
| 舵机抖动/复位 | 舵机电源不足、共地不良 | 独立 5–6V 电源、加大电容、单点接地 |
| Link 模式 0.5s 后自动停 | 主机未按 ≤500ms 频率发送 SetDrive/SetWheel | 检查 GUI 保活；`./ioctrl`（或 `go run ./host/ioctrl`）单条命令只续期 500ms |
| Stop 后仍显示 mode=3 | 这是设计行为（Link + ready=false） | 用 `SetMode(3)` 重新进入或切其他模式 |
| 烧录后无反应 | 未共地、BOOT0 状态、SWD 接线 | 检查 BOOT0=0；用 ST-Link 重新烧录；确认 3.3V |
| 运行一段时间复位 | 电机/舵机电流拉低电源 | 分离电源、加电容、检查电池容量 |
