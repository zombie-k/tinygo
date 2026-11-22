# 05 — 代码实现说明（注释级）

> 目标：后人打开仓库即可理解「为何这样写」。覆盖正式双车路径。  
> 入口：`app/stm32/akeman/{car.go,avoid.go}`、`app/stm32/arcade/car.go`。

---

## 1. 总览与数据流

```
PS2 / UART协议 / 循迹 / 超声波+IR / MPU
        │
   模式仲裁（operateMode + ready + level）
        │
   UpdateCarState(throttle, turn)
        ├─ PCA9685 ch0 转向舵机
        └─ L298N 左右轮 PWM+方向
   PCA9685 ch1 超声波舵机（手动/避障扫描）
        │
   OLED +（Arcade）遥测 UART
```

**为何两车算法不同：** AkeMan 前轮有转向舵机，后轮用「内侧减速」差速配合；Arcade 同样有舵机（现已启用），但电机侧仍用经典 ArcadeDrive（油门±转向混到两轮）。重写时可统一，但当前保留现场可跑行为。

---

## 2. 板级与引脚（`pkg/board`）

```go
// 为何 DisableJTAG：PCB 把循迹接到 PA15/PB3/PB4，这些脚默认是 JTAG。
// SWJ_CFG=010 关 JTAG 留 SWD，才能当 GPIO，同时还能 SWD 烧录。
tool.DisableJTAG()
```

| 功能 | 脚 | 备注 |
|------|----|------|
| UART1 | 默认 PA9/10 | 115200 调试/遥测 |
| I2C1 | PB6/PB7 | OLED 0x3C、PCA9685 0x40、MPU 0x68 |
| 电机 PWM | PB8/PB9 TIM4 | |
| 电机方向 | PB15..PB12 | IN1..IN4 |
| 超声波 | PB10/PB11 | Trig/Echo |
| IR | PC15 / PB1 | Active Low |
| PS2 | PA5..PA2 | CLK SEL CMD DAT |
| 循迹 1–4 | PA15 PB3 PB4 PB5 | |
| 循迹 5 | **PC1 AkeMan / PC14 Arcade** | 布线差异 |

---

## 3. 初始化顺序（为何这个顺序）

1. **JTAG→UART/LED**：最早释放脚、建立日志。  
2. **DWT**：其后所有 µs 级延时（PS2 bitbang、超声波脉宽）依赖 CYCCNT。  
3. **UART 收包协程**：尽早挂上，上位机可在校准期间发舵机命令。  
4. **I2C**：AkeMan 100kHz（MPU 对时序敏感）；Arcade 400kHz + RecoverI2C（总线曾被拖死时恢复）。  
5. **MPU 校准（仅 AkeMan）**：必须静止；阻塞 2s+采样换零偏。  
6. **电机 Stop**：防上电乱转。  
7. **PCA9685 / OLED / 超声 / IR / 循迹 / PS2**：外设就绪后再进主循环。  
8. **InitJoyStack**：失败不 `return`，便于无手柄测传感器。

---

## 4. 主循环调度

### AkeMan

| 源 | 周期 | 职责 |
|----|------|------|
| 循环顶预触发 | 相对 avoid 周期提前 47ms | Trigger 阻塞约 12µs 高电平；回波由 ISR 收 |
| avoidTicker | 50ms | `GetDistance` + Auto 状态机 |
| ps2Ticker | 50ms | 手柄与 Manual |
| trackerTicker | 10ms | 循迹 PID（更快跟上线） |
| ticker | 100ms | UI / 遥测包（不 TX） |
| mpuTicker | 100ms | 积分偏航 |

**为何预触发：** `Trigger()` 后回波最远约数 ms～几十 ms；在读距前发出，避免状态机里再阻塞。

### Arcade

无 avoid/mpu；遥测与读距在 100ms ticker；预触发提前 50ms。

---

## 5. 控制算法说明

### 5.1 `ready` 联锁

```go
// 为何：防止未准备好时电机/舵机乱动。AkeMan: START 切换；Arcade: START=true / SELECT=false。
if !ready { driver.SetArcadeDrive(0,0); return }
```

### 5.2 `level`（0..90，步进 10）

手柄档位。Manual：`throttle = stick * level / 100`。Tracker/Auto：直接把 `throttle = level`。

### 5.3 AkeMan `UpdateCarState`（内侧减速）

```text
turn>0（右打）：左轮=base，右轮=base*(100-turn)/100
turn<0（左打）：右轮=base，左轮=base*(100+turn)/100
舵机：TurnPulseFromStick(turn, +50_000ns)  // 机械中位微调
```

**为何不用 SetArcadeDrive：** 前轮转向时后轮用「减速内侧」更接近阿克曼；对转留给坦克避障。

### 5.4 Arcade `UpdateCarState`

```text
舵机：TurnPulseFromStick(turn, 0)
电机：SetArcadeDrive(throttle, turn)  // L=th+tu, R=th-tu
```

### 5.5 循迹 PID

```text
误差 = 触发探头权重均值；权重 [200,100,0,-100,-200]
output = PID.Compute(0, err)   // 系数放大 1000
turn = output / 1000
maxTurn = clamp(level*2, 30, 100)  // 低速时仍给最小转向能力，防打转
```

AkeMan：`PID(300,0,800)`；Arcade：`PID(300,0,0)`（无 D）。

### 5.6 避障状态机（AkeMan `avoid.go`）

```text
巡航 --(距<350mm 或 IR)--> 停车
  --> 舵机转到 左90/左45/右45/右90，各等 Settle 500ms，采样距离
  --> IR 占用则对应侧距离置 0
  --> 选最大距离方向；若仍 <350 → 180° 调头
  --> 坦克（默认）或弧线转弯；时间到 或 yaw 达标 → 回中 → 巡航
```

**为何非阻塞：** 单线程 select；每 50ms 推进一步，不 `time.Sleep` 卡死手柄。

**超声波舵机角：** 机械零点偏 90°（`UltrasonicAngleShift`），故“左 90°”写成 `90+90=180` 等。

---

## 6. 传感器与驱动细节

### 超声波

- Echo Toggle ISR 用 DWT 记高低沿周期差 → ns → mm（`*1715/1e7`）。  
- `GetDistance` 消费一次新数据，否则 -1。  
- **避障触发已改为 `dist>=0 && dist<阈值`**，避免无回波当障碍。

### IR / SensorHub

- 上拉输入，ActiveLow：有障=Low→mask 置位。  
- PinToggle 中断更新 atomic mask。

### 电机 L298N 抽象

- 方向脚高低决定正反；PWM 占空比 = `|speed|/100 * Top`。  
- 软件类型名 `L298N`；PCB 若为 TB6612，脚位语义通常同类（PWM+IN1/IN2），未改类型以免无证据改抽象。

### PCA9685

- 20ms 周期；tick = pulse_us * 4096 / 20000。  
- ch0 转向限 约 60–120°；ch1 超声波 0–180° 映射。

### MPU6050

- 选定轴角速度积分得 yaw；死区滤漂。  
- `GetYawCentiDeg`：0.01°，避障比较用 ±9000/±18000。

---

## 7. 通信协议（`pkg/ioctrl`）

```
55 AA|AB|AC | Type | Cmd | Payload[16] | XOR | ED
```

- 固件 RX（Magic1=0xAA）：目前处理 `DevServo` + `ServoCmdSetAngle`。  
- 固件 TX（Arcade）：`DevSensorTelemetry` 响应帧，Payload=4×u16 测距 + u32 mask + u32 reserved。  
- AkeMan：**构造但不发送**（刻意）。

**实现坑：** AkeMan 读角度用 `Uint32(payload[4:8])`，Arcade 用 `Uint16`——上位机需对齐（见审查 P1）。

---

## 8. 文件职责速查

| 文件 | 职责 |
|------|------|
| `akeman/car.go` | 启动、主循环、Manual/Tracker、底盘更新、UART RX |
| `akeman/avoid.go` | Auto 避障 FSM 与相关常量 |
| `arcade/car.go` | 简化启动与 Manual/Tracker |
| `pkg/board` | 引脚表 |
| `pkg/servoctrl` | 舵机换算 |
| `sensor/motor` | H 桥驱动（+未接线的闭环 Controller） |
| `sensor/ultrasonic` | HC-SR04 |
| `sensor/tracking` | 5 路误差 |
| `pkg/remote` | PS2 |
| `pkg/device` | 数字传感器 Hub |
| `pkg/ioctrl` | 帧协议 |
| `pkg/display` | OLED |
| `pkg/encoder` | 硬件正交编码器 |
| `sensor/mpu6050` | 姿态偏航 |

---

## 9. 编译与烧录

```bash
tinygo build -target=bluepill -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -o /tmp/arcade.elf ./app/stm32/arcade
tinygo flash -target=bluepill ./app/stm32/akeman
```
