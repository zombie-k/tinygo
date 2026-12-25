# 硬件真相源：STM32F103C8T6 引脚、总线时序与双车实车标定

> 本文档是全仓**唯一硬件真相源**，与 [firmware/board/board.go](../firmware/board/board.go)、[firmware/app/akeman/config.go](../firmware/app/akeman/config.go) 和 [firmware/app/arcade/config.go](../firmware/app/arcade/config.go) 严格一一对应。任何其他文档不得重复抄写引脚表或标定参数。

## 1. 主控芯片与定时器资源分配

主控采用 **STM32F103C8T6（Blue Pill）**：Cortex-M3 @ `72 MHz`、`64 KB Flash`、`20 KB SRAM`、共 4 个通用/高级定时器（`TIM1`–`TIM4`），全部分配零冲突：

| 定时器 / 计数器 | 唯一归属 | 绑定引脚 / 参数 | 关键约束 |
| :--- | :--- | :--- | :--- |
| **`TIM1`** | TinyGo 系统节拍（`time.Now`/`Sleep`） | 内部时钟 | 必须执行 `sudo ./scripts/patch-tinygo-f103-tick.sh` 将节拍从 `TIM4` 迁至 `TIM1`（`scripts/_tinygo.sh` 构建前强制校验） |
| **`TIM2`** | 左轮 4× 硬件正交编码器 | `PA0` (CH1), `PA1` (CH2) | 硬件滤波 `0xF1F1`，50 ms 采样一次增量 |
| **`TIM3`** | 右轮 4× 硬件正交编码器 | `PA6` (CH1), `PA7` (CH2) | 硬件滤波 `0xF1F1`，50 ms 采样一次增量 |
| **`TIM4`** | TB6612FNG 双路电机 PWM | `PB8` (PWMA), `PB9` (PWMB) | `20 kHz` 无啸叫 PWM；构造后必须二次调用 `board.DisableJTAG()` |
| **`DWT CYCCNT`** | 微秒计时（PS2 软 SPI、HC-SR04、32 位 `TickGrid`） | Cortex-M3 内核周期计数器 | 72 MHz 单周期计数，消除 `int64` 时间戳除法 |
| **`IWDG`** | 硬件独立看门狗 | 内部 LSI（标称 40 kHz） | 配置 `2500 ms` 超时（即使 LSI 偏快至 60 kHz 仍留 ≥1660 ms 裕量），每 10 ms 喂狗 |

## 2. 自研 PCB 完整引脚映射（`board.PCB`）

| 子系统 | 信号名 | STM32 引脚 | 电气属性与注意事项 |
| :--- | :--- | :---: | :--- |
| **UART1（协议与日志）** | `TX` / `RX` | `PA9` / `PA10` | `115200 8N1`；RX 走中断 128B 环，TX 走 `DMA1_Channel4` 128B 环 |
| **状态 LED** | `LED` | `PC13` | Blue Pill 板载 LED，低电平点亮，1 Hz 心跳翻转 |
| **TB6612FNG 电机驱动** | `PWMA` / `PWMB` | `PB8` / `PB9` | `TIM4` 20 kHz PWM；左轮 A / 右轮 B |
| | `AIN1` / `AIN2` | `PB14` / `PB15` | 左轮 H 桥方向脚，`EarlyInit` 上电立即拉低防微动 |
| | `BIN1` / `BIN2` | `PB13` / `PB12` | 右轮 H 桥方向脚，`EarlyInit` 上电立即拉低防微动 |
| | `STBY` | `PB0` | PCB V2 已硬件上拉 `3.3 V`（双车 `MOTOR_HAS_STBY = false`） |
| **正交编码器** | `EncLA` / `EncLB` | `PA0` / `PA1` | `TIM2` 硬件正交解码 |
| | `EncRA` / `EncRB` | `PA6` / `PA7` | `TIM3` 硬件正交解码 |
| **HC-SR04 超声测距** | `Trig` / `Echo` | `PB10` / `PB11` | `Trig` 12 µs 推挽触发；`Echo` EXTI 双沿 + DWT，>8 边沿 EMI 熔断 |
| **前向红外避障** | `IRLeft` / `IRRight` | `PC15` / `PB1` | 上拉输入，**低电平有效**（遮挡为 `true`） |
| **PS2 手柄（软 SPI）** | `CLK` / `SEL` / `CMD` / `DAT` | `PA5` / `PA4` / `PA3` / `PA2` | DWT 微秒时序，由锁定驱动 `ps2/playstation.go` 独占驱动 |
| **5 路红外循迹** | `Tracking1..5` | `PA15`, `PB3`, `PB4`, `PB5`, `PC14` | 上拉输入，**低有效**；`Tracking1..3` 复用 JTAG 引脚，须调用 `DisableJTAG()`（保留 SWD `PA13`/`PA14`） |
| **I2C1 共享总线** | `SCL` / `SDA` | `PB6` / `PB7` | `400 kHz` 快速模式，挂载 3 颗从设备，具备 9 时钟硬件总线挂死恢复 |

## 3. I2C1 总线设备与 PCA9685 舵机通道

### 3.1 I2C1 设备地址与时序预算（400 kHz）

| 从设备 | 7 位 I2C 地址 | 轮询 / 刷新周期 | 单次物理总线耗时 | 防饥饿调度策略 |
| :--- | :---: | :---: | :---: | :--- |
| **MPU6050 IMU** | `0x68` | `20 ms` (50 Hz) | `~0.10 ms`（2B 陀螺轴突发读） | 每偶数拍优先通过 `i2cbus.RunControl` 独占读取 |
| **PCA9685 PWM** | `0x40` | 按需（舵机值变化才写） | `~0.15 ms` / 通道 | `ApplyDrive` 统一单写，绝不同拍双写同一通道 |
| **SSD1306 OLED** | `0x3C` | `20 ms` 推进 1 页（8 页 = `160 ms` / 6.25 FPS） | **`2.90 ms`**（`129 B × 9 / 400 kHz`，`DMA1_Ch6`） | 紧接每 20 ms MPU 读完与舵机写完后发起 1 页 DMA；`2.90 ms ≪ 19 ms` 充裕空窗，**零抢占、零截断、零撕裂** |

### 3.2 PCA9685 50 Hz 舵机通道唯一约定

| 通道 | 功能 | 脉宽范围 | 极性与中位约定 |
| :---: | :--- | :--- | :--- |
| **`ch0`** | 前轮转向舵机（仅 AkeMan） | `1167..1833 µs` | 中位 `1500 µs + Trim 50 µs = 1550 µs`；Arcade 未装配（`CAP_STEER_SERVO=0`） |
| **`ch1`** | 声呐扫描舵机 | `500..2500 µs` | 正前 `90°`（`1500 + Trim 50 = 1550 µs`），扫描扇区 `[180°, 135°, 45°, 0°]` |
| **`ch2`** | 二维云台水平轴（Yaw） | `611..2389 µs` (`10°..170°`) | 中位 `90°`（`1500 µs`），`Invert=true`（硬件倒装镜像，逻辑 `>90°` 向右、`<90°` 向左） |
| **`ch3`** | 二维云台俯仰轴（Pitch） | `667..2444 µs` (`15°..175°`) | **AkeMan 水平中位 `75°`（`1333 µs`）**；**Arcade 水平中位 `80°`（`1389 µs`）**；越小越抬头、越大越低头 |

## 4. AkeMan / Arcade 双车实车标定参数表

| 参数分组 | 参数项 | AkeMan (`akeman/config.go`) | Arcade (`arcade/config.go`) |
| :--- | :--- | :--- | :--- |
| **能力与模式** | 编译期 `caps` | `0x01FF`（全 9 位含 `CAP_STEER_SERVO`） | `0x01FE`（8 位，无 `CAP_STEER_SERVO`） |
| | `DefaultSteer` / `MaxLevel` | `STEER_ACKERMANN` / `90%` | `STEER_ARCADE` / `90%` |
| **电机极性** | `InvertLeft` / `InvertRight` / `SwapLR` | `true` / `false` / `false` | `true` / `false` / `false` |
| **云台 (`ch2`/`ch3`)** | Pitch `[Min, Mid, Max]` | `[15°, 75°, 175°]` (`667 / 1333 / 2444 µs`) | `[15°, 80°, 175°]` (`667 / 1389 / 2444 µs`) |
| | Yaw `[Min, Mid, Max]`, `Invert` | `[10°, 90°, 170°]`, `Invert=true` | `[10°, 90°, 170°]`, `Invert=true` |
| | `SlewDegPerTick` / `ManualStepTicks` | `2°/10ms (200°/s)` / `2 (50°/s)` | `2°/10ms (200°/s)` / `2 (50°/s)` |
| **IMU 方向** | `IMUYawAxis` / `IMUYawSign` / `Avoid.YawSign` | `YAW_AXIS_X` / `+1` / `+1`（CCW 左转为正） | `YAW_AXIS_X` / `+1` / `+1`（CCW 左转为正） |
| **速度闭环 (50ms, ‰)** | `MaxPulsesL` / `MaxPulsesR` | `422` / `418` | `370` / `370` |
| | `Kp` / `Ki` / `Kd` (`×1000`) | `750` / `200` / `0` | `560` / `180` / `0` |
| | `MinPWM` / `SlewLimit` / `StallPWM` / `StallCycles` | `5` / `25%/50ms` / `60%` / `20 (1.0s)` | `5` / `30%/50ms` / `60%` / `20 (1.0s)` |
| **自动避障** | `ObstacleDistThresholdMM` / `ScanSettleMs` | `350 mm` / `380 ms` | `350 mm` / `380 ms` |
| | `TankTurnSpeedPct` / `TurnToleranceCentiDeg` | `50%` / `150 (1.50°)` | `35%` / `150 (1.50°)` |
| | `Turn45/90/180TimeoutMs` | `2500 / 3000 / 4000 ms` | `1500 / 2200 / 3500 ms` |
| **航向保持 PID** | `Kp` / `Ki` / `Kd` / `Deadband` / `MaxTurn` | `85` / `15` / `90` / `150 (1.5°)` / `15%` | `85` / `15` / `90` / `150 (1.5°)` / `15%` |
| **五路循迹 PID** | `Kp` / `Ki` / `Kd` / `LostMs` / `Order` | `300` / `0` / `800` / `200 ms` / `TRACKING1_LEFTMOST` | `300` / `0` / `800` / `200 ms` / `TRACKING1_LEFTMOST` |
| **安全门控** | `IRThrottleLimit` / `LinkTimeoutMs` / `OffboardObstacleGate` | `30%` / `500 ms` / `true` | `30%` / `500 ms` / `true` |

## 5. STM32F103C8T6 20 KB SRAM 架构预算拆解

通过三项底层优化（**单协程消除第 2 个 4 KB 协程栈** + **OLED 单缓冲 `[8]pageFrame` 1,032 B** + **`.rodata` 常量字库 `const font5x7Data` 省 475 B**），运行时 SRAM 峰值获得充裕余量：

| 内存分量 | 占用大小 | 说明 |
| :--- | ---: | :--- |
| 静态 `.data + .bss`（含静态 `App` 与单缓冲 OLED） | `6,176 B` | 硬红线 `≤ 12,288 B`（详见 [verification.md](verification.md)） |
| MSP / ISR 中断栈（`targets/bluepill-4k.ld`） | `2,048 B` | 覆盖硬件异常与 4 级中断嵌套 |
| 单主协程栈（`targets/bluepill-4k.json`） | `4,096 B` | `App.Run` 实测栈帧仅 `816 B`（AkeMan）/ `800 B`（Arcade） |
| 驱动对象与运行时裕量 | `~8,160 B` 可用 | 总计 `20,480 B`，安全裕量充裕 |

## 6. 核心硬件物料清单（BOM 摘要）

| 类别 | 规格型号 | 数量 / 用途 |
| :--- | :--- | :--- |
| 主控与调试 | STM32F103C8T6 Blue Pill + ST-Link V2（SWD） | 1 套，实时控制主控与烧录 |
| 边缘计算（可选） | Raspberry Pi 4B/5 + CSI 摄像头模组（倒装，ISP 180°） | 1 套，运行 `edge/agent` 与 ONNX 视觉 |
| 动力与驱动 | TB6612FNG 双路 H 桥 + 带霍尔 AB 正交编码器直流减速电机 ×2 | 驱动与 50ms 速度闭环/里程 |
| 舵机与云台 | PCA9685 16 路 12-bit I2C PWM 模块 + 转向/声呐/2D 云台舵机（3–4 个） | `ch0`–`ch3` 统一驱动，独立 5V BEC 供电 |
| 感知传感器 | MPU6050（6 轴 IMU）、HC-SR04 超声波、前向红外开关 ×2、5 路红外循迹排传感器 | 姿态、避障、防撞与循迹 |
| 人机与通信 | SSD1306 0.96" I2C OLED、PS2 无线手柄接收器、USB-TTL 或 HC-05/06 蓝牙模块 | 本地仪表盘、遥控与串口/SPP 通信 |
| 供电系统 | 3S 锂电池 + 5V/3A DC-DC（舵机/逻辑隔离供电）+ 3.3V LDO | 电机大电流与逻辑/舵机共地不互相拉垮 |

## 7. 配套交互式原理动画

- I2C1 400 kHz 总线防饥饿（旧 1025B 23.06 ms vs 新 129B 2.90 ms 单页 DMA）、USART1 `DMA1_Ch4` 非阻塞发包与 2500 ms IWDG 看门狗：[01-stm32-realtime-bus-sched.html](animations/01-stm32-realtime-bus-sched.html)（更多动画见 [animations/README.md](animations/README.md)）
