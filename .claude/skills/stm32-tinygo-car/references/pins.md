# 引脚速查（PCB V2）

真相：`firmware/internal/board/board.go`（`Akeman` / `Arcade`）。完整说明见
`docs/hardware.md`。两车共用同一 PCB，仅下表“车特异”项不同。

## 两车共用

| 功能 | 引脚 | 外设 / 模式 |
|------|------|-------------|
| UART1 TX/RX | PA9 / PA10 | 115200 8N1，TTL |
| LED | PC13 | `machine.LED`，输出 |
| 电机 PWM A/B | PB8 / PB9 | TIM4_CH3/CH4，TB6612 默认 20kHz（50µs） |
| 左电机方向 AIN1/AIN2 | PB15 / PB14 | 输出；IN1=1/IN2=0 正转，0/1 反转，0/0 滑行，1/1 刹车 |
| 右电机方向 BIN1/BIN2 | PB13 / PB12 | 输出；同上 |
| TB6612 STBY（可选） | PB0 | 高有效；PCB 默认硬件上拉，`HasSTBY=false` 不配置 |
| 左编码器 A/B | PA6 / PA7 | TIM3_CH1/CH2，4 倍频 |
| 右编码器 A/B | PA1 / PA0 | TIM2，4 倍频 |
| 超声 Trig / Echo | PB10 / PB11 | 输出 / 输入下拉；DWT 测宽 |
| PS2 CLK/SEL/CMD/DAT | PA5 / PA4 / PA3 / PA2 | 软件 SPI；DAT 上拉 |
| 循迹 T1..T4 | PA15 / PB3 / PB4 / PB5 | 输入上拉，低有效 |
| I2C1 SCL/SDA | PB6 / PB7 | 400kHz |
| SWD | PA13 / PA14 | 保留 |

`board.DisableJTAG()` 在启动时关闭 JTAG、保留 SWD，释放 PA15/PB3/PB4 给
Tracking1/2/3；不关 JTAG 时这三路恒无效。

## 车特异

| 功能 | AkeMan | Arcade |
|------|--------|--------|
| 循迹 T5 | **PC1** | **PC14** |
| 前向 IR 左/右 | PC15 / PB1（启用，低有效） | 引脚定义存在但**不配置/不读** |
| MPU6050 | I2C 0x68（启用） | 不使用 |
| 转向舵机 | PCA9685 ch0（1.166–1.833ms + 50µs trim） | 不使用 |
| 声呐舵机 | PCA9685 ch1 | PCA9685 ch1 |
| 默认模式 | Manual | Tracker |
| Auto | 允许 | `AllowAuto=false` |

不要把两车 Tracking5 混用；接错会导致第 5 路无效或读到错误电平。

## I2C / UART / 定时器

| 项目 | 值 |
|------|----|
| I2C1 | 400kHz；SSD1306 `0x3C`、PCA9685 `0x40`、MPU6050 `0x68`（仅 AkeMan） |
| I2C 事务 | OLED 整帧 `0x40+1024B`（DMA1_Channel6/I2C1_TX，约 23ms @400kHz）；DMA 忙时其他事务必须跳过；PCA 4B、MPU 14B |
| UART1 | 115200 8N1；默认 host 端口 `/dev/rfcomm0`（蓝牙）或 `/dev/serial0`（树莓派） |
| TIM4 | TB6612 电机 PWM，默认 20kHz |
| TIM3 / TIM2 | 左 / 右编码器 4 倍频，16 位 ARR=0xFFFF |
| 编码器校验 | 驱动只接受 TIM1=PA8/PA9、TIM2=PA0/PA1（可交换）、TIM3=PA6/PA7、TIM4=PB6/PB7；不匹配启动 panic |
| DWT | PS2 µs 延时与超声回波测宽；解锁写 `DWT_LAR=0xE0001FB0`（M3 通常忽略）；`dwt.Enable()` 失败只降级 |
| PCA9685 | 50Hz；ch0 转向（AkeMan）、ch1 声呐；脉宽换算 12 位 tick |

- TB6612 在 PWM `Configure` 或 `Channel` 失败时启动 panic；引脚接错不得静默
  驱动。STBY 必须为高；`HasSTBY=false` 只适用于硬件上拉的模块。
- 编码器增量每 50ms 读一次，供速度环与遥测共用；不要在遥测里再次 `Get()`。
- 超声 `Take()` 在 `interrupt.Disable()` 临界区内读取并单次消费，避免 ISR
  与主环竞态；无效回波不覆盖最近有效值。
- PS2 手柄类型用 0x45 查询原始编码映射（`DS2_DualShock2=0x03`、
  `DS2_DualShock=0x01`、`DS2_GuitarHero=0x02`、`DS2_DualShockLegacy=0x0C`）。
  Arcade 本地状态分 `ps2Present`（握手）/`ps2OK`（最近读取）/失败计数，
  连续 3 次失败才拆本地 presence 并允许慢速重连。
