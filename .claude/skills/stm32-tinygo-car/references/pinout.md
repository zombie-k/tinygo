# 引脚速查

以 `docs/hardware.md` 与各车 `app/stm32/*/main.go` 为准；本表只做速查。

## 两车公共引脚

| 功能 | 引脚 | 外设/模式 | 说明 |
|---|---|---|---|
| UART1 TX/RX | PA9 / PA10 | UART1 | 115200 8N1 |
| LED | PC13（`machine.LED`） | 推挽输出 | 高=运行/失联，低=PS2 已连接 |
| 左电机 PWM | PB8 | TIM4 CH3 | 100Hz |
| 右电机 PWM | PB9 | TIM4 CH4 | 100Hz |
| 左电机方向 | PB15 / PB14 | 推挽输出 | AIN1 / AIN2，反相 |
| 右电机方向 | PB13 / PB12 | 推挽输出 | BIN1 / BIN2，反相 |
| 超声 Trig / Echo | PB10 / PB11 | 输出 / 输入下拉+中断 | Echo 宽度由 DWT 计时 |
| PS2 CLK/SEL/CMD/DAT | PA5 / PA4 / PA3 / PA2 | 软件 SPI | DAT 上拉；接收器必须 3.3V |
| 循迹 1–4 | PA15 / PB3 / PB4 / PB5 | 上拉输入 | 低有效；需 `DisableJTAG()` |
| I2C1 SCL/SDA | PB6 / PB7 | 复用开漏 | 400kHz |
| 左编码器 A/B | PA6 / PA7 | TIM3 CH1/CH2 | 硬件正交，4 倍频 |
| 右编码器 A/B | PA1 / PA0 | TIM2 CH2/CH1 | 硬件正交，4 倍频 |

## 两车差异引脚

| 功能 | akeman | arcade | 备注 |
|---|---|---|---|
| 循迹 5 | PC1 | PC14 | 接线勿混 |
| 红外左 / 右 | PC15 / PB1 | 无 | 上拉、低有效、中断 |
| MPU6050 | I2C1 0x68 | 无 | 垂直安装，使用 Y 轴 |
| PCA9685 通道 0 | 前轮转向（1.166–1.833ms） | 未使用 | `TurnChannel=0` |
| PCA9685 通道 1 | 超声波云台（0.5–2.5ms） | 同左 | `UltrasonicChannel=1` |

## 外设与中断占用

| 资源 | 占用者 |
|---|---|
| TIM4 | L298N PWM（100Hz） |
| TIM3 / TIM2 | 左 / 右编码器（编码器模式 3，ARR=0xFFFF） |
| GPIO 中断 | 超声 Echo（PB11）；红外 PC15/PB1（仅 akeman） |
| DWT | 微秒延时、超声计时、PS2 时序、akeman 10ms 节拍 |
| I2C1 | OLED 0x3C、PCA9685 0x40、MPU6050 0x68（仅 akeman） |

## 供电要点

- 逻辑 3.3V；L298N 逻辑 5V，电机电源按电机额定（7.4–12V）。
- PCA9685 VCC 5V，舵机 V+ 用独立 5–6V，不要从主控 5V 取大电流。
- **PS2 接收器、红外模块必须 3.3V**：统一按 3.3V 逻辑设计；PC13–PC15 明确非 FT（非 5V 容忍），其余引脚按数据手册确认；5V 模块需确认电平/开漏。
- 所有模块必须共地；电机/舵机大电流回路与逻辑地单点汇合。
- 详细接线、舵机标定与故障排查见 `docs/hardware.md`。
