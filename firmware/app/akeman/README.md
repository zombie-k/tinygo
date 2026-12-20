# AkeMan 固件

PCB V2 + STM32F103C8T6（Blue Pill）完整车：阿克曼转向（支持 RC 静止按 `R2` 切换差速 `STEER_ARCADE`）+ 前轮转向舵机（PCA9685 ch0）、五路循迹、HC-SR04 超声（PCA9685 ch1 扫描舵机）、前向双 IR、MPU6050 偏航、编码器闭环、PS2 手柄与 OLED。上电默认 `MODE_RC`（手动），支持 `AutoLine` / `AutoAvoid` / `Offboard`。

## 相对共享运行时的配置特点

- 10ms 共享主循环、UART1 RX/TX、I2C1 总线仲裁、OLED DMA 与 2500ms IWDG 均委托 [`firmware/internal/apprun`](../../internal/apprun)，通过编译期常量 `caps` 裁剪未装配外设（不链入云台逻辑），详见 [`docs/stm32-firmware-flow.md`](../../../docs/stm32-firmware-flow.md)。
- 硬件映射以 `board.PCB`（`Tracking5 = PC14`）为准：电机 TB6612FNG TIM4（PB8/PB9，20kHz），编码器 **左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7）**，转向舵机 ch0（`1.166–1.833ms`，trim `+50µs`），声呐舵机 ch1；详见 [`docs/hardware.md`](../../../docs/hardware.md)。
- 速度闭环默认 `Kp=180, Ki=50, Kd=0`（`MaxPulses 422/418`），50ms 周期。
- **MPU6050 锁存策略**：启动先探测健康并等待 2 秒静止校准；仅校准成功后置位锁存标志（`IMUOK = 存在 && 校准锁存 && 当前 Healthy`）。若启动或校准失败，本次上电不再信任 yaw，避障转弯退回时间兜底；`YawSign` 仅在 control 层应用一次。
- **转向策略与避障**：上电默认 `STEER_ACKERMANN`（OLED 显示 `AK`）；`MODE_RC` 未武装或静止（`|LY|<5`）按 `R2` 切换 `STEER_ARCADE`（OLED 显示 `AR`，前轮回中 90°，可原地差速转）；自动避障转向统一走 `STEER_ARCADE` 原地转向（前轮自动回正 90°）。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 声明 `apprun.AppSpec` 并以编译期常量 `caps` 委托 `apprun.App.Run` |
| `config.go` | 编译期 `caps`、`control.Config` 标定参数、`board.PCB` 引脚与舵机/电机常量 |

## 构建 / 烧录

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/akeman
# 或手动指定 4KB 栈 target（勿用默认 2KB 的 -target=bluepill）
tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/akeman.elf ./firmware/app/akeman
```

## PS2 手柄（全车统一键位）

- `SELECT`（电平）：全局急停 disarm 并退出 Offboard；`START`（边沿）：非 Offboard 下 arm/disarm（arm 清除锁存 failsafe）。
- `L1` / `L2` / `R1`：切 `RC` / `AutoLine` / `AutoAvoid`（切模式必 disarm）；`R2`：`RC` 未武装或静止（`|LY|<5`）切换 `AK` ↔ `AR`。
- `△` / `×`：`level` ±10（`0..90`，开机默认 0）；`□`：`level` 一键归零；`○`：`RC(!Failsafe)` 声呐/舵机一键回中并清除上位机覆盖。
- 左摇杆 `LY` 油门（前推为正）、`LX` 转向（`SteeringGainPct=100`）；右摇杆 `RX` 声呐水平扫角（左推 `180°` .. 居中 `90°` .. 右推 `0°`）；`RY`/`L3`/`R3`/十字键保持安全 no-op。详见 [`docs/stm32-firmware-flow.md`](../../../docs/stm32-firmware-flow.md)。
