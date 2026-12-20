# Arcade 固件

PCB V2 + STM32F103C8T6（Blue Pill）全功能差速车（`STEER_ARCADE`）：开启除前轮转向舵机（`CAP_STEER_SERVO`）外的全部外设能力——编码器速度闭环、MPU6050 偏航 + 巡航航向保持、五路循迹、前向双 IR、超声扫描舵机（ch1）、自动避障、二维相机云台（ch2 水平 Yaw / ch3 俯仰 Pitch）、PS2 手柄与 OLED。上电默认 `MODE_RC`（手动），支持 `AutoLine` / `AutoAvoid` / `Offboard`（含视觉跟随）。

## 相对共享运行时的配置特点

- 10ms 共享主循环、UART1 RX/TX、I2C1 总线仲裁、统一 8 行 OLED DMA 与 2500ms IWDG 均委托 [`firmware/internal/apprun`](../../internal/apprun)；通过编译期常量 `caps`（不含 `CAP_STEER_SERVO`）由 LLVM DCE 彻底裁剪 `TurnPulseNs`、`AckermannMix` 与 ch0 前轮转向代码，详见 [`docs/stm32-firmware-flow.md`](../../../docs/stm32-firmware-flow.md)。
- 硬件引脚与 PCA9685 通道统一以 `board.PCB`（`Tracking5 = PC14`）为单一真相源：电机 TB6612FNG TIM4（PB8/PB9，20kHz），编码器 **左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7）**，PCA9685 **ch1 声呐舵机**（trim `+50µs`）、**ch2 云台 Yaw**（`10–170°`，`YAW_INVERT=true`，居中 `90°`）、**ch3 云台 Pitch**（`15–175°`，居中 `80°`）；ch0 未启用（`DEV_STEERING` `0x01/0x02/0x03` 返回 `RESULT_UNSUPPORTED`，`0x04` 云台正常生效）。详见 [`docs/hardware.md`](../../../docs/hardware.md)。
- **编码器闭环与无编码器底盘兼容**：速度闭环默认开启（`Enabled=true`，`Kp=150, Ki=50, Kd=0`，`MaxPulses 370/370`，50ms 周期）；用于无编码器 TT 马达底盘时，通过上位机发送 `CMD_CHASSIS_SET_CLOSED_LOOP(0)` 即可动态切回开环斜坡（并配合 IMU 航向保持巡航）。
- **视觉跟随**：直接使用本固件进入 `MODE_OFFBOARD` 即可配合树莓派 `edge/agent -vision` 进行二维云台 + 底盘串级跟随（`OffboardObstacleGate=true`，含前向 IR 限速与 350mm/30mm 滞回超声急停），详见 [`docs/person-follow.md`](../../../docs/person-follow.md)。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 声明 `apprun.AppSpec` 并以编译期常量 `caps` 委托 `apprun.App.Run` |
| `config.go` | 编译期 `caps`（无 `CAP_STEER_SERVO`）、`control.Config` 标定参数、`board.PCB` 映射与电机极性 |

## 构建 / 烧录

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/arcade
# 或手动指定 4KB 栈 target（勿用默认 2KB 的 -target=bluepill）
tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/arcade.elf ./firmware/app/arcade
```

## PS2 手柄（全车统一键位）

- `SELECT`（电平）：全局急停 disarm、退出 Offboard 并平滑回中声呐与云台；`START`（边沿）：非 Offboard 下 arm/disarm（arm 清除锁存 failsafe）。
- `L1` / `L2` / `R1`：切 `RC` / `AutoLine` / `AutoAvoid`（切模式必 disarm）；`R2` 无转向舵机安全 no-op。
- `△` / `×`：`level` ±10（`0..90`，开机默认 0）；`□`：`level` 一键归零；`○`：`RC(!Failsafe)` 声呐与云台一键回中并清除上位机覆盖。
- 十字键 `↑↓←→`：`RC(!Failsafe)` 手动微调二维云台 Pitch/Yaw（20ms/° = 50°/s，`SELECT` 拍严格压过）；左摇杆 `LY` 油门（前推为正）、`LX` 差速转向；右摇杆 `RX` 声呐水平扫角（左推 `180°` .. 居中 `90°` .. 右推 `0°`）；`RY`/`L3`/`R3` 安全 no-op。详见 [`docs/stm32-firmware-flow.md`](../../../docs/stm32-firmware-flow.md)。
