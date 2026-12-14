# Arcade 固件

PCB V2 + STM32F103C8T6（Blue Pill）简化车：Arcade 差速混控、五路循迹、HC-SR04 超声（PCA9685 ch1）、编码器闭环、PS2 手柄与 OLED；**无 MPU6050、无前向 IR、无前轮转向舵机**，因此禁用自动避障（`AllowAuto=false`），上电默认进入 `MODE_AUTO_LINE`（循迹）。

## 相对共享运行时的配置特点

- 10ms 共享主循环、UART1、I2C1 仲裁、OLED DMA 与 2500ms IWDG 均委托 [`firmware/internal/apprun`](../../internal/apprun)，详见 [`docs/stm32-firmware-flow.md`](../../../docs/stm32-firmware-flow.md)。
- 硬件映射以 `board.Arcade`（与 `board.Akeman` 同板，`Tracking5 = PC14`）为准：电机 TB6612FNG TIM4（PB8/PB9，20kHz），编码器 **左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7）**，声呐舵机 ch1（不写 ch0）；详见 [`docs/hardware.md`](../../../docs/hardware.md)。
- 速度闭环默认 `Kp=150, Ki=50, Kd=0`（`MaxPulses 370/370`），循迹 `LineKd=0`。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 声明 `apprun.AppSpec` 并委托 `apprun.App.Run` 统一初始化与 10ms 主循环 |
| `config.go` | `control.Config` 标定参数、`board.Arcade` 引脚与舵机通道常量 |

## 构建 / 烧录

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/arcade
# 或手动指定 4KB 栈 target（勿用默认 2KB 的 -target=bluepill）
tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/arcade.elf ./firmware/app/arcade
```

## PS2 手柄

- `START`：非 Offboard 下 arm/disarm；`SELECT`：急停 disarm 并退出 Offboard。
- `L1` / `L2`：切 `RC` / `AutoLine`；`R1` / `Square` 因 `AllowAuto=false` 始终忽略（非 Offboard 与 Offboard 下均不切换）。
- `Triangle` / `Cross`：`level` ±10（`0..90`，开机默认 0）；`R2`：`level` 归零。
- 左摇杆 `LY` 油门（前推为正）、`LX` 转向；右摇杆 `RY` 声呐舵机（`0..180°`，中位 90°）。详见 [`docs/implementation.md`](../../../docs/implementation.md)。
