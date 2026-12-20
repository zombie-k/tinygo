# Arcade（编码器闭环版 `arcade/enc`）固件

PCB V2 + STM32F103C8T6（Blue Pill）差速编码器闭环版：Arcade 差速混控（`STEER_ARCADE`）、五路循迹、HC-SR04 超声（PCA9685 ch1）、编码器闭环、PS2 手柄与 OLED；**无 MPU6050、无前向 IR、无前轮转向舵机**（编译期 DCE 裁剪，不链入 IMU/避障/转向/云台逻辑）。全车统一上电默认 `MODE_RC`（手动），支持 `AutoLine` / `Offboard`。

## 相对共享运行时的配置特点

- 10ms 共享主循环、UART1、I2C1 仲裁、OLED DMA 与 2500ms IWDG 均委托 [`firmware/internal/apprun`](../../../internal/apprun)，详见 [`docs/stm32-firmware-flow.md`](../../../../docs/stm32-firmware-flow.md)。
- 硬件映射以 `board.PCB`（`Tracking5 = PC14`）为准：电机 TB6612FNG TIM4（PB8/PB9，20kHz），编码器 **左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7）**，声呐舵机 ch1（不写 ch0）；详见 [`docs/hardware.md`](../../../../docs/hardware.md)。
- 速度闭环默认 `Kp=150, Ki=50, Kd=0`（`MaxPulses 370/370`），循迹 `LineKd=0`。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 声明 `apprun.AppSpec` 并以编译期常量 `caps` 委托 `apprun.App.Run` |
| `config.go` | 编译期 `caps`、`control.Config` 标定参数、`board.PCB` 引脚与舵机通道常量 |

## 构建 / 烧录

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/arcade/enc
# 或手动指定 4KB 栈 target（勿用默认 2KB 的 -target=bluepill）
tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/arcade-enc.elf ./firmware/app/arcade/enc
```

## PS2 手柄（全车统一键位）

- `SELECT`（电平）：急停 disarm 并退出 Offboard；`START`（边沿）：非 Offboard 下 arm/disarm。
- `L1` / `L2`：切 `RC` / `AutoLine`；`R1` / `R2` 因未装配避障/转向舵机安全 no-op。
- `△` / `×` / `□`：`level` +10 / -10 / 归零（`0..90`，开机默认 0）；`○`：`RC(!Failsafe)` 声呐回中并清上位机覆盖。
- 左摇杆 `LY` 油门（前推为正）、`LX` 差速转向；右摇杆 `RX` 声呐水平扫角（左推 `180°` .. 居中 `90°` .. 右推 `0°`）；`RY`/`L3`/`R3`/十字键安全 no-op。详见 [`docs/stm32-firmware-flow.md`](../../../../docs/stm32-firmware-flow.md)。
