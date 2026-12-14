# AkeMan 固件

PCB V2 + STM32F103C8T6（Blue Pill）完整车：Ackermann 差速 + 前轮转向舵机（PCA9685 ch0）、五路循迹、HC-SR04 超声（PCA9685 ch1 扫描舵机）、前向双 IR、MPU6050 偏航、编码器闭环、PS2 手柄与 OLED。上电默认 `MODE_RC`（手动），支持 `AutoLine` / `AutoAvoid` / `Offboard`。

## 相对共享运行时的配置特点

- 10ms 共享主循环、UART1 RX/TX、I2C1 总线仲裁、OLED DMA 与 2500ms IWDG 均委托 [`firmware/internal/apprun`](../../internal/apprun)，详见 [`docs/stm32-firmware-flow.md`](../../../docs/stm32-firmware-flow.md)。
- 硬件映射以 `board.Akeman`（`Tracking5 = PC14`）为准：电机 TB6612FNG TIM4（PB8/PB9，20kHz），编码器 **左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7）**，转向舵机 ch0（`1.166–1.833ms`，trim `+50µs`），声呐舵机 ch1；详见 [`docs/hardware.md`](../../../docs/hardware.md)。
- 速度闭环默认 `Kp=180, Ki=50, Kd=0`（`MaxPulses 422/418`），50ms 周期。
- **MPU6050 锁存策略**：启动先探测健康并等待 2 秒静止校准；仅校准成功后置位锁存标志（`IMUOK = 存在 && 校准锁存 && 当前 Healthy`）。若启动或校准失败，本次上电不再信任 yaw，避障转弯退回时间兜底；`YawSign` 仅在 control 层应用一次。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 声明 `apprun.AppSpec` 并委托 `apprun.App.Run` 统一初始化与 10ms 主循环 |
| `config.go` | `control.Config` 标定参数、`board.Akeman` 引脚、舵机通道与电机校准常量 |

## 构建 / 烧录

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/akeman
# 或手动指定 4KB 栈 target（勿用默认 2KB 的 -target=bluepill）
tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/akeman.elf ./firmware/app/akeman
```

## PS2 手柄

- `START`：非 Offboard 下 arm/disarm（arm 清除锁存 failsafe）；`SELECT`：急停 disarm 并退出 Offboard。
- `L1` / `L2` / `R1`（或 `Square`）：切 `RC` / `AutoLine` / `AutoAvoid`（切模式必 disarm）。
- `Triangle` / `Cross`：`level` ±10（`0..90`，开机默认 0）；`R2`：`level` 归零。
- 左摇杆 `LY` 油门（硬件层已取反，前推为正）、`LX` 转向（`SteeringGainPct=100`，不随 `level` 缩放）；右摇杆 `RY` 声呐舵机（`0..180°`，中位 90°）。详见 [`docs/implementation.md`](../../../docs/implementation.md)。
