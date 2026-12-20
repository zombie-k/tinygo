# Arcade（TT 两轮马达版 `arcade/tt`）固件

与全车共用自研 PCB（`board.PCB`，`Tracking5 = PC14`）+ STM32F103C8T6。两轮 TT 马达、**无编码器、无前轮转向舵机**（编译期 DCE 裁剪，不链入编码器/转向舵机/云台逻辑）：差速混控（`STEER_ARCADE`）+ 10ms 开环斜坡 PWM；外设含五路循迹、HC-SR04（扫描舵机 ch1）、前向 IR、MPU6050（含 Auto 巡航航向保持 PID）、PS2 与 OLED。上电默认 `MODE_RC`，支持 `AutoLine` / `AutoAvoid` / `Offboard`。

## 相对 AkeMan 的差异

| 项 | `arcade/tt` |
|----|-------------|
| 转向策略 | `STEER_ARCADE`（无 `CAP_STEER_SERVO`，不写 PCA9685 ch0） |
| 速度环 | 开环（无 `CAP_ENCODERS`，10ms 斜坡 `SlewLimit=6`） |
| 编码器 | 不初始化 TIM2/TIM3（DCE 裁剪） |
| 避障转向与航向保持 | 实车标定 `TankTurnSpeedPct=25` + 航向保持 PID（`Kp=85/Ki=15/Kd=90`） |
| 引脚 | `board.PCB` |

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 声明 `apprun.AppSpec` 并以编译期常量 `caps` 委托 `apprun.App.Run` |
| `config.go` | 编译期 `caps`、`control.Config` 实车标定与硬件常量 |

## 构建 / 烧录

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/arcade/tt
```

## PS2 手柄（全车统一键位）

- `SELECT`（电平）：急停 disarm 并退出 Offboard；`START`（边沿）：非 Offboard 下 arm/disarm。
- `L1` / `L2` / `R1`：切 `RC` / `AutoLine` / `AutoAvoid`；`R2` 无前轮舵机安全 no-op。
- `△` / `×` / `□`：`level` +10 / -10 / 归零；`○`：`RC(!Failsafe)` 声呐回中并清上位机覆盖。
- 左摇杆 `LY` 油门、`LX` 差速转向；右摇杆 `RX` 声呐水平扫角（左推 `180°` .. 居中 `90°` .. 右推 `0°`）；`RY`/`L3`/`R3`/十字键安全 no-op。详见 [`docs/stm32-firmware-flow.md`](../../../../docs/stm32-firmware-flow.md)。
