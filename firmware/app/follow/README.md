# Follow 固件

行人跟随差速 + 二维云台固件（`STEER_ARCADE` + `CAP_GIMBAL`），基于统一的 [`firmware/internal/apprun`](../../internal/apprun) 底座通过编译期常量 `caps` 编译裁剪（不链入 MPU6050、循迹阵列、前轮转向与自动避障逻辑）。

- 硬件映射以 `board.PCB`（`Tracking5 = PC14`）为准：云台俯仰在 PCA9685 ch3（`15–175°`，默认居中 `80°`），水平在 ch2（`10–170°`，倒装反相，默认居中 `90°`），超声扫描舵机在 ch1（Armed `RC` 由 PS2 右摇杆 `RX` 水平扫角 `180°..90°..0°`）。
- Offboard 前向防撞门控收口在 `firmware/control/link.go`（`OffboardObstacleGate=true`，含 IR 限 0、350mm/30mm 滞回与 `FLAG_BRAKE`）；二维云台 10ms 斜坡平滑与 PS2 十字键手控收口在 `firmware/control/gimbal.go`（单测随 `go test ./firmware/control` 执行）。
- OLED 0x3C 显示模式、武装、俯仰/障碍、编码器、链路、故障、水平云台与声呐角；PC13 每 500ms 翻转一次。

## PS2 手柄（全车统一键位）

- `SELECT`（电平）：全局急停 disarm、退出 Offboard 并平滑回中云台与声呐；`START`（边沿）：非 Offboard 下 arm/disarm。
- `L1`：切 `RC`（`L2`/`R1`/`R2` 因未装配对应外设安全 no-op）。
- `△` / `×` / `□`：`level` +10 / -10 / 归零；`○`：`RC(!Failsafe)` 云台与声呐一键回中并清除上位机覆盖。
- 十字键 `↑↓←→`：`RC(!Failsafe)` 控制二维云台 Pitch/Yaw 微调（默认 20ms/° = 50°/s，`SELECT` 拍严格压过）；左摇杆 `LY`/`LX` 底盘油门/差速转向；右摇杆 `RX` 声呐水平扫角；`RY`/`L3`/`R3` 安全 no-op。

## 构建 / 烧录

与其他生产固件统一使用 **4KB 主栈**（`targets/bluepill-4k.json`）：

```bash
go test -count=1 ./firmware/control ./firmware/comm
./scripts/build.sh
./scripts/flash.sh ./firmware/app/follow
```

详见 [`docs/person-follow.md`](../../../docs/person-follow.md) 与 [`docs/stm32-firmware-flow.md`](../../../docs/stm32-firmware-flow.md)。
