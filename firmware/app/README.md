# `firmware/app/` — 双车生产固件入口与实车标定

## 1. 职责边界

- **负责**：声明 **AkeMan** 与 **Arcade** 两台实车的编译期能力掩码 `caps`、实车舵机/云台/速度环/避障/循迹标定常量，并通过 `runtime.App.Run(caps, &spec)` 启动完整生产固件。
- **不负责**：通用调度与控制算法实现（归 [firmware/runtime](../runtime/README.md) 与 [firmware/control](../control/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `akeman/config.go` | AkeMan 全功能双模车标定表（`CAP_STEER_SERVO=1`，阿克曼默认、云台 Pitch 中位 **`75°`**、补齐 `HeadingHoldConfig`） |
| `akeman/main.go` | AkeMan 固件入口，`EarlyInit` + `app.Run(caps, &spec)` |
| `arcade/config.go` | Arcade 全功能差速车标定表（`CAP_STEER_SERVO=0` 触发真 DCE、云台 Pitch 中位 **`80°`**） |
| `arcade/main.go` | Arcade 固件入口，`EarlyInit` + `app.Run(caps, &spec)` |

## 3. 双车核心标定速查（权威真相见 [docs/hardware.md](../../docs/hardware.md)）

| 标定项 | AkeMan (`akeman/config.go`) | Arcade (`arcade/config.go`) |
| :--- | :--- | :--- |
| 能力掩码 `caps` | 含 `CAP_STEER_SERVO` 等全部 9 位 (`0x01FF`) | 除 `CAP_STEER_SERVO` 外 8 位 (`0x01FE`，LLVM 裁剪 `TurnPulseUs`) |
| 默认转向策略 | `STEER_ACKERMANN`（支持运行期切差速） | `STEER_ARCADE` |
| 前轮转向舵机 `ch0` | `1167 / 1500 / 1833 µs`，`Trim=+50 µs` | 未装配 |
| 声呐舵机 `ch1` | `500..2500 µs`，`Trim=+50 µs` | `500..2500 µs`，`Trim=+50 µs` |
| 云台 Pitch `ch3` 水平中位 | **`75°`（`1333 µs`）**，范围 `[15°, 175°]` | **`80°`（`1389 µs`）**，范围 `[15°, 175°]` |
| 云台 Yaw `ch2` 水平中位 | `90°`（`1500 µs`），范围 `[10°, 170°]`，`Invert=true` | `90°`（`1500 µs`），范围 `[10°, 170°]`，`Invert=true` |
| 速度环基准 (`MaxPulsesL/R`, `Kp/Ki`, `Slew`) | `422 / 418`，`Kp=750, Ki=200`，`Slew=25%/50ms` | `370 / 370`，`Kp=560, Ki=180`，`Slew=30%/50ms` |
| 偏航符号 `IMUYawSign` / `Avoid.YawSign` | `YAW_AXIS_X`, `+1`（CCW 左转为正） | `YAW_AXIS_X`, `+1`（CCW 左转为正） |

## 4. 编译期 DCE 裁剪流

```mermaid
flowchart LR
  AK["akeman (CAP_STEER_SERVO=1)"] -->|"编译期常量传入 App.Run"| ELF1["akeman.elf: 46,180 B Flash (含 TurnPulseUs)"]
  AR["arcade (CAP_STEER_SERVO=0)"] -->|"LLVM 常量折叠死代码消除"| ELF2["arcade.elf: 45,076 B Flash (0 TurnPulseUs 符号)"]
```

## 5. 对外接口与关键不变量

- `caps` **必须**保持为包级 `const` 并以标量传入 `app.Run(caps, &spec)`，以确保 TinyGo/LLVM 对 `arcade` 执行真 DCE。
- 两车均将 `PauseOLEDOnAvoid` 设为 `false`：129B 单页 DMA 仅占 2.90 ms，避障期间 I2C1 零饥饿无需停刷。
- 实车上电或换装 IMU 模组后，须验证逆时针左转时 `YawCentiDeg` 递增（右手系 CCW+）。

## 6. 构建、烧录与关联文档

```bash
./scripts/build.sh
./scripts/flash.sh akeman
./scripts/flash.sh arcade
```

- 完整硬件标定与接线真相源：[docs/hardware.md](../../docs/hardware.md)
- 实车架空/落地分步验收：[docs/verification.md](../../docs/verification.md)
