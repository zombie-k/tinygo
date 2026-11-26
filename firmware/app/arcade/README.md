# Arcade 固件

PCB V2 + STM32F103C8T6（bluepill）。简易车：Arcade 混控、五路循迹、HC-SR04
超声、PS2 手柄；**无 MPU6050、无前向 IR、无转向舵机**，因此 Auto 避障模式
关闭（`AllowAuto=false`），默认上电进入循迹模式。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 启动、单 10ms 循环、UART RX goroutine、协议应答/遥测 |
| `config.go` | `control.Config` 参数、`board.Arcade` 引脚、周期常量 |
| `io.go` | 外设构造、`ReadInputs`/`ApplyDrive`/`SendTelemetry`/`ServiceDisplay` |
| `ui.go` | 8 行 OLED 调试画面（只写 framebuffer，不直接 I2C） |
| `uart.go` | 收包 mailbox 与少量命令辅助 |

## 循环

单个 10ms 循环，顺序固定：

1. `ReadInputs`：循迹每拍；PS2/超声/编码器 50ms（编码器增量供速度环与 counts/s）。
2. 主环 drain 最多 4 帧 → `comm.Handler.HandleBatch`，取得 `Host` 快照与
   应答/动作。armed Link 期间 `Host` 含**锁存的最后一条驱动**（每拍回放，
   直到 500ms 超时/Stop/模式切换），不再要求主机逐拍发送。
3. `control.Update` 纯逻辑（含 50ms 编码器闭环，`DriveFrame.PWML/PWMR`）。
4. `ApplyDrive` 是唯一电机驱动写入点；舵机由 `ApplyDrive`（安全/控制帧）、
   `ApplyAction`（主机延迟动作）与构造初始化写入 → 执行 batch 动作
   （`SonarAngle` → PCA9685 ch1；无转向舵机/IMU 的动作忽略）。主环在
   `comm.HandleBatch` 之前记录 `prevArmed/prevMode`：本拍任一方向 arm/模式
   变化（PS2 SELECT/START/模式键、Link 超时、上位机 `SetMode/SetReady`）都
   整批跳过动作；含被接受的 Stop（含重复 Stop/SELECT，即使无状态迁移）时
   stop-wins 丢弃本批全部动作（不限于更早帧），主机 Stop 还经
   `SuppressStart` 抑制同拍 PS2 START 重新武装。
5. 主环写应答帧。
6. 100ms 遥测 EVT（`st.TelemetryEnabled` 时）。
7. 250ms 重绘；最多每 50ms 启动一帧 OLED 整帧 DMA（DMA1_Channel6/I2C1_TX），忙时丢帧。

UART RX goroutine 只做 `protocol.Decoder.Feed` + `mailbox.Push`，不写 UART、
不碰外设。所有 I2C（OLED/PCA9685）都在主循环。

## 构建 / 烧录

```bash
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/app/arcade
tinygo flash -target=bluepill ./firmware/app/arcade
```

## 手柄

| 按键 | 作用 |
|------|------|
| START | 非 Link 下 arm/disarm（arm 清除已锁存的 failsafe） |
| SELECT | 急停：disarm；在 Link 中同时退回 Manual |
| L1 / L2 | 切 Manual / Line |
| Square | Auto（Arcade 不支持：非 Link 下忽略，Link 中按拒绝回退 Manual） |
| Triangle / Cross | level +10 / -10（0..90） |
| R1 / R2 | level 归零 |

默认 `ModeLine`；未接手柄不算 failsafe，UI 显示 `DISARMED`，主环在
disarm 时最多每秒重试一次 `ps2.Reconfigure()`。

## 硬件映射

- 引脚以 `firmware/board.Arcade` 为准，**Tracking5 = PC14**。
- 驱动在 `firmware/driver/*`（`sonar`/`line`/`oled`/`ps2`…）；按键 API 为 `Down`/`Pressed`/`Released`。
- 电机：TB6612FNG，TIM4（PB8/PB9）默认 1kHz；方向脚 PB15/PB14/PB13/PB12；
  STBY 默认硬件上拉（可选 PB0）。
- 编码器：左 TIM3（PA6/PA7），右 TIM2（PA1/PA0）；首个 50ms 增量丢弃。
- 超声：Trig PB10 / Echo PB11；声呐舵机 PCA9685 ch1。
- OLED SSD1306 0x3C、PCA9685 0x40，I2C1 PB6/PB7 @ 400kHz。
- 串口 UART1 @ 115200，帧格式见 `pkg/protocol`。
