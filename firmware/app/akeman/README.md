# AkeMan 固件

PCB V2 + STM32F103C8T6（bluepill）完整车：Ackermann 差速 + 前轮转向舵机、
五路循迹、HC-SR04 超声（扫描舵机）、前向双 IR、MPU6050 偏航、PS2 手柄。
上电默认 Manual，支持 Line / Auto 避障 / 上位机 Link。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 启动、单 10ms 循环、UART RX goroutine、协议应答/遥测 |
| `config.go` | `control.Config` 参数、`board.Akeman` 引脚、周期/通道常量 |
| `io.go` | 外设构造、MPU 校准、`ReadInputs`/`ApplyDrive`/`SendTelemetry`/`ServiceDisplay` |
| `ui.go` | 8 行 OLED 调试画面（只写 framebuffer，不直接 I2C） |
| `uart.go` | 收包 mailbox 与少量命令辅助 |

## 循环

单个 10ms 循环，顺序固定：

1. `ReadInputs`：循迹每拍；PS2/IR/超声 50ms；MPU 20ms；编码器 50ms（同一增量供速度环与 counts/s）。
2. 主环 drain 最多 4 帧 → `comm.Handler.HandleBatch`，取得 `Host` 快照与
   应答/动作。armed Link 期间 `Host` 含**锁存的最后一条驱动**（每拍回放，
   直到 500ms 超时/Stop/模式切换），不再要求主机逐拍发送。
3. `control.Update` 纯逻辑（含安全门 `ApplySafety` 与 50ms 编码器闭环，`DriveFrame.PWML/PWMR`）。
4. `ApplyDrive` 是唯一电机驱动写入点（电机仅在 armed 且无 failsafe 时
   输出）；舵机由 `ApplyDrive`（安全/控制帧）、`ApplyAction`（主机延迟动作）
   与构造初始化写入 → 执行 batch 动作：`SteeringAngle/Pulse/Center` → ch0，
   `SonarAngle` → ch1，`ResetYaw` → MPU，`SetPID/SetLevel` 已由 comm 应用
   （无硬件动作）。主环在 `comm.HandleBatch` 之前记录 `prevArmed/prevMode`：
   本拍任一方向 arm/模式变化（PS2 SELECT/START/模式键、Link 超时、上位机
   `SetMode/SetReady`）都整批跳过动作；含被接受的 Stop（含重复 Stop/SELECT，
   即使无状态迁移）时 stop-wins 丢弃本批全部动作（不限于更早帧），主机 Stop
   还经 `SuppressStart` 抑制同拍 PS2 START 重新武装。Host 可调（disarmed
   或 Link）时，动作写入的舵机位置会作为**持久覆盖**在后续拍继续生效；
   armed 到非 Link、Stop 或切模式时清除覆盖，由控制帧（含安全中位）重新
   接管。`SteeringAngle` 按 0..180 映射到标定转向范围，`SteeringPulse` 夹在
   `MinPulseNs..MaxPulseNs`，两者都不会越过机械端点。
5. 主环写应答帧。
6. 慢路径 PS2 恢复：仅 disarm、无接收器时，≤1 次/秒 `Reconfigure()`。
7. 100ms 遥测 EVT（`st.TelemetryEnabled` 时）。
8. 250ms 重绘；最多每 50ms 启动一帧 OLED 整帧 DMA（DMA1_Channel6/I2C1_TX），忙时丢帧。

UART RX goroutine 只做 `protocol.Decoder.Feed` + `mailbox.Push`，不写 UART、
不碰外设。所有 I2C（OLED/PCA9685/MPU6050）都在主循环。转向/声呐舵机写入会
缓存上一次值，相同则跳过 I2C。

主循环用 `time.Sleep` 对齐到固定 10ms 节拍（不用 `time.Ticker`：其
`chan time.Time` 会把 zoneinfo/格式化运行时链进来，超出 Flash 预算）。
落后超过一拍时跳过已错过的节拍并在新网格上继续，不补跑。

## 构建 / 烧录

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/app/akeman
tinygo flash -target=bluepill ./firmware/app/akeman
```

## 手柄

| 按键 | 作用 |
|------|------|
| START | 非 Link 下 arm/disarm（arm 清除已锁存的 failsafe） |
| SELECT | 急停：disarm；在 Link 中同时退回 Manual |
| L1 / L2 | 切 Manual / Line |
| Square | Auto 避障 |
| Triangle / Cross | level +10 / -10（0..90） |
| R1 / R2 | level 归零 |

右摇杆 Y 为油门（已取反，前推为正）、右摇杆 X 预留、左摇杆 X 为转向
（`SteeringGainPct=100`，不随 level 缩放）、左摇杆 Y 控制声呐舵机。
未接手柄不算 failsafe；UI 显示 `DISARMED`，主环在 disarm 时最多每秒重试
一次 `ps2.Reconfigure()`。

## MPU6050

`mpu6050.New` 失败（未接/总线错误）时车辆照常运行：`IMUOK=false`，避障
转弯仅按时间兜底。`New` 成功后先 `Update()` 一次探测健康；只有健康时才
提示并等待 2 秒静止后 `Calibrate()`。

IMU 是否可信由**锁存的校准标志**决定：只有成功 `Calibrate()` 后才置位，
`IMUOK = 存在 && 校准锁存 && 当前 Healthy`。若启动探测或校准失败，即使
传感器稍后恢复应答，本次上电也不再信任它（零偏未标定的 yaw 会让 Auto 转
角判断出错），避障继续用时间兜底。校准后每 20ms `Update()` 一次，yaw 以
0.01° 供避障与遥测使用；`YawSign` 只在 control 层应用一次，驱动符号固定
为 +1，避免两次取反相互抵消。OLED 第 6 行 `I:` 与遥测 bit4 均表示该锁存
后的可信标志。

## 硬件映射

- 引脚以 `firmware/board.Akeman` 为准，**Tracking5 = PC14**。
- 驱动在 `firmware/driver/*`（`sonar`/`line`/`oled`/`ps2`…）；按键 API 为 `Down`/`Pressed`/`Released`。
- 电机：TB6612FNG，TIM4（PB8/PB9）默认 1kHz；方向脚 PB15/PB14/PB13/PB12；
  STBY 默认硬件上拉（可选 PB0）。
- 编码器：左 TIM3（PA6/PA7），右 TIM2（PA1/PA0）；首个 50ms 增量丢弃；
  50ms 样本供闭环与遥测。
- 前向 IR：左 PC15 / 右 PB1，低有效，50ms 轮询。
- 超声：Trig PB10 / Echo PB11；声呐舵机 PCA9685 ch1。
- 转向舵机 PCA9685 ch0：`Min/Mid/Max = 1.166/1.5/1.833ms`，中位 trim +50µs。
- OLED SSD1306 0x3C、PCA9685 0x40、MPU6050 0x68，I2C1 PB6/PB7 @ 400kHz。
- 串口 UART1 @ 115200，帧格式见 `pkg/protocol`；遥测 flags 见
  `pkg/protocol/telemetry.go`。
