# 两车入口注释补全报告

## 状态

- 状态：完成。
- 范围：`firmware/akeman/{main,config,hardware,ui}.go` 与
  `firmware/arcade/{main,config,hardware,ui}.go`，共 8 个文件。
- 约束：只改注释与注释排版。用 Go scanner 对比 HEAD 与工作区的非注释 token 流，
  8 个文件全部 identical（代码、常量、签名均未变）。
- 提交：`docs(firmware): 补全两车入口中文原理与代码逻辑注释`。

## 覆盖文件

| 文件 | 注释重点 |
|------|----------|
| `akeman/main.go` | 完整底盘定位；init 关 JTAG/配 UART/LED；上电闪灯、DWT、硬件构造、PS2 握手、MPU 校准；10ms Sleep 网格（避免 Ticker 的 flash 代价与突发补拍）；tick 分频；8 步固定循环顺序；动作批的安全跳过；UART 单写者；RX goroutine 只 Feed+Push |
| `akeman/config.go` | 阿克曼/转向舵机/IMU/Auto；全部阈值、PID、超时、舵机 ns 标定与 trim；各分频常量；PS2 3 次失败与 1s 重配；OLED 250/20ms |
| `akeman/hardware.go` | I2C 400kHz；PS2 快读的 Attempted/Pressed 语义、RY 前向为正、连续 3 坏包才清 Present、未武装 1s 重配；循迹/IR 低有效取反；超声 Take+Trigger 与 150ms 窗；MPU 首次 Update、Calibrate、校准 latch 与 IMUOK；编码器首 delta 丢弃；电机安全门；舵机写缓存；Host 持久覆盖的允许/清除条件；动作顺序与 no-op；遥测 flags/距离 0xFFFF/yaw 饱和；OLED 5 次失败关闭 |
| `akeman/ui.go` | 8 行/0 起行号布局；[64]byte 栈缓冲、AppendItoa、ShowLineBytes 零分配；各行字段含义；辅助格式化函数 |
| `arcade/main.go` | 简化底盘定位；启动顺序（无 MPU 校准）；Ticker 10ms；tick 分频；固定循环顺序；动作批安全跳过；UART 单写者 |
| `arcade/config.go` | 差速/无转向舵机/无 IMU/无 Auto；默认循迹；PID 与 AkeMan 的差异（Kd=0）；阈值、超时；Tracking5=PC14；分频常量 |
| `arcade/hardware.go` | 无 IR/IMU；PS2 合并 Present 语义与 1s 慢恢复；循迹/超声/编码器；电机安全门；声呐舵机每拍写入（无变化缓存）；Action 仅声呐有效；遥测无 IMU/IR 字段；OLED 5 次失败关闭 |
| `arcade/ui.go` | 8 行布局；零分配做法；IR 恒 0、PIDerr 实为 LastError、PS2 位语义 |

## 时序与安全点清单

- **启动**：`init` 调 `board.DisableJTAG()`（释放 PA15/PB3/PB4），配 UART1
  115200 8N1 与 LED；`main` 先睡 1s，再 6 次翻转 LED（3 个闪烁），打印启动
  日志，启用 DWT，构造硬件并做 PS2 握手；AkeMan 额外阻塞约 2s 校准 MPU。
- **主循环**：AkeMan 用 `time.Sleep` 截止时间网格保持 10ms；落后超过一拍时
  丢弃错过的拍并从当前时刻重建网格，不突发补拍。Arcade 用 `time.Ticker`
  （通道容量 1，同样不补拍）。`tick` 为 uint32，回绕只让采样相位错开一拍。
- **采样周期**（10ms tick 分频）：
  - PS2 快读：每 5 拍 = 50ms；
  - 前向 IR：每 5 拍 = 50ms（仅 AkeMan）；
  - 超声：每 5 拍 = 50ms，先 `Take` 上次回波，再 `Trigger` 下次；
  - 循迹：每拍 = 10ms；
  - MPU6050：每 2 拍 = 20ms（仅 AkeMan）；
  - 编码器：每 10 拍 = 100ms，增量换算 counts/s；
  - 遥测：每 100ms；
  - OLED：每 250ms 重绘，每 20ms 最多刷一个脏页。
- **每拍固定顺序**：`ReadInputs` → 邮箱最多取 4 帧 → `comm.HandleBatch`
  → `in.Host = batch.Host` → `control.Update` → `ApplyDrive` → 批内 Actions
  → 回复帧 → PS2 慢恢复 → 遥测 → 显示。
- **安全门**：电机仅在 `st.Armed && !st.Failsafe` 时输出，否则滑行停车；
  `control.ApplySafety` 在未武装/故障时清零运动量并把声呐回中 90°；若本拍
  刚 disarm 或切换模式，整批延迟动作被跳过，避免安全回中后再次转动舵机。
- **Host 覆盖**（AkeMan）：仅在 `PermTune`（未武装或 Link）时压过控制帧；
  模式切换、Link 之外重新武装、进入 `FailsafeDisarmed` 时清除。清除只发生在
  状态迁移瞬间，之后未武装/Link 中写入的位置继续保留。
- **PS2 掉线**：AkeMan 快读失败立即清 `ps2OK`（安全层按尝试次数累计 3 次锁存
  PS2Lost），但本地 `ps2Present` 连续 3 个坏包才清；Arcade 任一坏包即清
  `ps2Present`，安全层仍需 3 次尝试。慢恢复只在未武装时、最多每秒一次。
- **IMU 信任**：AkeMan 必须 `mpu != nil && mpuCalibrated && Healthy()`；
  `mpuCalibrated` 只在启动探测 + 2s 校准都成功后锁存，避免启动失败的传感器
  后来“变健康”却用无零偏 yaw 终止转向。
- **遥测**：16 字节事件，flags bit0 armed、bit1 PS2、bit2 避障、bit3 障碍、
  bit4 IMU、bit5 循迹见线、bit6 Link、bit7 failsafe；距离无效/超 uint16 填
  0xFFFF；yaw 饱和到 int16（约 ±327.67°）；编码器 counts/s 已饱和 int16。
- **OLED**：连续 5 次页刷新失败永久关闭显示，避免缺失面板持续占用 I2C。
- **并发**：UART 接收 goroutine 只做 `Decoder.Feed` 与 `Mailbox.Push`；主循环
  是唯一 UART 写者；Mailbox 是 8 槽 SPSC 无锁队列。

## 发现的问题（未修改）

1. **Arcade 对无硬件动作返回成功**：`comm` 未按 `cfg.HasSteeringServo`/
   `HasIMU` 拒绝命令，`Steering.*`、`IMU.ResetYaw` 在 Arcade 上可能返回
   `ResultOK`，但 `ApplyAction` 只处理 `ActionSonarAngle`，其余为 no-op。
   上位机可能误以为舵机/IMU 已响应。
2. **Arcade 声呐命令的持久性依赖模式**：已武装 Link 下 `updateLink` 返回
   `SonarAngle=-1`，舵机保持不动，因此单条 `Sonar.SetServo` 会一直保持；
   但未武装或非 Link 时控制帧每拍都带角度（90° 或 LY 角度），下一拍
   `ApplyDrive` 会覆盖该命令。与 AkeMan 的显式持久覆盖行为不同。
3. **Arcade 声呐舵机没有变化缓存**：`ApplyDrive` 只要 `SonarAngle >= 0` 就写
   PCA9685，Manual/Tracker 下相当于约 100 次/秒的 I2C 事务，和 OLED/共享总线
   争用。AkeMan 用 `lastSonarAngle` 缓存跳过重复值。
4. **Arcade `ps2Present` 语义混合**：它同时表示“已握手”和“最近快读有效”，
   单个坏包就清零。UI 的 PS2 位会闪，且未武装时慢恢复可能在 1s 后重握手
   （有 1s 限流，安全层仍需 3 次失败才锁存 PS2Lost）。AkeMan 将
   `ps2OK`/`ps2Present` 分离并加 3 次计数。
5. **Arcade 不丢弃编码器首个 delta**：AkeMan 在首个 100ms 窗口丢弃增量以避开
   初始化抖动；Arcade 直接换算，首次遥测可能包含启动阶段的计数。
6. **AkeMan 重复 Stop 不清主机覆盖**：覆盖清除条件只匹配“进入
   FailsafeDisarmed”的迁移。若车辆已处于 `FailsafeDisarmed`，上位机在未武装
   时重新调舵机，再按一次 SELECT/Stop，不会再次回中；操作员可能预期 Stop
   总是恢复安全姿态。
7. **Arcade UI 标签 `PIDerr` 与内容不符**：该行显示 `st.Line.LastError`
   （循迹线误差），不是 PID 内部误差；AkeMan 同一数值标为 `E`。仅为显示歧义。
8. **UART 接收采用 1ms 轮询**：`uart.Buffered()` 为空时睡 1ms，协议帧解码
   最多引入约 1ms 延迟；功能正确，但比中断/通知式读取多一次周期唤醒。

## 验证结果

- `gofmt -l firmware/akeman firmware/arcade` → 无输出。
- 代码未变校验：Go scanner 对比 HEAD 与工作区 8 个文件的非注释 token 流，
  全部 `identical`。
- `tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman`
  → 成功，code 32372 / data 1796 / bss 2520，flash 34168 / ram 4316。
- `tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade`
  → 成功，code 59436 / data 3500 / bss 2560，flash 62936 / ram 6060。
- 两个尺寸与修改前基线完全一致。
