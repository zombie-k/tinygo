# STM32 双车固件规则（绑定）

## 目标与入口

- Target：`bluepill`（STM32F103C8T6，64KB Flash / 20KB RAM）；保留 SWD。
- 正式入口仅 `firmware/akeman` 与 `firmware/arcade`；两者都只装配硬件并跑
  单 10ms 主循环。
- 引脚真相：`firmware/internal/board`；Tracking5 AkeMan=PC1、Arcade=PC14，
  未核对不得修改。

## 包边界（单向依赖）

- 纯包：`firmware/internal/control`、`firmware/internal/comm`、
  `pkg/protocol`、`pkg/textfmt`。禁止导入 `machine`、`time`、驱动或两车
  入口；时间以 `nowMs int64` 注入，必须可在 host `go test`。
- 驱动：`firmware/internal/drivers/*` 只做电气读写，不导入两车入口。
- `host/*` 只依赖 `pkg/*`，不导入 `firmware/*`；canonical 上位机是
  `host/desktop`，`host/gui` 仅 legacy，蓝牙入口是 `host/bluetooth/btctl.py`。
- `firmware/examples/*` 可导入 `firmware/internal/*`，但不参与两车生产构建。
- 生产代码禁止导入 `legacy/`；`pkg/` 只允许 `protocol`/`textfmt`；旧 22
  字节协议已废弃。

## 单硬件所有者

- 初始化完成后，运行时只有 10ms 主循环访问 I2C、电机、舵机并写 UART；
  启动配置/MPU 校准/启动日志在进环前完成。
- 唯一 UART RX goroutine 只做 `Decoder.Feed` + `mailbox.Push`，不写 UART、
  不碰 I2C、不读写控制状态。
- 主环每拍最多 drain 4 帧；mailbox 8 槽 SPSC；不得把 `maxBatch` 调大。

## 安全门

- 所有**电机**输出必须经 `control.ApplySafety` → `hw.ApplyDrive`（唯一电机
  驱动写入点，按 `DriveFrame.PWML/PWMR` 写 TB6612，同时写安全/控制舵机帧）；
  主机舵机定位走 `hw.ApplyAction`（同样先过权限/安全门）；构造初始化也写
  舵机。只有 `Armed && !Failsafe` 才允许**运动**，否则电机 `Stop()`、转向
  中位、声呐 90°。模式、FSM、坦克转向不得直接写执行器。
- **速度环**：`control.SpeedState` 在 `control.Update` 内、安全门之后运行；
  目标取安全门后的 `Left/Right`，只有 `Inputs.EncValid`（50ms 新样本）推进，
  输出 `PWML/PWMR` 再经安全门。堵转锁存时控制层立即撤销武装、锁存
  `FailsafeStall`；`Stop`/`SetMode` 清速度环运行状态但保留标定。闭环默认
  开启，PWM 目标为 0 时硬件必须滑行。
- **显式例外**：主机在 `!Armed 或 Link` 下的舵机定位（`Steering.*`/
  `Sonar.SetServoAngle`，FR-ACT-04/08）是允许的调参动作，不产生运动；
  运动仍严格 armed-only。
- **动作批门控**：Stop 赢过整批——含被接受的 Stop 时丢弃本批全部动作
  （包括 Stop 之后帧追加的动作）；重复 Stop/SELECT（即使无状态迁移）也
  跳过动作批；本拍任一方向 arm/模式迁移（含同拍主机 `SetMode/SetReady`，
  因为 `prevArmed/prevMode` 在 `HandleBatch` 之前捕获）整批动作跳过。
  `SuppressStart` 抑制同拍主机 Stop + PS2 START 重新武装。
- PS2 连续 3 次失败（约 150ms）锁存 `PS2Lost`；Link 无驱动超过
  `LinkTimeoutMs`（默认 500ms；配置 ≤0 也回退 500ms，永不关闭）锁存
  `LinkLost` 并退回 Manual；SELECT / `Stop` 永远急停并锁存 `Disarmed`。
- 进入 Link 只清 `PS2Lost`，`Disarmed`/`LinkLost`/`Protocol` 保留；
  `SetReady(true)` 清全部锁存并 arm。非法模式号（>3）回退 Manual 并锁存
  `FailsafeModeChange`，但这只经控制 API/测试兜底可达：生产主机 `SetMode`
  对 >3 返回 `BAD_PARAM` 且不改状态，PS2 只产生合法模式。`FailsafeProtocol`
  仍预留未使用。
- 上电默认 disarmed、非 failsafe；无手柄不算 failsafe；恢复后不得自动 arm。
- 被拒绝的主机命令不得改变 `control.State`；只有 `control.SetMode` 回退。

## 显示与 I2C

- 生产 OLED 为 SSD1306 **整帧非阻塞 DMA**：水平寻址（`0x20 0x00`、
  列 0..127、页 0..7），每帧 `0x40 + 1024B`；DMA1_Channel6 → I2C1_TX。
- 上电 I2C1 Configure 前先调用 `oled.RecoverI2C(PB6, PB7)`（9 时钟 + STOP），
  解除上一次传输中途复位造成的从机 SDA 死锁。
  每 250ms 重绘，最多每 50ms 启动一帧；DMA 忙时 Flush 丢帧。
- DMA 不可用/启动失败/启动超过 100ms 未完成时回退阻塞
  I2C 整帧（约 23ms @400kHz）；连续 5 次发送失败关闭显示。
- **总线互斥**：`Device.Busy()==true` 时禁止任何其他 I2C 事务；PCA9685
  写（`setSteering/setSonarAngle`）与 MPU6050 采样必须先查
  `hw.i2cBusy()`，忙则本拍跳过且不更新写缓存。禁止旧 `oleddma`/`i2cbus`
  方案与中断刷屏。
- `ui.Draw` 只写 framebuffer；每行用 64B 栈缓冲 + `textfmt.AppendItoa`，
  经 `fb.ShowLineBytes` 写入；不用 `strconv`/`fmt`/字符串拼接，热路径零堆分配。

## 协议

- 唯一实现 `pkg/protocol`：`AA 55 VER(0x01) TYPE DEV CMD SEQ LEN PAYLOAD
  CRC8 TAIL(0xED)`；CRC-8 poly `0x07` init `0` 覆盖 `VER..PAYLOAD`；最大 42B。
- Golden：`System.Ping` seq `0x2A` → `AA 55 01 01 00 01 2A 00 0C ED`。
- 常量/结果码只追加不重编号；不兼容变更必须升 `VER` 并同步 Go/Python/host。
- `Steering.SetPulse` 线上单位是 **µs**，固件先夹到标定 `MinPulseNs..
  MaxPulseNs` 再换算 ns；遥测固定 16B。
- 车型能力先于权限/武装检查：Arcade（`HasSteeringServo=false`）的
  `Steering.SetAngle/SetPulse/Center` 和（`HasIMU=false`）的 `IMU.ResetYaw`
  返回 `UNSUPPORTED`，不得回 `OK` 假成功。
- `SetPID` 每个增益必须在 `0..10000`（×1000），越界 `BAD_PARAM`；
  `GetStatus` flags bit4=`HasIMU` 能力（host 显示 `imu_cap`；遥测 bit4 才是
  IMU 健康 `imu`），bit3 恒 0（障碍位只在遥测）。
- 编码器速度环命令：`Chassis.SetSpeedPID(0x05)`（3×i16，×1000）、
  `SetClosedLoop(0x06)`（u8 0/1）、`SetMaxPulses(0x07)`（2×u16，>0）；
  权限均为 PermTune（未武装或 Link），武装且非 Link 返回 `BUSY`。
  `host/internal/link`、`host/gui/protocol.py` 与 GUI 必须同步。

## 资源上限

- Flash ≤63,000B、RAM ≤12,288B；热路径禁止堆分配（固定数组）。
- 最终实测：AkeMan 37,736B（bss 4,316B，余量 25,264B），Arcade 34,216B
  （bss 4,316B，余量 28,784B）。`-size short` 不计 TinyGo 堆上的 OLED
  `Device`（约 2.1KB）；实际 RAM 估算约 6.4KB。两车均用 `Sleep` 固定
  10ms 网格；新增字符串/抽象/日志前仍先评估。
- 两车构建必须用 `-size short` 对比预算；OLED 结构大小由
  `TestDeviceSizeBudget`（≤2100B）兜底。

## 验证（每次改动）

- 改共享代码 / 协议 / `pkg/*` / `internal/*` → 构建两车；单车改动 → 至少
  构建该车。
- 改纯包 → `go test` 对应包（含 `./firmware/internal/drivers/motor`、
  `./firmware/internal/drivers/oled` 与 `./host/internal/link`）；
  基线 207 个 Go 测试。改 host → `go build ./host/ioctl ./host/pi4b
  ./host/gamepad` + `host/desktop/main.py --self-test` +
  `host/bluetooth/btctl.py --self-test` + Python 33 项测试。
- 改 `firmware/examples/*` → 至少构建该示例；全量用
  `scripts/build-examples.sh`（8 个示例）。
- 生产代码 `gofmt` 干净；改动后同步 canonical 文档。
- **不得在没有实车证据时声称已调参/已验证**；实车结果只写入
  `docs/verification.md`。

## 驱动硬性

- 编码器只在匹配的定时器引脚上构造（TIM1=PA8/PA9、TIM2=PA0/PA1 可交换、
  TIM3=PA6/PA7、TIM4=PB6/PB7）；不匹配启动 panic，不得静默读到 0。
  编码器增量每 50ms 只读一次，速度环与遥测共用；不得在遥测路径再 `Get()`。
- **TB6612FNG**：STBY 高有效，`HasSTBY=false` 表示硬件上拉、不要配置；
  PWM 默认 20kHz；`Stop`=滑行（IN1=IN2=0）、`Brake`=短路刹车（IN1=IN2=1）；
  `-1` 是合法 1% 反转；PWM `Configure`/`Channel` 失败启动 panic。
- `MaxPulsesL/R=370` 是 JBG520 估算值，必须实车标定；首次闭环前架起
  车轮或 `closedloop 0`。
- 超声 `Take()` 在关中断临界区内读取并单次消费；无效回波不得覆盖最近
  有效值。
- PS2 手柄类型映射使用 `DS2_*` 原始编码；Arcade 用 `ps2Present`（握手）/
  `ps2OK`（最近读取）/失败计数三态，连续 3 次失败才拆本地 presence。
- DWT 解锁写 `0xE0001FB0`（Cortex-M3 通常忽略）；失败只降级，不阻塞启动。

## 禁止事项

- 不合并两车底盘算法/`Update` 策略；差异放各自 `config.go`。
- 不静默删除 `legacy/` 或实验内容；不确定的旧文件移动/标注。
- 不提交 `.elf`/`.bin`/本机可执行文件。
