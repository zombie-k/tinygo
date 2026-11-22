# protocol / comm / textfmt / board 注释补全报告

## 状态

- 状态：完成。
- 范围：12 个 `.go` 文件（8 个实现 + 4 个测试）。
- 约束：只改注释；用 Go scanner 对比 HEAD 与工作区的非注释 token 流，12 个文件全部 identical。
- 提交：`docs(protocol): 补全中文原理与代码逻辑注释`。

## 覆盖文件

| 文件 | 注释重点 |
|------|----------|
| `firmware/internal/comm/commander.go` | 包级职责/数据流/单位/并发/安全边界；权限表（8 类命令）；Action 单位（PID ×1000、SetLevel 0..100→MaxLevel=90、SteeringAngle/SonarAngle 0..180、SteeringPulse 线上 µs→ns、ResetYaw）；结果码；Batch 固定 4 槽；回复回显 Dev/Cmd/Seq 且 PAYLOAD[0]=结果；LastDriveMs；最后一条驾驶生效；Link 锁存重放；Stop/模式/武装切换清 action/drive；各 Cmd 载荷长度与字节序 |
| `firmware/internal/comm/commander_test.go` | 40 个测试/测试组各 1 行中文说明；三处 `0xEC/0xE2/0xD8/0xF1` 的有符号 int8 语义、PID `0x03E8=1000`（×1000）与脉宽 1500µs→1_500_000ns 的非显然断言已注明；测试名保持英文 |
| `pkg/protocol/frame.go` | 包级帧布局表（偏移/长度/字节序）；CRC-8 poly 0x07/init 0/覆盖 VER..PAYLOAD/MSB-first bitwise；Encoder 长度公式 `8+Len+2`；Decoder 11 状态状态机；坏 VER/LEN/CRC/TAIL 的重同步与 Sync0 保留规则；LEN 上限 32；零分配契约 |
| `pkg/protocol/commands.go` | DEV/CMD/结果码全集与每项 PAYLOAD 布局；事件区段 0x20 起；结果码固定为响应 PAYLOAD[0]；编号不可复用 |
| `pkg/protocol/telemetry.go` | 16 字节偏移/类型表；多字节大端、有符号补码；flags bit0..bit7 定义；distance 0xFFFF 无效；yaw 0.01°、编码器 counts/s 饱和 |
| `pkg/protocol/mailbox.go` | SPSC 8 槽环形队列；head/tail 单调 uint32、`counter&7` 索引；槽位先写后发布 head、先读 head 再读槽位、消费后推进 tail；atomic Load/Store 顺序一致；满/空判定；overflow 锁存；禁止多生产者/多消费者；每槽 37 字节 |
| `pkg/protocol/frame_test.go` | golden 帧、CRC 标准值、坏 VER/TAIL/LEN/CRC 重同步、截断/噪声/任意字节不 panic、长度往返、MaxFrame=42、遥测布局与端序、常量锁定、零分配 |
| `pkg/protocol/mailbox_test.go` | FIFO/8 槽容量/溢出锁存、ClearOverflow、SPSC 1000 帧严格 FIFO（配合 -race） |
| `pkg/textfmt/textfmt.go` | 包级用途/内存契约；`Itoa` 的 `uint64(-(v+1))+1` 求 |MinInt| 原理；20 字节栈缓冲；`AppendItoa` 复用 dst 容量、容量足够零分配；`HexString` 固定 8 位大写；`Clamp16` 饱和到 [-100,100] |
| `pkg/textfmt/textfmt_test.go` | Itoa/AppendItoa 边界（MinInt/MaxInt）、零分配、HexString、Clamp16 |
| `firmware/internal/board/board.go` | 包级职责/引脚真相来源；两车唯一差异 Tracking5=PC1/PC14；UART1 PA9/PA10 115200；LED PC13 低有效；TIM4 PWM PB8/PB9 与方向脚；左编码器 TIM3 PA6/PA7、右编码器 TIM2 PA1/PA0；I2C1 PB6/PB7 400kHz 共享；IR/循迹低有效上拉；JTAG 引脚前提 |
| `firmware/internal/board/jtag.go` | RCC_APB2ENR=0x40021018 bit0 AFIOEN；AFIO_MAPR=0x40010004 SWJ_CFG=bit26:24；写 010b 关 JTAG-DP 留 SW-DP；释放 PA15/PB3/PB4；SWJ_CFG 只写回读 0；必须先开 AFIO 时钟；volatile 必要性 |

## 公式 / 协议清单

- **帧布局**：`SYNC0(AA) SYNC1(55) VER(01) TYPE DEV CMD SEQ LEN PAYLOAD[LEN] CRC8 TAIL(ED)`；头 8 字节；`LEN≤32`；`MaxFrame=8+32+2=42`；多字节字段大端。
- **CRC-8**：poly 0x07、init 0、不反射、无最终异或，覆盖 `VER..PAYLOAD`（含 LEN）；`crc^=byte` 后左移 8 次，最高位为 1 时异或 0x07；`CRC8("123456789")==0xF4`。
- **Decoder 重同步**：坏 VER / `LEN>32` / CRC / TAIL 都调用 `resync(b)`；若失败字节是 0xAA 则保留为潜在 SYNC0（`AA AA 55` 可恢复），否则回到初始状态；坏帧不产出 Frame。
- **遥测 16 字节**：`0 u8 mode, 1 u8 flags, 2 i8 throttle, 3 i8 turn, 4-5 u16 distance(mm, 0xFFFF 无效), 6-7 u16 IR, 8-9 u16 line, 10-11 i16 yaw(0.01°), 12-13 i16 encL(counts/s), 14-15 i16 encR`；flags：bit0 armed、bit1 PS2、bit2 avoiding、bit3 obstacle、bit4 IMU、bit5 line、bit6 Link、bit7 failsafe。
- **Mailbox SPSC**：容量 8（2 的幂）；`head/tail` 单调递增 uint32，槽位 `counter&7`；满 `head-tail>=8`，空 `tail==head`；生产者先写槽位再 `Store(head)`，消费者 `Load(head)` 后读槽位再 `Store(tail)`；2^32 回绕因按模运算且深度 ≤8 而无害；满时丢新帧并锁存 overflow。
- **comm 权限**：Stop 永远（并 disarm、清本批 drive/action/latch）；SetReady(true) 仅 Link；Drive/Wheel 仅 Link+armed；PID/Level/Steering/Sonar.SetServo/IMU.ResetYaw 仅未武装或 Link（PermTune）；SetMode 非 Link 模式要求未武装，在 Link 中接受但总能 disarm；SetMode(Link/Auto) 分别要求 AllowLink/AllowAuto；System.Reset 返回 Unsupported。
- **comm 结果码**：`0 OK / 1 BadFrame / 2 UnknownCmd / 3 BadParam / 4 Busy / 5 NotArmed / 6 Unsupported`；普通响应载荷仅 1 字节结果码；Status 为 5 字节 `[result, mode, armed, level, flags]`。
- **comm 时序/锁存**：`LastDriveMs` 仅由被接受的 Drive/Wheel（含被权限拒绝但格式正确的帧）、SetMode(Link)、SetReady(true) 刷新；Link+armed 时锁存最后一条被接受命令并逐批重放；Stop、SetReady、模式切换、离开 Link（含 UpdateSafety 超时）清除；同批“最后一条驾驶命令生效”。
- **Action 单位**：SetPID A/B/C=Kp/Ki/Kd（×1000，大端 int16）；SetLevel A=0..100 夹到 MaxLevel；SteeringAngle/SonarAngle 0..180 度；SteeringPulse A=ns（线上 uint16 µs×1000）；SteeringCenter/ResetYaw 无参。动作在 ApplyDrive 之后执行，故主机舵机命令覆盖安全回中。
- **textfmt**：`|MinInt| = uint64(-(v+1))+1`；`Itoa` 用 `[20]byte` 从尾部填数字；`AppendItoa` 固定栈缓冲后 `append(dst, ...)`；`HexString` 移位 `28-4*i` 取高到低 nibble；`Clamp16` 饱和。
- **board/JTAG**：TIM4 电机 PWM（PB8/PB9，100Hz）；TIM3 左编码器（PA6/PA7）、TIM2 右编码器（PA1/PA0）；I2C1 PB6/PB7 400kHz；UART1 PA9/PA10 115200；IR/循迹低有效上拉；`DisableJTAG` 开 AFIO 时钟后把 `SWJ_CFG[26:24]=010b`，释放 PA15/PB3/PB4 并保留 SWD（PA13/PA14）。

## 发现的问题（未修改）

1. **SetPID 无增益范围校验**：线上 int16 直接写入 `control.PID`，负值或极大增益都会被接受。调参虽受 PermTune 限制，但 Link 中已武装时仍可调，异常增益可能直接破坏控制稳定性；建议在 comm 或 control 增加合理上下限。
2. **SetLevel 的 `level < 0` 分支不可达**：`Payload[0]` 是 uint8，赋给 int16 后必为非负；属冗余防御，无行为问题。
3. **SteeringPulse 线上值未做 µs 范围检查**：uint16 可到 65535µs，Action 内为 0..65,535,000ns。下游 AkeMan `ApplyAction` 与 servo 驱动都会夹到 `cfg.Servo` 标定范围，因此不会损坏舵机，但建议 comm 层拒绝明显越界值以便上位机诊断。
4. **事件命令暂无发送方**：`CmdEvtObstacle/CmdEvtModeChanged/CmdEvtError` 已定义，但当前固件只发送 `CmdEvtTelemetry`；`ResultBadFrame` 在固件 comm 中也不产生（解码器直接丢弃坏帧），仅上位机 `host/internal/link` 处理。属预留给后续功能的编号。
5. **Status 的 bit3/bit4 恒为 0**：障碍与 IMU 位依赖实时输入，Status 响应不携带；需要这两位的上位机必须读取遥测事件（注释已如实说明）。
6. **SetTelemetry 不受状态限制**：任何模式/武装状态都可关闭遥测。若上位机在 Link 驾驶中误发 0，会失去遥测反馈；属只读开关的设计选择，若需更严格可纳入 PermTune。
7. **NewFrame 对超长载荷静默截断**：`NewFrame` 把 >32 字节载荷截断并设 Len=32，调用方无法得知截断；`Encode` 则拒绝 `Len>32`。两处策略不同但均有文档，若作为公共 API 可考虑返回错误或提供显式 Truncate 语义。

## 验证结果

- `gofmt -l firmware/internal/comm pkg/protocol pkg/textfmt firmware/internal/board` → 无输出。
- `go test -count=1 ./firmware/internal/comm ./pkg/protocol ./pkg/textfmt` → 3 包全部 ok。
- 代码未变校验：Go scanner 对比 HEAD 与工作区 12 个文件的非注释 token 流（token 类型 + 字面量），全部 `SAME`（commander 3338、commander_test 8653、frame 982、commands 224、telemetry 492、mailbox 262、frame_test 3036、mailbox_test 491、textfmt 426、textfmt_test 442、board 448、jtag 114）。
- `tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman` → flash 34168 B / RAM 4316 B。
- `tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade` → flash 62936 B / RAM 6060 B。
