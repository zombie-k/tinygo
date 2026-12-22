# UART 协议（pkg/protocol v1）

- 日期：2026-12-21（双车收口 + 7B Status 能力掩码 + AK/AR 转向切换同步）
- 适用：`firmware/app/{akeman,arcade}`、`edge/agent`、`host/ioctl`、`host/gamepad`、`host/desktop/{protocol.py,relay.py}`
- 实现：`pkg/protocol`（Go，单一真相源 `schema.json`）、`host/desktop/protocol.py`（Python 镜像，由 `scripts/gen-protocol.py --check` 交叉校验）
- 物理层：UART1，115200 8N1，TTL；默认端口蓝牙 `/dev/rfcomm0`、树莓派 `/dev/serial0`（或经 `pkg/relay` UDP 透明中继）
- 状态：代码与 host/Python/schema 校验一致；**未实车抓包验证**

> 本协议是固件与上位机之间**唯一**的通信格式。旧的 22 字节 `pkg/ioctrl`
> 协议和旧 8/9 字节演示帧已退出主路径，仅存在于 `legacy/` 与归档文档。

---

## 1. 帧格式

所有多字节载荷字段为**大端序（big-endian）**。

| 偏移 | 字段 | 长度 | 说明 |
|-----:|------|-----:|------|
| 0 | `SYNC0` | 1 | 固定 `0xAA` |
| 1 | `SYNC1` | 1 | 固定 `0x55` |
| 2 | `VER` | 1 | 固定 `0x01` |
| 3 | `TYPE` | 1 | `0x01` REQ、`0x02` RSP、`0x03` EVT |
| 4 | `DEV` | 1 | 设备类型，见 §3 |
| 5 | `CMD` | 1 | 命令，见 §3 |
| 6 | `SEQ` | 1 | 序号；响应/遥测回填或自增 |
| 7 | `LEN` | 1 | 载荷长度 `0..32` |
| 8.. | `PAYLOAD` | LEN | 载荷 |
| N+1 | `CRC8` | 1 | 多项式 `0x07`、初值 `0x00`，覆盖 `VER..PAYLOAD` |
| N+2 | `TAIL` | 1 | 固定 `0xED` |

- 最大帧长 42B：8B 头 + 32B 载荷 + CRC + Tail。
- 不转义、不做字节填充；接收方按 `LEN` 定界。
- `CRC8` 的覆盖范围从 **VER（偏移 2）到最后一个 PAYLOAD 字节**，包含
  `VER/TYPE/DEV/CMD/SEQ/LEN`；不覆盖 `AA 55`、CRC 自身和 Tail。
- `LEN > 32` 的帧直接丢弃并重同步。

## 2. CRC-8

- 多项式：`0x07`（CRC-8/ATM 风格）
- 初值：`0x00`
- 反射：无；不 xor-out
- 覆盖：`VER..PAYLOAD`
- 实现：`pkg/protocol/frame.go` 的 `CRC8`/`crc8Update`，逐位运算，无 256B 表

参考向量（与 `pkg/protocol/frame_test.go` 的 `TestCRC8Golden` 一致）：

```
CRC8("123456789")=0xF4
```

编码/解码器用同一个 `crc8Update` 累积，因此 golden 帧和 host Python 实现
逐字节一致。

### 2.1 Golden 帧（`System.Ping`，seq `0x2A`，无载荷）

```
AA 55 01 01 00 01 2A 00 0C ED
```

字段拆解：

| 字节 | 值 | 含义 |
|------|----|------|
| `AA 55` | 同步 | |
| `01` | VER | 协议版本 1 |
| `01` | TYPE | REQ |
| `00` | DEV | `DevSystem` |
| `01` | CMD | `CmdSystemPing` |
| `2A` | SEQ | 0x2A |
| `00` | LEN | 无载荷 |
| `0C` | CRC8 | 覆盖 `01 01 00 01 2A 00` |
| `ED` | TAIL | |

该帧同时用于 Go 与 Python 测试，任何协议改动都必须先保持此向量不变或
显式升级 `VER`。

## 3. 设备、命令与结果码

### 3.1 设备类型（DEV）

| DEV | 名称 | 说明 |
|----:|------|------|
| `0x00` | System | 系统/模式/arm/遥测 |
| `0x01` | Chassis | 底盘驱动、PID、level |
| `0x02` | Steering | 转向舵机（ch0） |
| `0x03` | Sonar | 超声读取、声呐舵机 |
| `0x04` | Line | 循迹读取 |
| `0x05` | IMU | 偏航读取/复位 |

### 3.2 命令（CMD）

| DEV | CMD | 名称 | 载荷 | 说明 |
|-----|----:|------|------|------|
| System | `0x00` | Stop | 无 | 急停：停车 + disarm；Link 中保持 Link 并重启 `LinkTimeoutMs` grace |
| System | `0x01` | Ping | 无 | 存活探测 |
| System | `0x02` | GetStatus | 无 | 返回 7B `[result, mode, armed, level, flags, caps_hi, caps_lo]`（兼容旧 5B） |
| System | `0x10` | SetMode | u8 `0..3` | `MODE_RC` / `MODE_AUTO_LINE` / `MODE_AUTO_AVOID` / `MODE_OFFBOARD` |
| System | `0x11` | SetReady | u8 `0/1` | 1=arm（仅 Link）；0=disarm（任意） |
| System | `0x12` | SetTelemetry | u8 `0/1` | 开/关 100ms 遥测 EVT |
| System | `0xFF` | Reset | — | 本版不实现，返回 `UNSUPPORTED` |
| Chassis | `0x00` | Stop | 无 | 同 System.Stop |
| Chassis | `0x01` | SetDrive | i8 throttle, i8 turn | -100..100；Link + armed 才接受 |
| Chassis | `0x02` | SetWheel | i8 left, i8 right | -100..100；Link + armed 才接受 |
| Chassis | `0x03` | SetPID | i16 Kp, i16 Ki, i16 Kd | 循迹 PID，增益 ×1000，每项须 `0..10000`，越界 `BAD_PARAM`（需 `CAP_LINE`） |
| Chassis | `0x04` | SetLevel | u8 level | 夹到 `0..MaxLevel(90)` |
| Chassis | `0x05` | SetSpeedPID | i16 Kp, i16 Ki, i16 Kd | 编码器速度环增益 ×1000，每项须 `0..10000`（需 `CAP_ENCODERS`） |
| Chassis | `0x06` | SetClosedLoop | u8 `0/1` | 1=闭环（需 `CAP_ENCODERS`），0=开环斜坡 |
| Chassis | `0x07` | SetMaxPulses | u16 left, u16 right | 左右满速 50ms 编码器脉冲数，必须 >0（需 `CAP_ENCODERS`） |
| Chassis | `0x08` | `SetHeadingPI` | 6B (`>hhh`: Kp, Ki, DeadbandCentiDeg) | Auto 直行 IMU 航向保持 PI 热调（需 `CAP_IMU`） |
| Chassis | `0x09` | `SetSteer` | u8 `0/1` | 切换转向策略：`0=STEER_ARCADE`（差速）、`1=STEER_ACKERMANN`（阿克曼）；需 `CAP_STEER_SERVO` 且武装行进中静止 |
| Steering | `0x01` | SetAngle | u8 angle `0..180` | **仅 ch0 前轮转向舵机**（需 `CAP_STEER_SERVO`）：映射到标定转向范围，90=中位；Arcade 返回 `UNSUPPORTED` |
| Steering | `0x02` | SetPulse | u16 pulse | **仅 ch0 前轮转向舵机**（需 `CAP_STEER_SERVO`）：**单位 µs**，夹到 `SteerServo.Bounds()`（`MinPulseUs..MaxPulseUs`）；Arcade 返回 `UNSUPPORTED` |
| Steering | `0x03` | Center | 无 | **仅 ch0 前轮转向舵机**（需 `CAP_STEER_SERVO`）：回到 `MidPulseUs+TrimUs`，不影响 ch2/ch3 云台；Arcade 返回 `UNSUPPORTED` |
| Steering | `0x04` | `SetGimbal` | 2B (`u8 pitch, u8 yaw`, `0..180`) | **仅 ch2/ch3 二维云台**（需 `CAP_GIMBAL`）：两车共用，写入 PCA9685 ch3 俯仰 `[15°,175°]` 与 ch2 水平 `[10°,170°]`（`Yaw.Invert=true`），不影响 ch0 转向 |
| Sonar | `0x01` | Read | 无 | 只回结果码；实时数据看遥测 |
| Sonar | `0x02` | SetServoAngle | u8 angle `0..180` | **仅 ch1 超声扫描舵机** |
| Sonar | `0x03` | SetPulse | u16 pulse | **仅 ch1 超声扫描舵机**：**单位 µs**，夹到 `SonarServo.Bounds()`（默认 500–2500µs） |
| Line | `0x01` | Read | 无 | 只回结果码 |
| IMU | `0x01` | ReadYaw | 无 | 只回结果码 |
| IMU | `0x02` | ResetYaw | 无 | 两车共用（需 `CAP_IMU` 且 MPU 已校准健康） |

**PCA9685 舵机通道映射表（单一真相源：`firmware/board/board.go` `board.PCB`）**：

| PCA9685 通道 | `board.PCB` 字段 | 物理执行器 | 控制命令与能力门控 | 适用固件 |
|---:|---|---|---|---|
| `ch0` | `SteerServoChan` | 前轮转向舵机 | `DEV_STEERING` `0x01/0x02/0x03` | 仅 `akeman`（`CAP_STEER_SERVO`） |
| `ch1` | `SonarServoChan` | 超声扫描舵机 | `DEV_SONAR` `0x02/0x03` | `akeman` + `arcade` |
| `ch2` | `GimbalYawChan` | 云台水平轴 Yaw | `DEV_STEERING` `0x04` `SetGimbal` | `akeman` + `arcade` |
| `ch3` | `GimbalPitchChan` | 云台俯仰轴 Pitch | `DEV_STEERING` `0x04` `SetGimbal` | `akeman` + `arcade` |

**只读命令的数据返回限制**：`Sonar.Read`、`Line.Read`、`IMU.ReadYaw`
当前应答载荷只有结果码 `OK`，不携带测量值；实时数据通过 `System.Telemetry`
EVT（§5）或 OLED 获取。`System.GetStatus` 是唯一带结构化载荷的查询。

### 3.3 结果码（RSP 载荷首字节）

| 值 | 名称 | 含义 |
|---:|------|------|
| `0` | `OK` | 成功 |
| `1` | `BAD_FRAME` | 坏帧（当前固件不主动发送；预留给显式校验） |
| `2` | `UNKNOWN_CMD` | 未知 DEV/CMD |
| `3` | `BAD_PARAM` | 长度或参数非法 |
| `4` | `BUSY` | 当前状态不允许（如 armed 时调参） |
| `5` | `NOT_ARMED` | 未 armed（如 Link 中未 `SetReady(true)` 就驱动） |
| `6` | `UNSUPPORTED` | 该车/该版本不支持（如 Arcade 的 Auto、System.Reset） |

响应帧的 `DEV/CMD/SEQ` 必须回填请求值；`TYPE=0x02`。结果码非法/被拒绝的
请求**不得改变** `control.State`（唯一例外是长度合法但被权限拒绝的
Drive/Wheel 会刷新 Link 保活时间戳，但不产生驱动）。

### 3.4 `System.GetStatus` 响应载荷

当前固件固定返回 **7 字节**（上位机 `DecodeStatus` 与桌面端向下兼容旧版 5 字节）：

| 偏移 | 字段 | 说明 |
|-----:|------|------|
| 0 | result | `RESULT_OK` (`0x00`) |
| 1 | mode | `0 MODE_RC`、`1 MODE_AUTO_LINE`、`2 MODE_AUTO_AVOID`、`3 MODE_OFFBOARD` |
| 2 | armed | `0` 未武装 / `1` 已武装 |
| 3 | level | 当前速度档 `0..90` |
| 4 | flags | 状态标志（见下） |
| 5–6 | caps | `uint16 BE` 编译期 `control.Caps` 能力位掩码（`bit0` `CAP_STEER_SERVO` .. `bit8` `CAP_OFFBOARD`，详见 `schema.json`） |

`flags` 与遥测位定义一致，但只包含 `State` 能回答的位：

- bit0 armed
- bit1 PS2 OK
- bit2 avoiding（`Avoid.Phase != Idle`）
- bit3 obstacle —— 状态层不填，恒 0（看遥测）
- bit4 实时 IMU 健康态 —— `st.IMUOK`（由 `control.Update` 每拍同步，与遥测 bit4 同口径；静态 IMU 能力由 `caps` bit2 `CAP_IMU` 上报）
- bit5 line active
- bit6 Link
- bit7 failsafe

`Line.Active` 每 tick 按输入刷新（与模式无关）；Link 中 `PS2OK` 每 tick
按最近一次 PS2 读取刷新。

## 4. 帧示例（CRC 已核对）

### 4.1 System.Stop（seq 1）

```
AA 55 01 01 00 00 01 00 5E ED
```

### 4.2 Chassis.SetDrive（throttle=40, turn=10, seq 5）

```
AA 55 01 01 01 01 05 02 28 0A 2F ED
```

### 4.3 Steering.SetPulse（1500µs, seq 7）

```
AA 55 01 01 02 02 07 02 05 DC B5 ED
```

`0x05DC = 1500`（µs）。线上与固件内部脉宽统一为 **微秒（µs）**：固件
`comm` 直接将 µs 夹到本车 `SteerServo.Bounds()`（AkeMan 1167–1833µs）交给
舵机动作。Arcade 无转向舵机时该命令返回 `UNSUPPORTED`。

### 4.4 Ping 响应（seq 0x2A）

```
AA 55 01 02 00 01 2A 01 00 4A ED
```

`TYPE=0x02`、`LEN=1`、载荷 `00`（`OK`）。

### 4.5 遥测 EVT 示例（seq `0x10`）

载荷 16B：mode=0、flags=0x01（armed）、throttle=40、turn=10、
distance=300mm、IR=0x0001、line=0x0010、yaw=10000（100.00°）、
encL=100、encR=50：

```
AA 55 01 03 00 20 10 10 00 01 28 0A 01 2C 00 01 00 10 27 10 00 64 00 32 82 ED
```

## 5. 遥测（24 字节 EVT，向后兼容旧版 16 字节）

`TYPE=0x03`、`DEV=System(0x00)`、`CMD=0x20`；`SEQ` 每帧自增（8 位回绕），
默认每 100ms 发送一次，`SetTelemetry(0)` 可关闭。新固件固定发送 **24 字节**
（`TELEMETRY_LEN=24`），前 16 字节与 v1 完全一致；上位机 `DecodeTelemetry`
同时兼容旧版 16 字节（扩展字段自动填安全默认值，角度为 `0xFF`）与 24 字节。

| 偏移 | 类型 | 字段 | 说明 |
|-----:|------|------|------|
| 0 | u8 | mode | 0 `MODE_RC`、1 `MODE_AUTO_LINE`、2 `MODE_AUTO_AVOID`、3 `MODE_OFFBOARD` |
| 1 | u8 | flags | 见下 |
| 2 | i8 | throttle | 最近驱动帧期望油门（-100..100） |
| 3 | i8 | turn | 最近驱动帧期望转向（-100..100） |
| 4–5 | u16 | `distance_mm` | 超声距离（mm），无效/未就绪为 `0xFFFF` |
| 6–7 | u16 | IR mask | bit0 左 IR、bit1 右 IR（两车均采集） |
| 8–9 | u16 | line mask | bit0–4 对应 Tracking1..5（逻辑有效） |
| 10–11 | i16 | `yaw_cdeg` | IMU 偏航角，0.01° 单位（`10000` = 100.00°） |
| 12–13 | i16 | encL | 左轮 counts/s，饱和 |
| 14–15 | i16 | encR | 右轮 counts/s，饱和 |
| 16 | u8 | failsafe_reason | 0 NONE、1 DISARMED、2 PS2_LOST、3 LINK_LOST、4 MODE_CHANGE、5 PROTOCOL、6 STALL |
| 17 | u8 | level | 当前速度档（0..90） |
| 18 | u8 | flags2 | 扩展标志：bit0 速度闭环开启、bit1 堵转锁存、bit2 具备水平云台轴、bit3 阿克曼转向策略 (`FLAG2_STEER_ACKERMANN`) |
| 19 | i8 | pwmL | 实际输出到 TB6612 的左轮占空比（-100..100） |
| 20 | i8 | pwmR | 实际输出到 TB6612 的右轮占空比（-100..100） |
| 21 | u8 | `pitch_deg` | 俯仰云台当前逻辑角（无云台但有转向舵机时经 `PulseToSteerAngle` 反算为 0..180° 转向等效角，`0xFF` 无此轴） |
| 22 | u8 | `gimbal_yaw_deg` | 水平云台当前角度（0..180°，`0xFF` 无此轴；Go `Telemetry.YawDeg` JSON tag 与 Python 解码字典均统一为 `"gimbal_yaw_deg"`，与 IMU 偏航 `"yaw_cdeg"` / `"yaw_deg"` 严格区分） |
| 23 | u8 | `sonar_deg` | 声呐扫描舵机当前角度（0..180°，`0xFF` 无此轴） |

`flags`：

| 位 | 含义 |
|---:|------|
| 0 | armed |
| 1 | PS2 OK |
| 2 | avoiding（避障 FSM 非 Idle） |
| 3 | obstacle（驱动帧 flag、IR 任一、或有效距离 <350mm） |
| 4 | IMU 可信（两车共用：存在 + 已校准 + Healthy） |
| 5 | line active（当前看到线） |
| 6 | Offboard 模式（`FLAG_LINK`） |
| 7 | failsafe（锁存原因非 None） |

注意：

- 距离字段只在 `SonarValid` 且 `0 ≤ mm ≤ 65535` 时填有效值；否则
  `0xFFFF`。驱动层的“最近有效值 + 200ms 有效窗（60ms 触发周期）”在这里体现。
- `encL/encR` 是每 **50ms** 的编码器增量换算成 counts/s 后的值，不是累计
  计数；同一增量供 50ms 闭环速度环使用，遥测读取缓存。
- 速度环开启时，轮速目标（`SetWheel`/混控输出）经前馈 + 位置式 P/D + 条件积分转为实际 PWM；
  车辆实际是否运动仍由 armed/failsafe 门控。堵转会撤销武装并锁存
  `FAILSAFE_STALL`（通过 24B 遥测 byte 16 `failsafe_reason` 与 byte 18 `FLAG2_STALL` 上报）。
- 遥测只由主环 `uart.Write` 发送；编码使用固定 42B 栈缓冲，无堆分配。

## 6. 请求 / 响应 / 事件时序

### 6.1 单次请求

```
Host                         Car
 │  REQ(seq=N, DEV, CMD)      │
 ├───────────────────────────>│  Decoder.Feed → Mailbox
 │                            │  主环 HandleBatch → 修改 State / 生成 Action
 │  RSP(seq=N, 结果码+载荷)    │
 │<───────────────────────────│  主环 writeFrame（唯一 TX）
 │                            │
 │  EVT Telemetry（异步）      │
 │<───────────────────────────│  每 100ms
```

- 响应必须匹配请求的 `DEV/CMD/SEQ`；host 的 `Request` 会跳过遥测和其他
  不相关帧。
- 遥测是异步的，不要求请求/响应配对。
- 一条请求最多产生一条响应；`SONAR.Read`/`LINE.Read`/`IMU.ReadYaw`
  只回结果码。

### 6.2 Link 会话（典型）

```
ioctl mode offboard      -> OK；进入 Offboard，disarmed；只清 PS2Lost（其他锁存保留）
ioctl arm 1              -> OK；armed（仅 Link）；清全部锁存
ioctl drive 40 10        -> OK；固件锁存该驱动并每拍回放
（可选再发 drive 更新锁存；不发也保持最后速度）
ioctl stop               -> OK；立即停车/disarm，清锁存；仍在 Link
ioctl arm 1              -> OK；重新 arm
ioctl mode manual        -> OK；退出 Link + disarm
```

- `Chassis.SetDrive/SetWheel` 只在 Link + armed 时接受；非 Link 返回
  `UNSUPPORTED`，Link 未 arm 返回 `NOT_ARMED`。
- **最后一条被接受的驱动命令锁存**：armed Link 期间固件每拍把最后
  `SetDrive`/`SetWheel` 回放给 `control.updateLink`，直到更新的驱动命令、
  `Stop`、`SetReady`、模式切换/退出 Link 或 `LinkTimeoutMs` 超时。
  因此 20Hz 主机（如 gamepad 每 50ms 一帧）产生连续运动，不会一冲一停；
  主机静默超过 `LinkTimeoutMs`（默认 500ms；配置 ≤0 仍回退 500ms，永不
  关闭）仍会 LinkLost 停车。
- **Link 心跳**只由 `Chassis.SetDrive/SetWheel`（格式正确即刷新，含被权限
  拒绝的帧）、`System.SetMode(Link)`、`System.SetReady(true)` 刷新；
  `Ping/Status/SetTelemetry` 与调参帧不保活。超时同样作用于 disarmed
  Link，所以进入 Link 后须在 `LinkTimeoutMs` 内 arm（GUI 用 Link+Arm
  一键；ioctl 的 `mode offboard` + `arm 1` 要连续执行）。
- `System.SetReady(true)` 在非 Link 返回 `NOT_ARMED`；非 Link 请用手柄
  START arm。
- `System.Stop`/`Chassis.Stop` 永远 `OK`；Link 中保持 Link 并重启 grace，
  可再次 `SetReady(true)`；主机 Stop（`Batch.Stop`）与 PS2 SELECT
  （`FlagStopped`）都会清除主机舵机覆盖。**Stop 赢过整批**：本批所有已排队
  动作都被丢弃，且同批中位于 Stop 之后的写命令（`SetMode`/`SetReady(1)`/底盘/舵机/声呐/IMU）全部返回 `RESULT_BUSY` 且不修改状态；重复 Stop/SELECT 也跳过
  动作批；主机 Stop 还通过 `SuppressStart` 抑制同拍 PS2 START 重新武装。
- `Mailbox` 满队期间到达的急停帧通过带外锁存（`TakeEmergencyStopFrame`）保留原始 `Dev` 与 `Seq`，确保上位机回包精确配对。
- 超过 `LinkTimeoutMs` 无有效驱动 → 停车、disarm、`Reason=LinkLost`、
  退回 Manual、复位 PID/Line/Avoid。
- 进入 Link 只清 `PS2Lost`；`SetReady(true)` 清全部锁存并 arm；
  `SetReady(false)` 只清 `Armed`。
- PS2 模式键（`L1`/`L2`/`R1`，受 `CAP_LINE`/`CAP_AUTO_AVOID` 约束）退出 Link 并 disarm；PS2 `SELECT` 急停并退回 `RC`；Link 中 PS2 `START` 被忽略。
- 退出 Link 一律 `Armed=false`；Link 不写入 Flash。

### 6.3 错误/坏帧

- 固件解码器在 `VER` 不符、`LEN>32`、CRC 错、Tail 错时回到寻找 `AA 55`；
  若出错字节本身是 `0xAA`，保留为下一帧的潜在同步字节。坏帧不会产生
  `BAD_FRAME` 响应。
- 截断帧不会被发出；后续合法 `AA` 可以重新同步。
- RX goroutine 只解析并入 8 槽 mailbox；满时丢新帧并置 `overflow`，不会
  阻塞串口。主环每 10ms 最多处理 4 帧；固件目前不上报 overflow 事件。
- host `Request` 默认等待 1.5s；超时返回错误，CLI 退出码 3。

## 7. 主机命令权限矩阵（实现版，§10.4）

固件已移除 `PERM_TUNE` 束缚：只要上位机已连接（且未被 `edge/agent` 的 `OwnerVision` 拦截），调参、舵机/云台与模式切换全态允许；切换模式始终自动撤防并复位控制器，转向策略切换保留全模式武装行进静止锁。
“驱动”指 `HostAllows(PERM_DRIVE)`：仅 `Mode==Offboard`，且还需 `Armed=true`。

| 命令 | 非 Link、disarmed | 非 Link、armed | Link、disarmed | Link、armed |
|------|-------------------|----------------|----------------|-------------|
| `System.Stop`、`Chassis.Stop` | OK：停车 + disarm | OK：停车 + disarm | OK：停车 + disarm，仍在 Link | OK：停车 + disarm，仍在 Link |
| `System.Ping`、`System.GetStatus`、`System.SetTelemetry`、`Sonar.Read`、`Line.Read`、`IMU.ReadYaw` | OK | OK | OK | OK |
| `Chassis.SetPID`、`Chassis.SetLevel`、`Chassis.SetSpeedPID`、`Chassis.SetClosedLoop`、`Chassis.SetMaxPulses`、`Chassis.SetHeadingPI` | OK | OK | OK | OK |
| `Chassis.SetSteer` | OK | 静止 OK / 行进 BUSY | OK | 静止 OK / 行进 BUSY |
| `Steering.SetAngle/SetPulse/Center/SetGimbal`、`Sonar.SetServoAngle/SetPulse`、`IMU.ResetYaw` | OK | OK | OK | OK |
| `System.SetReady(true)` | NOT_ARMED | NOT_ARMED | OK（arm） | OK |
| `System.SetReady(false)` | OK（disarm） | OK（disarm） | OK（disarm） | OK（disarm） |
| `System.SetMode(0/1/2)` | OK（只切模式，不 arm） | OK（切模式 + disarm） | OK（退出 Link + disarm） | OK（退出 Link + disarm） |
| `System.SetMode(Link)` | OK（需 `CAP_OFFBOARD`；进入即 disarm） | OK（需 `CAP_OFFBOARD`；进入即 disarm） | OK（重置 grace） | OK（重置 grace + disarm） |
| `System.SetMode(Auto)` | 需 `CAP_AUTO_AVOID` | 需 `CAP_AUTO_AVOID` + disarm | 需 `CAP_AUTO_AVOID` + 退出 Link | 需 `CAP_AUTO_AVOID` + 退出 Link |
| `Chassis.SetDrive/SetWheel` | UNSUPPORTED | UNSUPPORTED | NOT_ARMED | OK（超过 `LinkTimeoutMs` 超时） |
| `System.Reset` | UNSUPPORTED | UNSUPPORTED | UNSUPPORTED | UNSUPPORTED |
| 未知 DEV/CMD | UNKNOWN_CMD | UNKNOWN_CMD | UNKNOWN_CMD | UNKNOWN_CMD |
| 长度/参数非法 | BAD_PARAM | BAD_PARAM | BAD_PARAM | BAD_PARAM |

补充：

- `akeman` 与 `arcade` 两套生产固件均默认置位 `CAP_LINE`、`CAP_AUTO_AVOID`、`CAP_OFFBOARD`、`CAP_IMU`、`CAP_ENCODERS`、`CAP_GIMBAL` 与 `CAP_SONAR_SERVO`；唯一能力差异是 `CAP_STEER_SERVO`（仅 `akeman` 置位）。
- 车型能力检查先于权限/武装（长度合法时）：`arcade` 未置位 `CAP_STEER_SERVO`，因此 `Steering.SetAngle`/`SetPulse`/`Center`（ch0）返回 `UNSUPPORTED`，而 `Steering.SetGimbal`（ch2/ch3）在两车均正常返回 `OK`；`akeman` 双能力共存时，`0x01/0x02/0x03` 严格仅写 ch0，`0x04` 严格仅写 ch2/ch3，互不覆盖。
- `SetPID`/`SetSpeedPID` 每个增益必须在 `0..10000`（×1000），越界
  `BAD_PARAM` 且不改状态；`SetMaxPulses` 任一侧为 0 返回 `BAD_PARAM`；
  `SetPulse` 线上 µs 在 `comm` 夹到标定范围后才转 ns。
- `SetClosedLoop(1)` 会清空速度环历史/锁存并从静止 PWM 开始；`SetClosedLoop(0)` 切换为开环斜坡（兼容无编码器底盘）。三条速度环命令全态支持热调。
- `GetStatus` flags bit4 反映实时 `st.IMUOK`（与遥测 bit4 同口径），bit3 恒 0。
- 被拒绝的请求不改变 `control.State`；只有 `control.SetMode`（PS2 按键/
  控制层兜底）会回退 Manual。
- 同批出现 `Stop` 时，后续非急停写命令返回 `BUSY`；同批发生 `SetMode`/`SetReady` 状态跳变时，后续延迟 Action 返回 `BUSY`；武装行进中 `Chassis.SetSteer` 返回 `BUSY`。
- 急停 `System.Stop`/`Chassis.Stop` 永远 `OK`，即使其他命令被拒绝。

## 8. 上位机 CLI 映射

### 8.1 `host/ioctl`

默认 `-port /dev/rfcomm0`、`-baud 115200`、`-timeout 1.5s`。

| CLI | 帧 | 说明 |
|-----|----|------|
| `ioctl stop` | System.Stop | 急停 |
| `ioctl ping` | System.Ping | |
| `ioctl status` | System.GetStatus | 额外打印 `mode`/`armed`/`level`/`flags` 与 7B `caps` |
| `ioctl drive <throttle> <turn>` | Chassis.SetDrive i8,i8 | -100..100；需 Link + armed |
| `ioctl wheel <left> <right>` | Chassis.SetWheel i8,i8 | -100..100；需 Link + armed |
| `ioctl mode rc\|auto-line\|auto-avoid\|offboard` | System.SetMode u8 | 兼容旧别名 `manual\|line\|avoid\|auto\|link` |
| `ioctl arm 0\|1` | System.SetReady u8 | `arm 1` 只在 Link 生效 |
| `ioctl pid <kp> <ki> <kd>` | Chassis.SetPID 3×i16 | 循迹 PID，增益 ×1000；int16 |
| `ioctl speedpid <kp> <ki> <kd>` | Chassis.SetSpeedPID 3×i16 | 速度环 PID，增益 ×1000 |
| `ioctl headingpi <kp> <ki> <db>` | Chassis.SetHeadingPI 3×i16 | Auto 航向保持 PI 与死区（0.01°） |
| `ioctl closedloop <0\|1>` | Chassis.SetClosedLoop u8 | 1=闭环，0=开环直通 |
| `ioctl maxpulses <l> <r>` | Chassis.SetMaxPulses 2×u16 | 左右满速 50ms 脉冲数，1..65535 |
| `ioctl steer ak\|ar` | Chassis.SetSteer u8 | 切换转向策略（`ak`/`1`=阿克曼，`ar`/`0`=差速；仅 `CAP_STEER_SERVO` + 静止） |
| `ioctl level <0-255>` | Chassis.SetLevel u8 | 固件夹到 0..90 |
| `ioctl servo <ch> <angle>` | ch0=Steering.SetAngle；ch1=Sonar.SetServoAngle | angle 0..180 |
| `ioctl servo-pulse <ch> <us>` | ch0=Steering.SetPulse；ch1=Sonar.SetPulse | **单位 µs** |
| `ioctl gimbal <pitch> <yaw>` | Steering.SetGimbal 2×u8 | 二维云台 ch3 俯仰 / ch2 水平（0..180） |
| `ioctl sonar` | Sonar.Read | 只回结果码 |

退出码：`0` 结果码 OK；`1` 固件返回非 OK；`2` CLI 参数错误；
`3` 串口打开失败/超时。

当前 CLI 没有暴露：`Line.Read`、`IMU.ReadYaw`、`IMU.ResetYaw`、
`System.SetTelemetry`、`Steering.Center`、`Chassis.Stop`、`System.Reset`。
`host/ioctl`、`host/gamepad` 与 `edge/agent` 通过 `pkg/transport` 使用同一套帧；`gamepad` 发
`Chassis.SetDrive` 和退出时的 `System.Stop`。

### 8.2 `host/desktop`（唯一图形地面站）

`host/desktop/protocol.py` 与 `host/desktop/relay.py` 是 Go `pkg/protocol` / `pkg/relay` 的逐字节镜像，均纳入 `python3 scripts/gen-protocol.py --check` 强制校验（含 24B/16B 遥测常量与 11 项中继常量）。旧版 `host/gui/` 与 `host/pi4b/` 已归档至 `legacy/host/`，详见 [`host-architecture.md`](host-architecture.md)。

## 9. 错误处理与重同步

### 9.1 固件侧

- 解码器是逐字节状态机，`Feed` 对任意字节序列都不会 panic。
- 校验失败（VER/LEN/CRC/TAIL）→ `resync`：回到寻找 `AA 55`；若失败字节
  是 `0xAA`，保留为潜在同步字节（处理 `AA AA 55` 连串）。
- 截断帧不会发出；噪声不会产生帧。
- mailbox 8 槽 SPSC：RX 只 `Push`，主环只 `Pop`；满时丢新帧并置
  `overflow`。主环每拍最多 4 帧。
- 每批最多 4 条应答/4 个动作；超出的请求留在 mailbox / 下一拍。
- UART 写只在主环；RX goroutine 不写 UART。

### 9.2 上位机侧

- `Conn.Request` 发送后按 `DEV/CMD/SEQ` 匹配响应；遥测/事件和不相关响应
  被放入 pending 队列，不丢弃。队列上限 32，满时丢最旧；`Poll`/`Request`
  优先取 pending，再读串口。
- 默认超时 1.5s；超时报告 `no response from car (timeout)`，退出码 3。
- 坏 CRC/坏 Tail 的帧被解码器丢弃；host 会继续等待直到超时。
- 没有重传协议；需要时由上层重新执行 CLI/命令。

## 10. 兼容性与变更规则

- `VER=0x01` 是当前唯一版本；任何不兼容的字段/命令语义变化必须升
  `VER`，并同步 Go、Python、host CLI 和本文档。
- 命令/DEV 常量只追加，不重编号；结果码只追加。
- 遥测当前为 24B（向下兼容旧版 16B v1 解码器）；后续扩展需保持前 24B 布局不变或升版本。
- `SetPulse` 永远保持 **µs** 线单位；固件内部 ns 换算是实现细节。
- 命令不写入 Flash；重启回到 `config.go` 默认值。

## 11. 相关文件

- Go 实现：`pkg/protocol/frame.go`、`commands_gen.go`（自动生成）、`enums.go`、`builders.go`、`telemetry.go`、`mailbox.go`
- 单一真相源与生成/校验：`pkg/protocol/schema.json`、`scripts/gen-protocol.py`（`--generate` / `--check`）
- 命令处理：`firmware/comm/{batch,system,chassis,actuators}.go`
- 权限/状态：`firmware/control/safety.go`
- 统一传输层与中继：`pkg/transport/`、`pkg/relay/`、`edge/agent/`
- Python 镜像：`host/desktop/protocol_gen.py`（自动生成）、`host/desktop/protocol.py`、`host/desktop/relay.py`
- Golden/单元测试：`pkg/protocol/*_test.go`、`firmware/comm/commander_test.go`、`host/desktop/test_protocol.py`
