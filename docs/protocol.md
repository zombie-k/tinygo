# 通信协议规范：Protocol v2（串口）与 Relay v2（UDP）

> 本文档是串口二进制协议 **Protocol v2** 与树莓派无线中继协议 **Relay v2** 的唯一权威规范，严格对齐单一真相源 [pkg/protocol/schema.json](../pkg/protocol/schema.json)。修改任何常量或字段后必须运行 `python3 scripts/gen-protocol.py --generate` 并通过 `--check` 校验。

## 1. Protocol v2 串口二进制帧格式

多字节整型字段一律采用 **大端序（Big-Endian）**，有符号数采用二进制补码表示；波特率默认 `115200 8N1`。

| 字节偏移 | 字段 | 长度 | 取值 / 说明 |
| :---: | :--- | :---: | :--- |
| `0` | `SYNC0` | `1 B` | 固定 `0xAA` |
| `1` | `SYNC1` | `1 B` | 固定 `0x55` |
| `2` | `VER` | `1 B` | 固定 `0x02`（Protocol v2） |
| `3` | `TYPE` | `1 B` | `0x01=REQ`、`0x02=RSP`、`0x03=EVT` |
| `4` | `DEV` | `1 B` | `0=SYSTEM`、`1=CHASSIS`、`2=STEERING`、`3=SONAR`、`4=LINE`、`5=IMU` |
| `5` | `CMD` | `1 B` | 设备内命令号（见第 2 节） |
| `6` | `SEQ` | `1 B` | 请求序号 `0..255`，响应帧原样回显 |
| `7` | `LEN` | `1 B` | 载荷字节数 `0..32`（`MAX_PAYLOAD = 32`） |
| `8 .. 8+L-1` | `PAYLOAD` | `L B` | 命令/响应/事件载荷 |
| `8+L` | `CRC8` | `1 B` | CRC-8/ATM（多项式 `0x07`，初值 `0x00`），覆盖 `VER..PAYLOAD` 共 `6+L` 字节 |
| `9+L` | `TAIL` | `1 B` | 固定 `0xED` |

- 最大单帧总长 `MAX_FRAME = 42 B`（`8 + 32 + 2`）。
- 解码器采用滑动窗口重同步：任意字节校验失败即滑向缓冲内下一个 `0xAA 0x55`，确保随机噪声后紧随的急停帧不被吞噬。

## 2. Protocol v2 命令与响应全表

| `DEV` | `CMD` | 名称 | 权限 | 请求载荷（大端序） | 响应载荷 |
| :---: | :---: | :--- | :---: | :--- | :--- |
| `0` SYSTEM | `0x00` | `CMD_SYSTEM_STOP` | `STOP` | 无（0B） | `[result]`；立即停车并锁存 `FAILSAFE_DISARMED` |
| `0` SYSTEM | `0x01` | `CMD_SYSTEM_PING` | `READ` | 无（0B） | `[result]`；在途机动期间刷新 500ms Offboard 心跳 |
| `0` SYSTEM | `0x02` | `CMD_SYSTEM_STATUS` | `READ` | 无（0B） | **固定 7B**：`[result, mode, armed, level, flags, caps_hi, caps_lo]` |
| `0` SYSTEM | `0x10` | `CMD_SYSTEM_SET_MODE` | `READ` | `[u8 mode]` (`0=RC, 1=LINE, 2=AVOID, 3=OFFBOARD`) | `[result]`；切模式自动撤防并复位控制器 |
| `0` SYSTEM | `0x11` | `CMD_SYSTEM_SET_READY` | `READ` | `[u8 armed]` (`0/1`) | `[result]`；`armed=1` 仅在 `MODE_OFFBOARD` 受理 |
| `0` SYSTEM | `0x12` | `CMD_SYSTEM_SET_TELEMETRY` | `READ` | `[u8 enabled]` (`0/1`) | `[result]`；启停 10 Hz 遥测推送 |
| `1` CHASSIS | `0x00` | `CMD_CHASSIS_STOP` | `STOP` | 无（0B） | `[result]`；等价最高优先急停 |
| `1` CHASSIS | `0x01` | `CMD_CHASSIS_DRIVE` | `DRIVE` | `[i8 throttle, i8 turn]` (`-100..+100 %`) | `[result]`；抢占并取消在途机动 |
| `1` CHASSIS | `0x02` | `CMD_CHASSIS_WHEEL` | `DRIVE` | `[i8 left, i8 right]` (`-100..+100 %`) | `[result]`；直控双轮，抢占在途机动 |
| `1` CHASSIS | `0x03` | `CMD_CHASSIS_SET_LINE_PID` | `DRIVE` | `[i16 kp, i16 ki, i16 kd]` (`×1000`) | `[result]` |
| `1` CHASSIS | `0x04` | `CMD_CHASSIS_SET_LEVEL` | `DRIVE` | `[u8 level]` (`0..90 %`) | `[result]` |
| `1` CHASSIS | `0x05` | `CMD_CHASSIS_SET_SPEED_PID` | `DRIVE` | `[i16 kp, i16 ki, i16 kd]` (`‰ ×1000`) | `[result]` |
| `1` CHASSIS | `0x06` | `CMD_CHASSIS_SET_CLOSED_LOOP` | `DRIVE` | `[u8 enabled]` (`0/1`) | `[result]` |
| `1` CHASSIS | `0x07` | `CMD_CHASSIS_SET_MAX_PULSES` | `DRIVE` | `[u16 left, u16 right]` (`>0`) | `[result]` |
| `1` CHASSIS | `0x08` | `CMD_CHASSIS_SET_HEADING_PID` | `DRIVE` | `[i16 kp, i16 ki, i16 deadband_cdeg]` | `[result]` |
| `1` CHASSIS | `0x09` | `CMD_CHASSIS_SET_STEER_STRATEGY` | `DRIVE` | `[u8 ackermann]` (`0=AR, 1=AK`) | `[result]`；无 `CAP_STEER_SERVO` 时请求 `1` 返回 `UNSUPPORTED` |
| `1` CHASSIS | `0x0A` | `CMD_CHASSIS_TURN_ANGLE` | `DRIVE` | **5B**：`[i16 delta_cdeg, u8 max_spd, u16 timeout_ms]` | `[result]`；100 Hz 本地 IMU 闭环定角，**CCW 左转为正，CW 右转为负** |
| `1` CHASSIS | `0x0B` | `CMD_CHASSIS_DRIVE_DIST` | `DRIVE` | **8B**：`[i32 dist_pulses, u8 max_spd, u8 flags, u16 timeout_ms]` | `[result]`；100 Hz 编码器闭环定距，`flags bit0=HOLD_HEADING` |
| `2` STEERING | `0x01` | `CMD_STEERING_SET_ANGLE` | `DRIVE` | `[u8 deg]` (`0..180°`) | `[result]`；需 `CAP_STEER_SERVO` |
| `2` STEERING | `0x02` | `CMD_STEERING_SET_PULSE` | `DRIVE` | `[u16 pulse_us]` | `[result]`；需 `CAP_STEER_SERVO` |
| `2` STEERING | `0x03` | `CMD_STEERING_CENTER` | `DRIVE` | 无（0B） | `[result]`；前轮转向与云台同步回中 |
| `2` STEERING | `0x04` | `CMD_STEERING_SET_GIMBAL` | `DRIVE` | `[u8 pitch_deg, u8 yaw_deg]` (`0..180°`) | `[result]`；需 `CAP_GIMBAL` |
| `3` SONAR | `0x02` | `CMD_SONAR_SET_SERVO` | `DRIVE` | `[u8 deg]` (`0..180°`) | `[result]`；需 `CAP_SONAR_SERVO` |
| `3` SONAR | `0x03` | `CMD_SONAR_SET_PULSE` | `DRIVE` | `[u16 pulse_us]` | `[result]`；需 `CAP_SONAR_SERVO` |
| `5` IMU | `0x02` | `CMD_IMU_RESET_YAW` | `DRIVE` | 无（0B） | `[result]`；预控制动作清零当前偏航积分 |
| `0` EVT | `0x20` | `CMD_EVT_TELEMETRY` | `EVT` | **固定 24B 遥测载荷**（见第 3 节） | 10 Hz 单向事件帧 |

- **返回码 `Result`**：`0=OK`、`1=UNKNOWN_CMD`、`2=BAD_PARAM`、`3=BUSY`、`4=NOT_ARMED`、`5=UNSUPPORTED`。
- **能力位掩码 `Caps`（`u16`）**：`b0:STEER_SERVO(0x0001)`、`b1:GIMBAL(0x0002)`、`b2:IMU(0x0004)`、`b3:ENCODERS(0x0008)`、`b4:LINE(0x0010)`、`b5:IR(0x0020)`、`b6:SONAR_SERVO(0x0040)`、`b7:AUTO_AVOID(0x0080)`、`b8:OFFBOARD(0x0100)`。

## 3. 24 字节紧凑遥测位图（`TELEMETRY_LEN = 24`）

| 偏移 | 类型 | 字段名 | 物理单位与位定义 |
| :---: | :---: | :--- | :--- |
| `0` | `u8` | `Mode` | `0=RC`、`1=AUTO_LINE`、`2=AUTO_AVOID`、`3=OFFBOARD` |
| `1` | `u8` | `Flags` | `b0:ARMED` `b1:PS2_OK` `b2:AVOIDING` `b3:OBSTACLE` `b4:IMU_OK` `b5:LINE_ACTIVE` `b6:CLOSED_LOOP` `b7:FAILSAFE` |
| `2` | `u8` | `Flags2` | `b0:STEER_ACKERMANN` `b1:MAILBOX_OVF` `b2..3:MANEUVER_STATE(0=IDLE,1=RUNNING,2=DONE,3=ABORTED)` |
| `3` | `u8` | `FailsafeReason` | `0=NONE`、`1=DISARMED`、`2=PS2_LOST`、`3=LINK_LOST`、`4=MODE_CHANGE`、`5=STALL` |
| `4` | `i8` | `Throttle` | 实际输出油门 `-100..+100 %`（含避障/机动） |
| `5` | `i8` | `Turn` | 实际输出转向 `-100..+100 %`（CW 右转为正） |
| `6..7` | `u16 BE` | `DistanceMM` | 超声 3 点中值距离 `mm`（`0 = DISTANCE_INVALID`） |
| `8` | `u8` | `SensorBits` | `b0:IR_LEFT`、`b1:IR_RIGHT`、`b2..6:LINE_1..5`（低有效逻辑化为 `1=触发`） |
| `9` | `u8` | `Level` | 当前速度档 `0..90 %` |
| `10..11` | `i16 BE` | `YawCentiDeg` | IMU 偏航角 `0.01°`（右手系 **CCW 左转为正**） |
| `12..13` | `i16 BE` | `SpeedL` | 左轮速度 `counts/s` |
| `14..15` | `i16 BE` | `SpeedR` | 右轮速度 `counts/s` |
| `16` | `u8` | `SteerDeg` | 前轮转向舵机角 `0..180°`（`0xFF = ANGLE_INVALID`），与云台俯仰完全独立 |
| `17` | `u8` | `SonarDeg` | 声呐舵机角 `0..180°`（`0xFF = ANGLE_INVALID`） |
| `18` | `u8` | `GimbalYawDeg` | 云台水平角 `0..180°`（`0xFF = ANGLE_INVALID`） |
| `19` | `u8` | `GimbalPitchDeg` | 云台俯仰角 `0..180°`（`0xFF = ANGLE_INVALID`） |
| `20..21` | `u16 BE` | `UptimeMs16` | 固件本地单调毫秒时钟低 16 位（`0..65535 ms` 回绕，供 Auto-Tune 消除无线抖动） |
| `22..23` | `i16 BE` | `OdomDelta` | 自上次遥测以来左右轮平均编码器脉冲增量 |

## 4. Relay v2 UDP 多通道协议

### 4.1 14 字节大端分片帧头

| 偏移 | `0..1` | `2` | `3` | `4..7` | `8..9` | `10..11` | `12..13` |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 字段 | `Magic` (`0xCA 0xFE`) | `Version` (`2`) | `Channel` (`1..5`) | `FrameID` (`u32 BE`) | `ChunkIdx` (`u16 BE`) | `TotalChunks` (`u16 BE`) | `PayloadLen` (`u16 BE`) |

- 默认单片 MTU `1200 B`，最大整帧 `2 MiB`（`MaxChunks = 2048`）。
- 5 条逻辑通道：`1=ChanProtoTx`（PC→车串口帧）、`2=ChanProtoRx`（车→PC 串口帧）、`3=ChanAgentCmd`（控制信令）、`4=ChanAgentRsp`（状态应答/广播）、`5=ChanMediaFrame`（同步图传帧）。
- 接收端 `Reassembler` 对 `ChanMediaFrame` 维护单调 `FrameID`，乱序迟到旧帧直接丢弃。

### 4.2 控制面信令（带 `req_id` 精确 RPC 匹配）

- `AgentCmd`（`ChanAgentCmd`）字段：`req_id`、`op`（`subscribe` / `unsubscribe` / `set_owner` / `set_vision` / `reset_tracker` / `get_state`）、`want_video`、`jpeg_quality`、`owner`（`pc` / `vision`）、`vision_mode`（`off` / `stream` / `detect` / `track`）、`track_mode`、`yaw_kp`/`yaw_kd`/`pitch_kp`/`pitch_kd`。
- `AgentRsp`（`ChanAgentRsp`）字段：`req_id`（`0` 为主动广播，非零与对应请求精确匹配）、`ok`、`error`、`owner`、`has_vision`、`has_detector`、`vision_mode`、`track_mode`、`yaw_kp`/`yaw_kd`/`pitch_kp`/`pitch_kd`。

### 4.3 紧凑二进制媒体帧布局（`ChanMediaFrame`）

```text
┌───────────────────┬──────────────────┬───────────────────────┬──────────────────────┬────────────────┐
│ u16 BE meta_len   │ meta_json UTF-8  │ u8 tel_len (0 or 24)  │ 24B binary telemetry │ jpeg_bytes ... │
└───────────────────┴──────────────────┴───────────────────────┴──────────────────────┴────────────────┘
```

- `meta_json` 携带 `ts_ms`、`owner` 与可选 `vision`（直接复用 `detect.Box`、`follow.Decision`、`follow.Command`，零重复 DTO）。
- `24B binary telemetry` 原生复用 Protocol v2 `Telemetry` 载荷，单帧节省 >280 B 无线带宽并零重复 JSON 序列化。

## 5. 三端代码生成与强校验

```bash
# 修改 pkg/protocol/schema.json 后重新生成三端文件
python3 scripts/gen-protocol.py --generate

# 校验 Go (pkg/protocol, pkg/relay) 与 Python (host/desktop/protocol_gen.py) 100% 同步
python3 scripts/gen-protocol.py --check
```

## 6. 配套交互式原理动画

- Protocol v2 滑动窗口重同步、带外急停直通、24B 遥测字段位图、Relay v2 14B 分片/乱序丢弃、`req_id` 匹配与 `ownerGen` 代际令牌栅栏：[04-protocol-relay-authority.html](animations/04-protocol-relay-authority.html)（全部动画见 [animations/README.md](animations/README.md)）
