# `pkg/protocol/` — Protocol v2 串口二进制协议与单一真相源

## 1. 职责边界

- **负责**：维护全栈唯一的协议真源 `schema.json`，提供 TinyGo/Go 双端共用的 Protocol v2 零分配帧编解码、滑动窗口重同步解码器、24 字节紧凑遥测序列化、强类型请求帧构造器、7 字节 Status 解码及带外急停锁存邮箱（`Mailbox`）。
- **不负责**：底层串口/UDP I/O 读写（归 [pkg/transport](../transport/README.md)）与固件命令分发执行（归 [firmware/comm](../../firmware/comm/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `schema.json` | Protocol v2 与 Relay v2 常量、枚举、能力位及 JSON 字段清单的唯一真相源 |
| `generated_gen.go` | 由 `scripts/gen-protocol.py` 自动生成：帧头常量、命令码、`Mode`/`Result`/`FailsafeReason`/`ManeuverState`/`Caps` 枚举及 `String()` 方法（禁手改） |
| `frame.go` | CRC-8/ATM (`0x07`)、`Encode`、滑动窗口重同步 `Decoder.Feed` 与急停帧判定 `IsEmergencyStop` |
| `telemetry.go` | 24B 紧凑遥测结构体 `Telemetry`、`PackSensorBits`/`PackFlags2`、`EncodeTelemetry`/`DecodeTelemetry` |
| `builders.go` | 强类型请求帧构造函数（含 `TurnAngleFrame`、`DriveDistFrame`、`GimbalFrame`）与 7B `DecodeStatus` |
| `mailbox.go` | 固定容量 16 槽 SPSC 环形邮箱，内建带外急停帧锁存与溢出告警计数 |
| `*_test.go` | 帧编解码、滑动窗口抗噪、零分配基准、遥测往返、构造器与邮箱单元测试（共 19 组 `Test*`） |

## 3. 核心数据结构与物理量纲

| 类型 / 字段 | 字节布局 / 单位 | 说明 |
| :--- | :--- | :--- |
| `Frame` | `8B 头 + 0..32B 载荷 + 1B CRC8 + 1B 0xED` | 最大 `42 B`，多字节字段统一大端序 |
| `Telemetry` | 固定 `24 B`（`TELEMETRY_LEN`） | 含独立 `SteerDeg`、`SonarDeg`、`GimbalYawDeg`、`GimbalPitchDeg`、`UptimeMs16`、`OdomDelta`、`SensorBits` 与 `Flags2(ManeuverState/MailboxOvf)` |
| `Status` | 固定 `7 B` 响应载荷 | `[result, mode, armed, level, flags, caps_hi, caps_lo]` |
| `TurnAngleFrame` | `5 B`：`i16 delta_cdeg, u8 max_spd, u16 timeout_ms` | `delta_cdeg` 单位 `0.01°`，**CCW 左转为正，CW 右转为负** |
| `DriveDistFrame` | `8 B`：`i32 dist_pulses, u8 max_spd, u8 flags, u16 timeout_ms` | 正前进/负后退，`bit0 = DRIVE_DIST_HOLD_HEADING` |

## 4. 帧解码与带外急停流

```mermaid
flowchart LR
  Bytes["串口字节流 (含随机噪声)"] --> Dec["Decoder.Feed(b) 滑动窗口重同步"]
  Dec -->|"CRC8 与 0xED 校验通过"| MB["Mailbox.Push(frame)"]
  MB -->|队列正常| Ring["16 槽 SPSC 环形队列"]
  MB -->|队列已满且为急停帧| OOB["带外急停锁存槽 (保 Dev/Seq)"]
  MB -->|队列已满普通帧| Ovf["置位 overflow → 遥测 FLAG2_MAILBOX_OVF"]
```

## 5. 对外接口与关键不变量

- **热路径零分配**：`Encode`、`Decoder.Feed`、`EncodeTelemetry`、`DecodeTelemetry` 与 `Mailbox.Push/Pop` 均保证 `AllocsPerRun == 0`。
- **抗残帧重同步**：当头部校验或 CRC 失败时，解码器从同步字节后的下一个 `0xAA 0x55` 滑动重同步，绝不吞掉紧随其后的急停帧。
- **严格 v2 校验**：`DecodeTelemetry` 仅接受 `Len == 24`，`DecodeStatus` 仅接受 `Len == 7`。

## 6. 构建、测试与关联文档

```bash
python3 scripts/gen-protocol.py --check
go test -race -count=1 ./pkg/protocol
```

- Protocol v2 完整字节布局与命令表：[docs/protocol.md](../../docs/protocol.md)
- 代码生成脚本说明：[scripts/README.md](../../scripts/README.md)
