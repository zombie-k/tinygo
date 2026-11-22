# 协议 v1 速查

字节级细节与边界行为见 `docs/protocol.md`。

## 帧格式

```text
AA 55 | VER | TYPE | DEV | CMD | SEQ | LEN | PAYLOAD(LEN) | CRC8 | ED
```

- 多字节字段**大端序**；`VER=0x01`；`TYPE`：0x01 REQ、0x02 RSP、0x03 EVT。
- `LEN` 0–32；完整帧最长 42 字节。
- CRC-8/ATM：多项式 `0x07`、初值 `0x00`、MSB first、结果不异或；覆盖 `VER..PAYLOAD`，不含 `AA 55` 与 `ED`。
- 标准向量：`CRC8("123456789") = 0xF4`。

## 金帧（ping 请求，SEQ=1）

```text
AA 55 01 01 00 01 01 00 35 ED
```

其他对照帧：

```text
SetMode(3)  SEQ=2      : AA 55 01 01 00 10 02 01 03 5B ED
SetDrive(50,-20) SEQ=7 : AA 55 01 01 01 01 07 02 32 EC 6A ED
SetPulse(ch1,1500us) SEQ=9 : AA 55 01 01 02 02 09 03 01 05 DC F0 ED
```

改帧格式/命令/载荷前先改 `pkg/protocol` 测试（含金帧测试），并升级 `VER`。

## 结果码（RSP 载荷首字节）

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | OK | 成功 |
| 1 | BadFrame | 保留；解析层通常直接丢帧 |
| 2 | BadCmd | 未知设备/命令 |
| 3 | BadArg | 载荷不足、参数越界或模式不支持 |
| 4 | Busy | 保留 |
| 5 | NotReady | 非 Link 下 `SetDrive/SetWheel`、失效保护等 |

## 命令速查

| DEV | CMD | 名称 | 载荷 | 响应 |
|---:|---:|---|---|---|
| 0x00 | 0x00 | System.Stop | — | 结果码 |
| 0x00 | 0x01 | System.Ping | — | 结果码 |
| 0x00 | 0x02 | System.Status | — | 结果码 + 16B 遥测 |
| 0x00 | 0x10 | System.SetMode | `u8 mode`（0/1/2/3） | 结果码 |
| 0x00 | 0x11 | System.SetTelemetry | `u16 ms`（10–1000，按 10ms 量化） | 结果码 |
| 0x00 | 0x12 | System.SetReady | `u8 ready` | 结果码 |
| 0x00 | 0xFF | System.Reset | — | 结果码 |
| 0x01 | 0x00 | Chassis.Stop | — | 结果码 |
| 0x01 | 0x01 | Chassis.SetDrive | `i8 throttle, i8 turn` | 结果码 |
| 0x01 | 0x02 | Chassis.SetWheel | `i8 left, i8 right` | 结果码 |
| 0x01 | 0x03 | Chassis.SetPID | `i16 kp, i16 ki, i16 kd` | 结果码 |
| 0x01 | 0x04 | Chassis.SetLevel | `u8 level` | 结果码 |
| 0x02 | 0x01 | Steering.SetAngle | `u8 ch, u8 angle` | 结果码 |
| 0x02 | 0x02 | Steering.SetPulse | `u8 ch, u16 pulse_us` | 结果码 |
| 0x02 | 0x03 | Steering.Center | `u8 ch` | 结果码 |
| 0x03 | 0x01 | Sonar.Read | — | 结果码 + `u16 mm` |
| 0x03 | 0x02 | Sonar.SetServoAngle | `u8 angle` | 结果码 |
| 0x04 | 0x01 | Tracker.Read | — | 结果码 + `i16 err` + `u16 mask` |
| 0x05 | 0x01 | IMU.ReadYaw | — | 结果码 + `i32 0.01°` |
| 0x05 | 0x02 | IMU.ResetYaw | — | 结果码 |

- 模式：0 Manual、1 Tracker、2 Auto（仅 akeman）、3 Link。
- `SetPulse` 的 `pulse_us` 为**微秒**，推荐 500–2500；固件乘 1000 后按通道范围夹紧：akeman 前轮通道 0 → 1166–1833µs，其余通道 → 500–2500µs。
- `Sonar.Read` 无有效样本时返回 `0xFFFF`；`Tracker.Read` 的 `mask` bit0–bit4 对应 5 路，低电平置 1。
- IMU 命令在 arcade 上返回 `BadCmd`。

## 遥测（EVT 0x00/0x20，16 字节）

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | u8 | mode | 0/1/2/3 |
| 1 | u8 | flags | 见下 |
| 2 | i8 | throttle | -100..100 |
| 3 | i8 | turn | -100..100 |
| 4 | u16 | distance_mm | `0xFFFF` 无效/过期 |
| 6 | u16 | ir_mask | bit0 左、bit1 右；arcade 固定 0 |
| 8 | u16 | tracker_mask | bit0..bit4 |
| 10 | i16 | yaw_centi_deg | 0.01°；arcade 固定 0 |
| 12 | i16 | speed_l | 左编码器增量 |
| 14 | i16 | speed_r | 右编码器增量 |

flags：bit0 Ready、bit1 PS2、bit2 Avoiding、bit3 Obstacle、bit4 IMU、bit5 LineActive、bit6 Link、bit7 Error（保留）。默认每 100ms 上报；`System.Status` 返回相同 16 字节。

## Link 模式时序

- 只有 `SetMode(3)` 进入 Link：`ready=true`、`lastLink=now`、下发值清零。
- 仅 `SetMode(3)`、`SetDrive`、`SetWheel` 续期；**Ping/Status 不续期**。
- `ready=true` 且 500ms 无续期 → 回 Manual、`ready=false`、停车。
- Stop/SELECT 后 `ready=false`，模式保持 Link（遥测 `mode=3`、FlagLink=1、FlagReady=0）；重新使能后若无新的 `SetDrive/SetWheel`，下一控制周期超时回 Manual。
- Link 下 PS2 模式键优先：L1→Manual、L2→Tracker、Square→Auto（akeman）。
- 上位机：GUI `ui.py`/`pid.py` 仅在速度非 0 时每 200ms 重发 `SetMode(3)+SetWheel`；`simulator.py` 每 50ms 发 `SetDrive`。
- 遗留 `host/pi4b`、`host/gamepad` 使用旧 `pkg/ioctrl` 帧，**不兼容**。

## 上位机入口

- `go build -o ./ioctrl ./host/ioctrl`，子命令：`ping/status/stop/mode/ready/level/drive/wheel/pid/servo/pulse/center/sonar/tracker/yaw/reset-yaw/monitor`。
- Python：`host/gui/protocol.py` 提供 `crc8`、`encode_request`、`Parser.feed`、`decode_telemetry`。
