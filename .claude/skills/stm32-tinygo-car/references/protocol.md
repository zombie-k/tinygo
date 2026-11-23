# 协议速查（pkg/protocol v1）

唯一实现：`pkg/protocol`；Python 镜像：`host/gui/protocol.py`。完整说明见
`docs/protocol.md`。

## 帧格式（大端载荷）

| 偏移 | 字段 | 说明 |
|-----:|------|------|
| 0–1 | `AA 55` | 同步 |
| 2 | `VER` | 固定 `0x01` |
| 3 | `TYPE` | `0x01` REQ、`0x02` RSP、`0x03` EVT |
| 4 | `DEV` | System 0、Chassis 1、Steering 2、Sonar 3、Tracker 4、IMU 5 |
| 5 | `CMD` | 命令 |
| 6 | `SEQ` | 响应回填；遥测自增 |
| 7 | `LEN` | 载荷 0..32 |
| 8.. | `PAYLOAD` | LEN 字节 |
| N+1 | `CRC8` | poly `0x07`、init `0`，覆盖 `VER..PAYLOAD` |
| N+2 | `TAIL` | 固定 `0xED` |

最大 42B（8 头 + 32 载荷 + CRC + Tail）。坏 `VER`/`LEN>32`/CRC/Tail 直接
丢弃并重同步到 `AA 55`；坏帧不产生 `BAD_FRAME` 响应。

CRC 金标：`CRC8("123456789") = 0xF4`。

## Golden 帧

```
System.Ping, seq 0x2A:  AA 55 01 01 00 01 2A 00 0C ED
Steering.SetPulse 1500µs, seq 7:  AA 55 01 01 02 02 07 02 05 DC B5 ED
```

`SetPulse` **线上单位是微秒（µs）**，固件 `×1000` 转 ns 后夹到
`MinPulseNs..MaxPulseNs`（AkeMan 1.166–1.833ms）。

## 命令摘要

| DEV.CMD | 名称 | 要点 |
|---------|------|------|
| System 0x00 | Stop | 停车 + disarm；Link 中保持 Link |
| System 0x01 | Ping | 存活 |
| System 0x02 | GetStatus | 返回 `[result, mode, armed, level, flags]` |
| System 0x10 | SetMode | 0 Manual、1 Tracker、2 Auto、3 Link |
| System 0x11 | SetReady | `1`=arm 仅 Link；`0`=disarm |
| System 0x12 | SetTelemetry | 0/1，100ms EVT |
| Chassis 0x01/0x02 | SetDrive / SetWheel | -100..100；仅 Link+armed |
| Chassis 0x03 | SetPID | 3×i16，循迹 PID，增益 ×1000，每项须 `0..10000`；越界 `BAD_PARAM`；仅可调时 |
| Chassis 0x04 | SetLevel | u8 0..MaxLevel(=90)；仅可调时 |
| Chassis 0x05 | SetSpeedPID | 3×i16，编码器速度环 PID，增益 ×1000；仅可调时 |
| Chassis 0x06 | SetClosedLoop | u8 0/1；1=闭环，0=目标直通 PWM；仅可调时 |
| Chassis 0x07 | SetMaxPulses | 2×u16 大端，左右满速 50ms 脉冲数，必须 >0；仅可调时 |
| Steering 0x01/0x02/0x03 | SetAngle / SetPulse / Center | ch0；Arcade 无转向舵机 → `UNSUPPORTED`；SetPulse 线上 µs 夹到标定范围 |
| Sonar 0x01/0x02 | Read / SetServoAngle | Read 只回结果码；ch1 |
| Tracker 0x01 | Read | 只回结果码 |
| IMU 0x01/0x02 | ReadYaw / ResetYaw | ResetYaw 仅 AkeMan；Arcade `UNSUPPORTED` |
| System.Reset 0xFF | — | 不支持 |

结果码（RSP 首字节）：`0 OK`、`1 BAD_FRAME`、`2 UNKNOWN_CMD`、
`3 BAD_PARAM`、`4 BUSY`、`5 NOT_ARMED`、`6 UNSUPPORTED`。

## 权限摘要

- 只读与 Stop 永远接受；Stop 始终急停并 disarm。
- 调参（PID/level/速度环/舵机/ResetYaw）仅 `!Armed || Link`；非 Link armed
  返回 `BUSY`。
- 驱动仅 `Link && Armed`；非 Link 返回 `UNSUPPORTED`，未 arm 返回
  `NOT_ARMED`。
- `SetReady(true)` 仅 Link；`SetMode(0/1/2)` 非 Link armed 返回 `BUSY`。
- Arcade `AllowAuto=false`：`SetMode(Auto)` 返回 `UNSUPPORTED` 且不退出 Link。
- 被拒绝的请求不改变 `control.State`；只有 `control.SetMode` 回退 Manual。
- 车型能力检查先于权限/武装检查：Arcade 的 `Steering.*`、`IMU.ResetYaw`
  返回 `UNSUPPORTED`（不是 `OK` 假成功）；`GetStatus` flags bit4=`HasIMU`
  （能力位，host 渲染为 `imu_cap`；遥测 bit4 才是 IMU 健康 `imu`）、
  bit3 恒 0（障碍位只在遥测）。

## 遥测（16B EVT）

`TYPE=0x03`、`DEV=System(0)`、`CMD=0x20`；默认每 100ms 一帧，seq 自增。

| 偏移 | 字段 |
|-----:|------|
| 0 | mode u8 |
| 1 | flags：bit0 armed、bit1 PS2、bit2 avoiding、bit3 obstacle、bit4 IMU、bit5 line active、bit6 Link、bit7 failsafe |
| 2–3 | throttle i8、turn i8 |
| 4–5 | distance mm u16（无效 `0xFFFF`） |
| 6–7 | IR mask u16（Arcade 恒 0） |
| 8–9 | line mask u16（bit0–4） |
| 10–11 | yaw i16，0.01° |
| 12–15 | encL/encR i16 counts/s（饱和） |

## Link 语义

- 进入 Link 即 disarm；只清除 `PS2Lost`，`Disarmed`/`LinkLost` 等锁存保留。
  需 `SetReady(true)` 才 arm；它会清除全部锁存。
- armed Link 期间固件锁存最后一条被接受的驱动并每拍回放；直到更新的驱动、
  `Stop`、`SetReady`、模式切换/退出 Link 或 `LinkTimeoutMs`（默认 500ms）
  超时。Link 心跳只由 Drive/Wheel（含被拒绝的帧）、`SetMode(Link)`、
  `SetReady(true)` 刷新；Ping/Status/调参帧不保活，超时也作用于
  disarmed Link，因此进入 Link 后应尽快 arm（GUI 用 Link+Arm 一键）。
- 无驱动超过 `LinkTimeoutMs` → 停车、disarm、`LinkLost`、退回 Manual。
  配置 `LinkTimeoutMs<=0` 仍按 500ms，超时永不关闭。
- `Stop`/SELECT 都会清主机舵机覆盖；前者经 `Batch.Stop`，后者经
  `FlagStopped` 传到应用层。
- START 在 Link 被忽略；L1/L2/Square 退出 Link；SELECT 急停并退回 Manual。
- 退出 Link 一律 disarm；Link 不写入 Flash。
