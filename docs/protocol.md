# STM32 双车串口协议 v1

- 日期：2026-11-22
- 适用固件：`app/stm32/akeman`、`app/stm32/arcade`（重构后最终实现）
- 适用上位机：`host/ioctrl`（Go CLI）、`host/desktop`（Tkinter，规范）、`host/gui`（旧版 Python，legacy）
- 传输层：UART1，115200 8N1，无流控；可选 HC-05 蓝牙透传（同样 115200）
- 字节序：所有多字节字段为**大端序**（高字节在前）
- 协议版本：`VER = 0x01`

> 本文描述的是**已实现**的协议行为。除编译与单元测试外，实车/端到端联调尚未执行，见 `docs/verification.md` 与 `docs/known-limitations.md`。
>
> 编码器闭环默认开启；`MaxPulsesL/R`、`speedpid` 的默认值只是估算，使用前必须按 `docs/known-limitations.md` 第 3 节标定。闭环相关命令见 5.20–5.22。

---

## 1. 帧格式

### 1.1 帧结构

```text
偏移  字段      长度  说明
0     SYNC0     1     固定 0xAA
1     SYNC1     1     固定 0x55
2     VER       1     协议版本，当前 0x01
3     TYPE      1     0x01 请求(REQ)、0x02 响应(RSP)、0x03 事件(EVT)
4     DEV       1     设备/模块号（见第 4 节）
5     CMD       1     命令号（见第 4 节）
6     SEQ       1     序列号，0x00–0xFF 回绕；响应原样回填
7     LEN       1     载荷长度，0–32
8     PAYLOAD   LEN   载荷
8+LEN CRC8      1     CRC-8/ATM，覆盖 VER..PAYLOAD 末尾
9+LEN TAIL      1     固定 0xED
```

### 1.2 长度约束

| 常量 | 值 | 含义 |
|---|---:|---|
| `MaxPayload` | 32 字节 | 单帧最大载荷 |
| `FrameOverhead` | 10 字节 | 不含载荷的帧开销 |
| `MaxFrameLen` | 42 字节 | 最大完整帧长 |

- 解析器收到 `LEN > 32` 的帧时立即丢弃当前帧并重新寻找 `AA 55`。
- 编码器对 `LEN > 32` 的包返回 0（不发送）；`NewPacket` 会把超长载荷截断到 32 字节。
- 发送缓冲建议至少 64 字节，接收端按字节流解析，不依赖单次 `read` 的边界。

### 1.3 CRC-8/ATM

| 参数 | 值 |
|---|---|
| 名称 | CRC-8/ATM（也称 CRC-8/SMBUS 同参数） |
| 多项式 | `0x07`（x⁸ + x² + x + 1） |
| 初值 | `0x00` |
| 输入/输出反射 | 否（MSB first） |
| 结果异或 | `0x00` |
| 覆盖范围 | `VER, TYPE, DEV, CMD, SEQ, LEN, PAYLOAD...`（不含 `AA 55` 与 `ED`） |

参考实现（Go，见 `pkg/protocol/protocol.go`）：

```go
func crc8Update(crc, b byte) byte {
	crc ^= b
	for i := 0; i < 8; i++ {
		if crc&0x80 != 0 {
			crc = (crc << 1) ^ 0x07
		} else {
			crc <<= 1
		}
	}
	return crc
}
```

标准校验向量：`CRC8("123456789") = 0xF4`（单元测试 `TestCRC8StandardVector`）。

计算示例（ping 请求，SEQ=1）：

```text
参与 CRC 的字节：01 01 00 01 01 00
逐字节迭代结果： 07 → 12 → 7E → 7A → 66 → 35
完整帧：AA 55 01 01 00 01 01 00 35 ED
```

### 1.4 金帧（Golden Frame）

**ping 请求（SEQ=1）必须为：**

```text
AA 55 01 01 00 01 01 00 35 ED
```

分解：

| 字节 | 值 | 含义 |
|---|---|---|
| `AA 55` | 同步头 | |
| `01` | VER | 版本 1 |
| `01` | TYPE | REQ |
| `00` | DEV | System |
| `01` | CMD | Ping |
| `01` | SEQ | 序号 1 |
| `00` | LEN | 无载荷 |
| `35` | CRC8 | `01 01 00 01 01 00` 的 CRC |
| `ED` | TAIL | 帧尾 |

该帧由 `TestEncodePingGoldenFrame` 与 `TestParserRejectsOversizeLenAndResyncs` 固定；修改帧格式必须先改测试并升级 `VER`。

其他示例帧（供联调对照）：

```text
SetMode(3)  SEQ=2 : AA 55 01 01 00 10 02 01 03 5B ED
SetDrive(50,-20) SEQ=7 : AA 55 01 01 01 01 07 02 32 EC 6A ED
SetPulse(ch1,1500us) SEQ=9 : AA 55 01 01 02 02 09 03 01 05 DC F0 ED
SetSpeedPID(500,800,0) SEQ=10 : AA 55 01 01 01 05 0A 06 01 F4 03 20 00 00 14 ED
SetClosedLoop(1) SEQ=11 : AA 55 01 01 01 06 0B 01 01 1E ED
SetMaxPulses(370,370) SEQ=12 : AA 55 01 01 01 07 0C 04 01 72 01 72 9E ED
SetClosedLoop(0) SEQ=13 : AA 55 01 01 01 06 0D 01 00 64 ED
```

### 1.5 遥测事件金帧

`TestTelemetryGoldenFrame` 固定了 16 字节遥测布局（共 26 字节）：

```text
AA 55 01 03 00 20 05 10 02 07 DD 2A 04 D2 00 03 00 11 DC D8 00 0C FF F8 8A ED
```

对应字段：mode=2、flags=0x07、throttle=-35、turn=42、distance=1234、ir=0x0003、tracker=0x0011、yaw=-9000、speedL=12、speedR=-8。

---

## 2. 帧类型

| TYPE | 名称 | 方向 | 说明 |
|---:|---|---|---|
| 0x01 | REQ | 主机 → 固件 | 请求命令 |
| 0x02 | RSP | 固件 → 主机 | 对 REQ 的响应，`SEQ/DEV/CMD` 与请求一致 |
| 0x03 | EVT | 固件 → 主机 | 主动上报，当前仅遥测 `System.Telemetry` |

- 固件对每条 REQ 都回一条 RSP（坏帧在解析层直接丢弃，不产生 RSP）。
- 遥测 EVT 默认每 100ms 发送，与命令响应互不阻塞：响应在同一 10ms 调度节拍内发出。

---

## 3. 状态码与响应格式

### 3.1 结果码（RSP 载荷首字节）

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | `ResultOK` | 成功 |
| 1 | `ResultBadFrame` | 坏帧（保留；解析层通常直接丢帧，不返回） |
| 2 | `ResultBadCmd` | 未知设备号/命令号 |
| 3 | `ResultBadArg` | 载荷长度不足、参数越界或模式不支持 |
| 4 | `ResultBusy` | 保留，当前未使用 |
| 5 | `ResultNotReady` | 条件不满足（非 Link 下 SetDrive/SetWheel、失效保护模式等） |

### 3.2 一般响应

除特别说明外，RSP 载荷只有 1 字节结果码：

```text
RSP: AA 55 01 02 DEV CMD SEQ 01 <result> <crc> ED
```

### 3.3 带数据响应

| 命令 | RSP 载荷 | LEN |
|---|---|---:|
| `System.Status` | 结果码 + 16 字节遥测 | 17 |
| `Sonar.Read` | 结果码 + `u16 distance_mm` | 3 |
| `Tracker.Read` | 结果码 + `i16 error` + `u16 mask` | 5 |
| `IMU.ReadYaw` | 结果码 + `i32 yaw_centideg` | 5 |

结果码非 0 时，其后不保证有数据字段，主机应先检查 `result`。

---

## 4. 设备与命令表

### 4.1 设备号（DEV）

| DEV | 名称 | akeman | arcade |
|---:|---|---|---|
| 0x00 | System | 支持 | 支持 |
| 0x01 | Chassis | 支持 | 支持 |
| 0x02 | Steering | 支持 | 支持 |
| 0x03 | Sonar | 支持 | 支持 |
| 0x04 | Tracker | 支持 | 支持 |
| 0x05 | IMU | 支持 | 不支持（返回 `BadCmd`） |

### 4.2 命令总表

| DEV | CMD | 名称 | 请求载荷 | 响应 |
|---:|---:|---|---|---|
| 0x00 | 0x00 | System.Stop | 无 | 结果码 |
| 0x00 | 0x01 | System.Ping | 无 | 结果码 |
| 0x00 | 0x02 | System.Status | 无 | 结果码 + 16B 遥测 |
| 0x00 | 0x10 | System.SetMode | `u8 mode` | 结果码 |
| 0x00 | 0x11 | System.SetTelemetry | `u16 ms` | 结果码 |
| 0x00 | 0x12 | System.SetReady | `u8 ready` | 结果码 |
| 0x00 | 0xFF | System.Reset | 无 | 结果码 |
| 0x01 | 0x00 | Chassis.Stop | 无 | 结果码 |
| 0x01 | 0x01 | Chassis.SetDrive | `i8 throttle, i8 turn` | 结果码 |
| 0x01 | 0x02 | Chassis.SetWheel | `i8 left, i8 right` | 结果码 |
| 0x01 | 0x03 | Chassis.SetPID | `i16 kp, i16 ki, i16 kd` | 结果码 |
| 0x01 | 0x04 | Chassis.SetLevel | `u8 level` | 结果码 |
| 0x01 | 0x05 | Chassis.SetSpeedPID | `i16 kp, i16 ki, i16 kd` | 结果码 |
| 0x01 | 0x06 | Chassis.SetClosedLoop | `u8 enabled` | 结果码 |
| 0x01 | 0x07 | Chassis.SetMaxPulses | `u16 left, u16 right` | 结果码 |
| 0x02 | 0x01 | Steering.SetAngle | `u8 ch, u8 angle` | 结果码 |
| 0x02 | 0x02 | Steering.SetPulse | `u8 ch, u16 pulse_us` | 结果码 |
| 0x02 | 0x03 | Steering.Center | `u8 ch` | 结果码 |
| 0x03 | 0x01 | Sonar.Read | 无 | 结果码 + `u16 mm` |
| 0x03 | 0x02 | Sonar.SetServoAngle | `u8 angle` | 结果码 |
| 0x04 | 0x01 | Tracker.Read | 无 | 结果码 + `i16 err` + `u16 mask` |
| 0x05 | 0x01 | IMU.ReadYaw | 无 | 结果码 + `i32 0.01°` |
| 0x05 | 0x02 | IMU.ResetYaw | 无 | 结果码 |

事件（TYPE=0x03，DEV=0x00）：

| EVT CMD | 名称 | 载荷 | 状态 |
|---:|---|---|---|
| 0x20 | System.Telemetry | 16 字节遥测 | 默认 100ms 主动上报 |
| 0x21 | System.Obstacle | — | 已定义，未发送 |
| 0x22 | System.ModeChanged | — | 已定义，未发送 |
| 0x23 | System.Error | — | 已定义，未发送 |

---

## 5. 载荷定义

多字节字段全部大端序。未列出的载荷字节被忽略；载荷短于要求时返回 `ResultBadArg`。

### 5.1 System.Stop（0x00/0x00）与 Chassis.Stop（0x01/0x00）

无载荷。效果（两车一致）：

1. `ready = false`；
2. `throttle = turn = 0`；
3. 清空 Link 下发值与 `lastLink`（`clearLink()`）；
4. 本周期控制输出停车；akeman 前轮回中。

> 停在 Link 模式下时，由于 `ready=false`，500ms 超时分支不会执行，模式保持 Link（遥测 `mode=3`、`FlagLink=1`、`FlagReady=0`）。

### 5.2 System.Ping（0x00/0x01）

无载荷，用于存活检查。失效保护循环中仍可用。

### 5.3 System.Status（0x00/0x02）

无载荷。响应 = 结果码 + 当前 16 字节遥测，与主动上报的遥测布局完全一致。

### 5.4 System.SetMode（0x00/0x10）

```text
u8 mode：0=Manual、1=Tracker、2=Auto、3=Link
```

| 值 | akeman | arcade |
|---:|---|---|
| 0 | Manual；`avoider.Reset()` | Manual |
| 1 | Tracker；`PID.Reset()`、`avoider.Reset()` | Tracker；`PID.Reset()` |
| 2 | Auto；`avoider.Reset()` | **`ResultBadArg`** |
| 3 | Link；`ready=true`、`lastLink=now`、下发值清零 | 同左 |
| 其他 | `ResultBadArg` | `ResultBadArg` |

副作用：切换后下一次控制周期按新模式重新计算输出；akeman 显式清零 `throttle/turn`，arcade 在 `control()` 中重算。akeman 从 Link 切出（0/1/2）时 `clearLink()`。

### 5.5 System.SetTelemetry（0x00/0x11）

```text
u16 ms：期望的遥测周期，单位毫秒
```

固件计算 `div = ms / 10`，夹紧到 `1..100`，再以 10ms 节拍分频发送：

| 输入 ms | div | 实际周期 |
|---:|---:|---:|
| 0–19 | 1 | 10ms |
| 100 | 10 | 100ms（默认） |
| 200 | 20 | 200ms |
| ≥1000 | 100 | 1000ms |

因此有效范围为 10–1000ms，按 10ms 量化。载荷不足 2 字节返回 `ResultBadArg`。

### 5.6 System.SetReady（0x00/0x12）

```text
u8 ready：0=false，非 0=true
```

- 直接设置 `ready`，不改变模式。
- `ready=false` 时下一控制周期停车；akeman 前轮回中。
- 在 Link 模式下重新置 `true` 时：若 `lastLink` 已被 Stop/SELECT 清零且之后没有新的 `SetDrive/SetWheel`，下一控制周期会立即超时回 Manual。`ready=false` 期间的 `SetDrive/SetWheel` 会被接受并刷新 `lastLink`，但不产生运动；重新使能后，仅当最后一次命令距使能不超过 500ms 时才会继续执行（在使能后的首个控制周期判定），否则 Link 超时回 Manual 且不运动。

### 5.7 System.Reset（0x00/0xFF）

无载荷。效果：`mode=Manual`、`ready=false`、油门/转向清零；akeman 额外 `clearLink()`、`avoider.Reset()`；arcade 清零下发值但不清 `lastLink`。

### 5.8 Chassis.SetDrive（0x01/0x01）

```text
i8 throttle：-100（后退）..100（前进）
i8 turn：    -100（左）..100（右）
```

- **仅在 Link 模式生效**；`ready=false` 时命令被接受并刷新 `lastLink`，但不产生运动。重新使能后，仅当最后一次命令距使能不超过 500ms 时才会继续执行，否则 Link 超时回 Manual 且不运动。非 Link 模式返回 `ResultNotReady`。
- 被接受时保存为 `linkThrottle/linkTurn` 并刷新 `lastLink`；输出前再经 `LinkOutput` 限幅到 -100..100。
- 控制周期 20ms：油门/转向 → 混控（akeman `AckermannMix`，arcade `ArcadeMix`）→ 设置速度环目标；TB6612 PWM 由 50ms 速度环写出。

### 5.9 Chassis.SetWheel（0x01/0x02）

```text
i8 left： 左轮速度 -100..100
i8 right：右轮速度 -100..100
```

- 仅在 Link 模式生效；`ready=false` 时命令被接受并刷新 `lastLink`（同时保存反解后的油门/转向），但不产生运动。重新使能后，仅当最后一次命令距使能不超过 500ms 时才会继续执行，否则 Link 超时回 Manual 且不运动。非 Link 模式返回 `ResultNotReady`。
- 固件用 `WheelToArcade` 反解：`throttle=(left+right)/2`，`turn=(left-right)/2`，再做本车混控。注意经过反解再混控后，最终轮速不一定逐位等于输入（限幅顺序导致，见 `docs/implementation.md`）。

### 5.10 Chassis.SetPID（0x01/0x03）

```text
i16 kp, i16 ki, i16 kd：原始系数（固件内部按“放大 1000 倍”使用）
```

- 写入 `trackerPID.Kp/Ki/Kd` 后立即 `PID.Reset()`（清积分与历史误差）。
- 默认值 300/0/800。载荷不足 6 字节返回 `ResultBadArg`。
- 只影响循迹模式。

### 5.11 Chassis.SetLevel（0x01/0x04）

```text
u8 level：0..MaxLevel（默认 90），超过时夹到 MaxLevel
```

- 只设置速度档位，不改变模式与 `ready`。
- 手动/循迹/自动的基础速度随 level 变化；`level` 只在模式输出层缩放一次。

### 5.12 Steering.SetAngle（0x02/0x01）

```text
u8 ch：    PCA9685 通道，0..15；>15 返回 ResultBadArg
u8 angle： 0..180；>180 被夹到 180
```

- 目标通道使用该通道配置的脉宽范围换算：
  - akeman 通道 0（前轮）：1.166–1.833ms；
  - 其余通道（含超声波通道 1）：0.5–2.5ms。
- akeman 若写的是超声波通道，会令 `setSonarPulse` 缓存失效。

### 5.13 Steering.SetPulse（0x02/0x02）

```text
u8 ch：        PCA9685 通道，0..15；>15 返回 ResultBadArg
u16 pulse_us： 脉宽，单位**微秒**，推荐 500..2500
```

固件处理：

1. 读取 `pulse_us`（大端 u16）；
2. **乘以 1000** 换算成纳秒：`pulse_ns = pulse_us * 1000`；
3. `PulseToTick` 按目标通道的 `ServoConfig` **夹紧**到 `MinPulseNs..MaxPulseNs`，再换算成 PCA9685 的 0..4095 tick。

因此：

- 推荐范围 500–2500µs；超出不会被协议层拒绝，而是被通道范围夹紧；
- akeman 通道 0 实际被限制在 **1166–1833µs**（前轮机械安全范围）；
- 超声波通道（通道 1）为 **500–2500µs**；
- 协议层只校验通道号，不单独校验脉宽。

### 5.14 Steering.Center（0x02/0x03）

```text
u8 ch：0..15；>15 返回 ResultBadArg
```

等价于 `SetAngle(ch, 90)`。

### 5.15 Sonar.Read（0x03/0x01）

无载荷。响应载荷：`u16 distance_mm`（结果码之后）。

- 最近一次有效样本；固件每 50ms 触发一次，超过 150ms 无新样本判无效。
- 无效/过期时返回 `0xFFFF`。
- 只在 `0 <= dist` 且 `dist <= 65534` 时上报数值。

### 5.16 Sonar.SetServoAngle（0x03/0x02）

```text
u8 angle：0..180（超出夹紧）
```

写本车配置的超声波舵机通道（默认通道 1）。akeman 同时使声呐角度缓存失效。

### 5.17 Tracker.Read（0x04/0x01）

无载荷。响应载荷：

```text
i16 error：最近一次控制周期计算出的五路循迹误差（约 -200..200）
u16 mask： 直接读取的 5 路电平，bit0..bit4 对应第 1..5 路，低电平置 1
```

- 全部未触发时 `error=0`、`mask=0`。
- arcade 同样支持。

### 5.18 IMU.ReadYaw（0x05/0x01）

无载荷。响应载荷：`i32 yaw_centideg`，单位 0.01°（9000 = 90.00°）。

- 仅 akeman；arcade 对 `DevIMU` 返回 `ResultBadCmd`。
- 偏航为陀螺积分值，存在漂移；可用 `ResetYaw` 清零。

### 5.19 IMU.ResetYaw（0x05/0x02）

无载荷，`mpu.ResetYaw()` 并把遥测偏航清零。

### 5.20 Chassis.SetSpeedPID（0x01/0x05）

```text
i16 kp, i16 ki, i16 kd：编码器闭环的增量 PID 原始系数（固件内部放大 1000 倍）
```

| 字节 | 字段 | 说明 |
|---:|---|---|
| 0–1 | `kp` | 比例系数，非负 |
| 2–3 | `ki` | 积分系数，非负 |
| 4–5 | `kd` | 微分系数，非负 |

- 载荷不足 6 字节或任一系数为负：`ResultBadArg`，参数不变。
- 成功时写入 `SpeedController`，左右轮 PID 与堵转计数复位；掉电后恢复 `config.go` 默认值（500/800/0）。
- 只影响速度环，不影响循迹 PID（`Chassis.SetPID`）。

示例（Kp=500, Ki=800, Kd=0, SEQ=10）：

```text
REQ: AA 55 01 01 01 05 0A 06 01 F4 03 20 00 00 14 ED
```

### 5.21 Chassis.SetClosedLoop（0x01/0x06）

```text
u8 enabled：0=开环，非 0=闭环
```

- 载荷不足 1 字节：`ResultBadArg`。
- 写入后清锁定/堵转计数与 PID 积分；默认 `Enabled=true`。
- 开环时 PWM = 目标（经 `MinPWM` 死区补偿），不做编码器反馈；编码器仍被读取以更新遥测 `SpeedL/SpeedR`。
- 关闭闭环不会改变 `ready`、模式或目标值；再次开启后从当前目标继续。

示例（开启闭环，SEQ=11）：

```text
REQ: AA 55 01 01 01 06 0B 01 01 1E ED
```

### 5.22 Chassis.SetMaxPulses（0x01/0x07）

```text
u16 left： 左轮满速脉冲数（一个 50ms 周期的编码器脉冲数）
u16 right：右轮满速脉冲数
```

| 字节 | 字段 | 说明 |
|---:|---|---|
| 0–1 | `left` | 1..65535；0 非法 |
| 2–3 | `right` | 1..65535；0 非法 |

- 载荷不足 4 字节或任一侧为 0：`ResultBadArg`，参数不变。
- 目标脉冲设定值为 `target × MaxPulses / 100`；默认 370 只是 JBG520 估算，必须实车标定。
- 成功时复位左右 PID、堵转计数与锁定状态。

示例（左右各 370，SEQ=12）：

```text
REQ: AA 55 01 01 01 07 0C 04 01 72 01 72 9E ED
```

> 闭环默认开启：首次烧录或更换编码器/电机后，先 `closedloop 0` 开环确认方向，再用 `maxpulses` 标定，最后闭环调 `speedpid`。完整步骤见 `docs/known-limitations.md` 第 3 节。

---

## 6. 遥测（16 字节）

### 6.1 字段表

| 偏移 | 长度 | 类型 | 字段 | 含义 / 无效值 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | mode | 0 Manual、1 Tracker、2 Auto、3 Link |
| 1 | 1 | u8 | flags | 见 6.2 |
| 2 | 1 | i8 | throttle | -100..100 |
| 3 | 1 | i8 | turn | -100..100 |
| 4 | 2 | u16 | distance_mm | `0xFFFF` 无效/过期 |
| 6 | 2 | u16 | ir_mask | bit0 左、bit1 右；arcade 固定 0 |
| 8 | 2 | u16 | tracker_mask | bit0..bit4 对应 5 路循迹 |
| 10 | 2 | i16 | yaw_centi_deg | 0.01°；积分回绕；arcade 固定 0 |
| 12 | 2 | i16 | speed_l | 左轮 50ms 速度环缓存的实际脉冲数（已乘 `EncoderSignL`） |
| 14 | 2 | i16 | speed_r | 右轮 50ms 速度环缓存的实际脉冲数（已乘 `EncoderSignR`） |

### 6.2 标志位（flags）

| 位 | 掩码 | 名称 | 置位条件 |
|---:|---:|---|---|
| 0 | 0x01 | Ready | `ready=true` |
| 1 | 0x02 | PS2 | 最近一次 PS2 读取成功 |
| 2 | 0x04 | Avoiding | akeman 处于 Auto 且避障状态 ≠ Idle；arcade 恒 0 |
| 3 | 0x08 | Obstacle | akeman：任一红外触发或 `0 <= dist < 350mm`；arcade 恒 0 |
| 4 | 0x10 | IMU | akeman `mpu != nil`；arcade 恒 0 |
| 5 | 0x20 | LineActive | 循迹掩码非 0 |
| 6 | 0x40 | Link | 当前 `mode=3` |
| 7 | 0x80 | Error | 协议保留，当前不置位 |

### 6.3 发送格式

遥测以 EVT 帧发送：

```text
TYPE=0x03  DEV=0x00（System）  CMD=0x20（Telemetry）  SEQ=telemetrySeq（u8 自增）
LEN=16  PAYLOAD=上述 16 字节  CRC8  ED
```

`System.Status` 的响应使用相同载荷，但在结果码之后（LEN=17）。

---

## 7. Link 模式时序

### 7.1 进入

只有 `System.SetMode(3)` 能进入 Link；进入即 `ready=true`、`lastLink=now`、下发值清零。PS2 没有进入 Link 的按键。

### 7.2 保持与超时

刷新 `lastLink` 的命令只有：`SetMode(3)`、`Chassis.SetDrive`、`Chassis.SetWheel`。**Ping/Status 不续期。**

超时判定在每 20ms 控制周期用真实时间 `now`（`time.Now`）计算：

```text
if mode == Link && ready && now - lastLink > 500ms:
    mode = Manual
    ready = false
    停车；akeman clearLink()，arcade 保留 lastLink
```

```text
主机                                固件
 |--- SetMode(3), seq=1 ---------->| mode=Link, ready=1, lastLink=now
 |<-- RSP OK (seq=1) --------------|
 |--- SetDrive(60,0), seq=2 ------>| linkThrottle=60, lastLink=now
 |<-- RSP OK (seq=2) --------------|
 |--- SetDrive(60,0), seq=3 ------>| （主机每 ≤200ms 重发一次）
 |<-- RSP OK (seq=3) --------------|
 |<-- EVT Telemetry (10Hz) --------| mode=3, FlagLink|FlagReady
 |        （主机停止发送）           |
 |                                 | 500ms 后：停车，mode=Manual, ready=0
 |<-- EVT Telemetry ----------------| mode=0, flags 无 Link/Ready
 |                                 | akeman: lastLink 清零
```

### 7.3 Stop/SELECT 后的特殊状态

`System.Stop`、`Chassis.Stop`、PS2 `SELECT` 的共同路径：

- 三者都会置 `ready=false`、清下发值和 `lastLink`，但**不改变模式**。
- 由于 `control()` 在 `!ready` 时提前返回，500ms 超时分支不会被评估，因此模式**保持 Link**：遥测 `mode=3`、`FlagLink=1`、`FlagReady=0`。
- 之后 `SetReady(1)` / PS2 START 重新使能时：若期间没有新的 `SetDrive/SetWheel`，`lastLink` 仍为 0，下一个控制周期会超时回 Manual。`ready=false` 期间的 `SetDrive/SetWheel` 会被接受并刷新 `lastLink`、保存下发值，但不产生运动；重新使能后，仅当最后一次命令距使能不超过 500ms 时才会继续执行（在使能后的首个控制周期判定），否则 Link 超时回 Manual 且不运动。要重新进入 Link 需再发 `SetMode(3)`。
- 主动 `SetMode(0/1/2)` 退出 Link：akeman 在离开 Link 时 `clearLink()`；arcade 直接切换模式、不清 `lastLink`。

### 7.4 PS2 优先级

Link 模式下 PS2 模式键仍然有效且**优先**：按 `L1`→Manual、`L2`→Tracker、`Square`→Auto（akeman），立即退出 Link 并恢复手柄控制；PS2 掉线时 Link 不受影响（`mode == ModeLink` 时不因失联置 `ready=false`）。这些按键直接修改 `mode`，**不调用 `clearLink()`**；残留的 Link 下发值在下次 `SetMode(3)` 时归零。

### 7.5 上位机保活策略

| 工具 | 行为 |
|---|---|
| `./ioctrl drive` / `./ioctrl wheel` | 单次发送；一条命令只续期 500ms，远程驾驶需循环调用或使用 `host/desktop` |
| `host/desktop`（规范） | 用户显式“启用 UART 驾驶”时发一次 `SetMode(3)` + `SetReady(1)`；保持期间每 150ms 仅发 `SetDrive`（普通驾驶）或 `SetWheel`（轮速模式）；收到 `ResultNotReady`、遥测离开 Link、断线或急停时停止续期并发 `Chassis.Stop` |
| `host/gui/ui.py`、`pid.py`（legacy） | 仅在 `target_speed != 0` 时每 200ms 重发 `SetMode(3)` + `SetWheel`；速度为 0 时停止重发，车辆约 500ms 后超时退出 Link（急停先发 `Chassis.Stop`，之后保持 Link/ready=false） |
| `host/gui/simulator.py`（legacy） | 连接时发送一次 `SetMode(3)`，之后每 50ms 发送 `SetDrive`（含中位 0），持续续期 |

---

## 8. 上位机映射

### 8.1 Go CLI：`host/ioctrl`

先在仓库根目录构建 CLI（注意：`go build` 一次传入多个包时只做编译检查，**不会生成可执行文件**）：

```bash
go build -o ./ioctrl ./host/ioctrl   # 或每次使用 go run ./host/ioctrl
./ioctrl [-p PORT] [-b BAUD] <命令> [参数...]
# 默认 -p /dev/rfcomm0 -b 115200，等待响应 2s
```

| 子命令 | DEV/CMD | 载荷 |
|---|---|---|
| `ping` | System.Ping | 无 |
| `status` | System.Status | 无（打印 16B 遥测） |
| `stop` | System.Stop | 无 |
| `mode <0..3>` | System.SetMode | u8 |
| `ready <0|1>` | System.SetReady | u8 |
| `level <0..100>` | Chassis.SetLevel | u8 |
| `drive <thr> <turn>` | Chassis.SetDrive | i8,i8 |
| `wheel <l> <r>` | Chassis.SetWheel | i8,i8 |
| `pid <kp> <ki> <kd>` | Chassis.SetPID | 3×i16（循迹） |
| `speedpid <kp> <ki> <kd>` | Chassis.SetSpeedPID | 3×i16（闭环，非负） |
| `closedloop <0\|1>` | Chassis.SetClosedLoop | u8 |
| `maxpulses <left> <right>` | Chassis.SetMaxPulses | u16,u16（1..65535） |
| `servo <ch> <angle>` | Steering.SetAngle | u8,u8 |
| `pulse <ch> <us>` | Steering.SetPulse | u8,u16（CLI 限制 500..2500） |
| `center <ch>` | Steering.Center | u8 |
| `sonar` | Sonar.Read | 无 |
| `tracker` | Tracker.Read | 无 |
| `yaw` | IMU.ReadYaw | 无 |
| `reset-yaw` | IMU.ResetYaw | 无 |
| `monitor` | — | 持续打印任意收到的帧 |

CLI 的 SEQ 取 `time.Now().UnixNano()` 低 8 位，发送后等待同 SEQ 的 RSP（期间忽略遥测 EVT）。

### 8.2 Python：`host/desktop`

协议库为 `host/desktop/protocol.py`，是 Python 侧唯一实现；旧 `host/gui` 的 `ui.py`/`pid.py`/`simulator.py` 通过 `sys.path` 复用同一文件（legacy）。

| API | 作用 |
|---|---|
| `crc8(data)` | CRC-8/ATM |
| `encode_request(dev, cmd, seq, payload=b"")` | 组 REQ 帧并返回 `bytes` |
| `Parser().feed(data)` | 字节流解析，返回 `dict` 列表（type/dev/cmd/seq/payload） |
| `decode_telemetry(payload)` | 16 字节遥测 → dict（mode/flags/throttle/turn/distance/ir/tracker/yaw/speed_l/speed_r） |
| `encode_telemetry_payload(...)` | 按 `>BBbbHHHhhh` 组 16 字节（测试/模拟用） |

常量与 Go 侧一一对应（`DEV_*`、`CMD_*`、`EVT_*`、`FLAG_*`、`RESULT_*`、`MAX_PAYLOAD`、`MAX_FRAME`）。Python 解析器在一次 `feed` 中会返回所有完整帧（修复了只取首帧的问题）。

桌面应用（Tkinter）直接使用同一协议库：

```bash
python3 -m pip install -r host/desktop/requirements.txt   # pyserial、matplotlib；tkinter 为系统包
python3 host/desktop/main.py                              # GUI，自动列出串口
python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200
python3 host/desktop/main.py --list-ports                 # 列出串口
python3 host/desktop/main.py --self-test                  # CRC、金帧、分片、坏帧重同步、遥测往返
```

- `client.py` 的读线程把完整帧放入事件队列，维护发送 SEQ 与 TX/RX/ERR 统计；`app.py` 只消费事件，不直接读串口。
- UART 驾驶需显式“启用 UART 驾驶”（`SetMode(3)` + `SetReady(1)`）；保持期间每 150ms 仅发送 `SetDrive`/`SetWheel`，不重复 `SetMode(3)`。收到 `ResultNotReady`、遥测离开 Link、断线或急停时停止续期并发 `Chassis.Stop`，避免覆盖 PS2 接管。
- 调参/舵机命令只影响当前开机周期；`~/.tinygo_car_ui.json` 仅保存界面参数（端口、PID 输入值等）。
- `--self-test` 不打开 Tk 窗口，可在无显示器/无硬件环境做协议回归。

> `host/gui` 为 legacy 参考，不再新增功能；其协议常量与解析器已统一到 `host/desktop/protocol.py`。`host/desktop` 的 GUI 手动流程尚未在无显示器环境启动验证，见 `docs/verification.md`。

---

## 9. 错误与边界行为

| 场景 | 固件行为 | 主机应对 |
|---|---|---|
| 帧头噪声 | 逐字节寻找 `AA 55`；`AA AA 55` 也能正确同步 | 无需处理 |
| `VER != 0x01` | 丢帧并从该字节重新同步 | 检查固件/工具版本 |
| `LEN > 32` | 丢帧并重新同步 | 修正编码 |
| CRC 不匹配 | 丢帧并重新同步；不返回 RSP | 重新发送（无内建重传） |
| 尾字节不是 `0xED` | 同上 | 同上 |
| 载荷不足 | 返回 `ResultBadArg` | 检查长度 |
| 未知 DEV/CMD | 返回 `ResultBadCmd` | 检查命令表 |
| `SetMode(2)` 发往 arcade | 返回 `ResultBadArg` | 改用 0/1/3 |
| 非 Link 下 `SetDrive/SetWheel` | 返回 `ResultNotReady` | 先 `SetMode(3)` |
| 舵机通道 >15 | 返回 `ResultBadArg`，不写 PCA9685 | 限制 0..15 |
| `SetPulse` 脉宽越界 | 接受并按通道范围夹紧 | 推荐 500..2500µs |
| `SetSpeedPID` 任一系数为负 | 返回 `ResultBadArg`，PID 不变 | 使用非负原始系数 |
| `SetMaxPulses` 任一侧为 0 | 返回 `ResultBadArg`，参数不变 | 传入实车标定值（1..65535） |
| `SetClosedLoop` 载荷不足 | 返回 `ResultBadArg` | 传 1 字节 0/1 |
| 闭环堵转锁定 | PWM 清零、`ready=false`；需停车/重设参数恢复 | 检查机械卡死后重新使能 |
| UART 命令队列满（容量 4） | 丢弃新包 | 降低发送频率或重试 |
| 坏帧后紧跟好帧 | 解析器可恢复并解析出好帧（`TestParserRecoversAfterBadCRC`） | — |
| 连续多帧同一 `read` | 全部解析（Go `link.feed` 修复） | — |
| 遥测 SEQ 回绕 | u8 自然回绕 | 不需要连续 |
| 失效保护模式 | 只处理 Ping/Status/System.Stop/Chassis.Stop/SetTelemetry，其余 `ResultNotReady` | 复位恢复 |

---

## 10. 版本与兼容性

- 当前版本 `VER=0x01`。`SetSpeedPID(0x05)`/`SetClosedLoop(0x06)`/`SetMaxPulses(0x07)` 是向后兼容的新增命令，不改变帧格式与既有命令语义，仍为 `VER=0x01`。修改以下任一内容必须提升 `VER` 并同步 `host/link`、`host/ioctrl`、`host/desktop/protocol.py`（旧 `host/gui` 复用同一实现）：
  - 帧头/帧尾/字段顺序/CRC 参数；
  - 既有设备号或命令号的含义；
  - 任一载荷或遥测布局。
- `host/pi4b`、`host/gamepad` 仍使用旧 `pkg/ioctrl`（22 字节 `0x55 0xAA` XOR 帧）和 8 字节简化帧，**与 v1 固件不兼容**，已归档到 `archive/host/`。
- 旧 GUI 模拟器使用 `AA 55 ... CC` 帧尾，已被 v1 实现取代；当前唯一 Python 协议实现为 `host/desktop/protocol.py`，`host/gui` 为 legacy 参考。
