# `host/ioctl/` — Protocol v2 轻量 Go 命令行工具

## 1. 职责边界

- **负责**：面向脚本、SSH 终端与硬件快速排障的零外部 UI 依赖命令行客户端，通过 `pkg/transport` 透明连接物理串口（`/dev/ttyUSB0`）或树莓派 UDP 中继（`udp://host:9000`），发送任意 Protocol v2 控制/查询/机动命令并格式化打印响应。
- **不负责**：图形化示波器/图传显示（归 [host/desktop](../desktop/README.md)）与蓝牙 AT/rfcomm 系统配置（归 [host/bluetooth](../bluetooth/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `main.go` | CLI 参数解析、`parseCommand` 全部 Protocol v2 子命令映射、7B `Status` 格式化输出（直接复用 `protocol.Mode/Result/Caps.String()`） |
| `cli_test.go` | 命令解析、边界校验、`turn-angle`/`drive-dist`/`gimbal`/`status` 帧编码单元测试（3 组 `Test*`） |

## 3. 核心命令速查

| 命令形式 | 对应 Protocol v2 帧 | 物理单位与约束 |
| :--- | :--- | :--- |
| `ping` / `status` / `stop` | `System.Ping` / `Status` / `Stop` | `status` 解码 7B 响应与 `Caps` 名称列表 |
| `mode <rc\|line\|avoid\|offboard>` / `arm <0\|1>` | `System.SetMode` / `SetReady` | `arm 1` 仅在 `offboard` 受理 |
| `drive <throttle> <turn>` / `wheel <l> <r>` | `Chassis.Drive` / `Wheel` | `[-100, +100] %` |
| `turn-angle <cdeg> [max_spd] [timeout_ms]` | `Chassis.TurnAngle` | `cdeg` 单位 `0.01°`，**CCW 左转为正，CW 右转为负** |
| `drive-dist <pulses> [max_spd] [hold0\|1] [timeout_ms]` | `Chassis.DriveDist` | 正前进/负后退，默认开启航向保持 |
| `gimbal <pitch> <yaw>` / `steer <deg>` / `sonar <deg>` | `Steering.SetGimbal` / `SetAngle` / `Sonar.SetServo` | 角度 `[0, 180°]`；AkeMan Pitch 中位 `75°` |
| `speed-pid <kp> <ki> <kd>` / `heading-pid <kp> <ki> <db>` | `Chassis.SetSpeedPID` / `SetHeadingPID` | 增益 `×1000`，死区 `0.01°` |

## 4. 命令执行流

```mermaid
flowchart LR
  CLI["ioctl -port <serial|udp> <cmd ...>"] --> Parse["parseCommand -> protocol.Frame"]
  Parse --> Conn["pkg/transport.Open -> Conn.Request(frame)"]
  Conn --> Print["复用 protocol.Result/Mode/Caps.String() 打印结果"]
```

## 5. 对外接口与关键不变量

- 直接复用 `pkg/protocol/generated_gen.go` 生成的枚举与 `String()`，不维护独立字符串映射表。
- 非 `RESULT_OK` 或超时均返回非零进程退出码，便于在自动化测试脚本中串联断言。

## 6. 构建、测试与使用示例

```bash
go test -v -count=1 ./host/ioctl
go build -o /tmp/ioctl ./host/ioctl

# 串口或 UDP 快速探活与查询能力位
/tmp/ioctl -port /dev/ttyUSB0 status
/tmp/ioctl -port udp://192.168.1.50:9000 ping
```

- Protocol v2 完整命令参考：[docs/protocol.md](../../docs/protocol.md)
- 传输层实现：[pkg/transport/README.md](../../pkg/transport/README.md)
