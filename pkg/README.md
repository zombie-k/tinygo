# `pkg/` — 跨层共享 Go 零冗余基础库

## 1. 职责边界

- **负责**：为 STM32 固件、树莓派 `edge/agent`、视觉管线与 `host/ioctl` CLI 提供跨层共用的纯 Go 基础能力：Protocol v2 二进制串口帧与遥测、Relay v2 UDP 多通道分片与媒体帧、统一 `serial://`/`udp://` 传输抽象，以及 STM32 专享 32 位零分配数字格式化。
- **不负责**：具体车辆控制律（归 `firmware/control`）、控制权调度策略（归 `edge/agent`）或 Python 桌面端实现（Python 镜像常量由 `scripts/gen-protocol.py` 生成至 `host/desktop/protocol_gen.py`）。

## 2. 目录与文件图谱

| 子包 | 职责说明 | 子包文档 |
| :--- | :--- | :--- |
| `pkg/protocol/` | Protocol v2 唯一真相源 `schema.json`、生成常量、零分配滑动窗口帧编解码、24B 遥测与带外急停邮箱 | [protocol/README.md](protocol/README.md) |
| `pkg/relay/` | Relay v2 14B UDP 分片/乱序防回放重组、带 `req_id` 控制信令与紧凑二进制媒体帧 | [relay/README.md](relay/README.md) |
| `pkg/transport/` | 统一 `Conn` 串口/UDP 传输端点抽象（UDP 独立 RX 协程与 RPC 隔离） | [transport/README.md](transport/README.md) |
| `pkg/textfmt/` | 固件专享纯 32 位无堆分配数字/字符串格式化工具（`textfmt.go`，消除 `fmt`/`uint64` 软除法，含 `textfmt_test.go`） | — |

## 3. 包依赖 DAG（严格无环）

```mermaid
flowchart BT
  TextFmt["pkg/textfmt (零依赖)"]
  Proto["pkg/protocol (零内部依赖)"]
  Detect["vision/detect"]
  Follow["vision/follow"]
  Relay["pkg/relay"]
  Trans["pkg/transport"]

  Follow --> Detect
  Relay --> Proto
  Relay --> Detect
  Relay --> Follow
  Trans --> Proto
  Trans --> Relay
```

## 4. 核心状态与内存不变量

- `pkg/protocol` 与 `pkg/textfmt` 同时编译进 TinyGo STM32 固件与主机 Go 进程：热路径强制 **0 堆分配**、**零 `fmt`/`float64`/`uint64` 软除法**。
- `pkg/relay` 直接嵌入 `detect.Box`、`follow.Decision`、`follow.Command` 与 `protocol.Telemetry`，**零重复 DTO 结构体**。
- `pkg/transport` 仅运行于主机/树莓派侧，不得被 `firmware/` 导入。

## 5. 对外接口与红线

- 修改协议或中继常量时仅编辑 `pkg/protocol/schema.json`，随后运行 `python3 scripts/gen-protocol.py --generate` 同步三端。
- `pkg/textfmt` 提供 `AppendInt32`、`AppendUint32`、`AppendFixed1`、`AppendFixed2`、`FormatLineBits` 等固定缓冲写入函数，供 OLED 仪表盘与串口诊断输出零分配复用。

## 6. 构建、测试与关联文档

```bash
go test -race -count=1 ./pkg/protocol ./pkg/relay ./pkg/textfmt ./pkg/transport
python3 scripts/gen-protocol.py --check
```

- 协议与中继完整规范：[docs/protocol.md](../docs/protocol.md)
- 全栈架构与依赖边界：[docs/architecture.md](../docs/architecture.md)
