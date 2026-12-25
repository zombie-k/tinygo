# `pkg/relay/` — Relay v2 多通道 UDP 分片与媒体帧契约

## 1. 职责边界

- **负责**：定义 PC 与树莓派 `edge/agent` 之间的 Relay v2 UDP 协议层，提供 14 字节大端分片/重组、基于单调 `FrameID` 的乱序丢弃、带 `req_id` 的控制面信令（`AgentCmd`/`AgentRsp`），以及零重复 DTO 的紧凑二进制媒体帧编解码。
- **不负责**：UDP Socket 读写、订阅者生命周期维护（归 [edge/agent](../../edge/agent/README.md) 与 [pkg/transport](../transport/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `generated_gen.go` | 由 `pkg/protocol/schema.json` 生成的 Magic/Version/HeaderLen/Channel/Owner/VisionMode/Op 常量（禁手改） |
| `packet.go` | 14B 分片头编解码（`DecodeChunk`、`SplitInto` 可复用分片切片缓冲） |
| `reassembler.go` | 扁平 4 槽超时分片重组器（`Reassembler`），对 `ChanMediaFrame` 实施单调 `FrameID` 乱序拦截与丢包统计 |
| `control.go` | 控制面 `AgentCmd`（含 `req_id`）与 `AgentRsp` JSON 契约，字段集合受 `gen-protocol.py --check` 强校验 |
| `media.go` | `VisionMeta` / `FrameMeta` / `MediaFrame` 定义及紧凑二进制媒体帧 `EncodeMediaFrame`/`DecodeMediaFrame` |
| `relay_test.go` | 分片重组、乱序丢弃、媒体帧 24B 遥测往返与控制面 JSON 单元测试 |

## 3. 核心数据结构与载荷格式

| 通道 / 结构 | 字节布局 / 语义 |
| :--- | :--- |
| 14B 分片帧头 | `[0..1] 0xCA 0xFE` / `[2] Ver=2` / `[3] Chan(1..5)` / `[4..7] FrameID u32` / `[8..9] ChunkIdx u16` / `[10..11] TotalChunks u16` / `[12..13] PayloadLen u16` |
| 5 条逻辑通道 | `1=ChanProtoTx`、`2=ChanProtoRx`、`3=ChanAgentCmd`、`4=ChanAgentRsp`、`5=ChanMediaFrame` |
| `MediaFrame` 紧凑载荷 | `[u16 BE meta_len][meta_json UTF-8][u8 tel_len=0\|24][24B binary telemetry][jpeg_bytes]` |
| `VisionMeta` | 直接复用 `[]detect.Box`、`*follow.Decision`、`*follow.Command`，零镜像结构体 |

## 4. 媒体帧编码与分片重组流

```mermaid
flowchart LR
  MF["MediaFrame (Meta + 24B Tel + JPEG)"] --> Enc["EncodeMediaFrame (24B 原生二进制遥测)"]
  Enc --> Split["SplitInto (MTU=1200B, 14B Header)"]
  Split -->|UDP Datagrams| Reasm["Reassembler (4 槽 + 单调 FrameID 防旧帧回放)"]
  Reasm --> Dec["DecodeMediaFrame -> FrameMeta + Telemetry + JPEG"]
```

## 5. 对外接口与关键不变量

- **单调防乱序**：`ChanMediaFrame` 的 `FrameID` 严格单调递增；迟到旧帧分片在重组前直接丢弃，避免画面倒流与缓存污染。
- **控制面 RPC 对齐**：`AgentCmd.ReqID != 0` 时 `AgentRsp` 原样回显 `req_id`；`ReqID == 0` 表示车端主动广播状态变更。
- **零 300B JSON 膨胀**：`FrameMeta.Telemetry` 标记 `json:"-"`，由 `EncodeMediaFrame` 原生写入 24B Protocol v2 二进制载荷。

## 6. 构建、测试与关联文档

```bash
go test -race -count=1 ./pkg/relay
python3 scripts/gen-protocol.py --check
```

- Relay v2 完整字段与控制面时序规范：[docs/protocol.md](../../docs/protocol.md)
- 树莓派中继实现：[edge/agent/README.md](../../edge/agent/README.md)
