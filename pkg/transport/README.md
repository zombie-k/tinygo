# `pkg/transport/` — Go 统一串口与 UDP 中继传输抽象

## 1. 职责边界

- **负责**：向 `edge/agent` 与 `host/ioctl` 提供统一的 `transport.Conn` 帧收发接口，透明屏蔽物理串口（`serial://`、`/dev/ttyUSB0`、`/dev/rfcomm0`）与树莓派 UDP 中继（`udp://host:port`）差异。
- **不负责**：帧业务含义解析与车端控制权仲裁（归 [edge/agent](../../edge/agent/README.md) 与 [host/ioctl](../../host/ioctl/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `endpoint.go` | `ParseEndpoint` 端点解析与规范化（识别 `serial://`、`udp://` 与裸设备路径） |
| `serial.go` | `Conn` 统一封装、蓝牙 RFCOMM 建链重试、Protocol v2 流式解码、同步 `Request` 与非阻塞 `Poll` |
| `udp.go` | `udpPort` 异步 UDP 客户端：独立 `rxLoop` 分片重组分流、`keepaliveLoop` 1Hz 订阅续期、`callbackLoop` 回调解耦与 `RequestAgentCmd(req_id)` |
| `transport_test.go` | 端点解析、UDP 并发读写、`req_id` 精确匹配与媒体/控制非阻塞隔离单测 |

## 3. 核心数据结构与并发模型

| 组件 | 线程 / 协程模型 | 核心职责 |
| :--- | :--- | :--- |
| `Conn` | `writeMu` + 原子 `seq` | 对外暴露 `Send`、`Request`、`Poll`、`SendAgentCmd`、`RequestAgentCmd` |
| `udpPort.rxLoop` | 独立后台读协程 | 收包 → `relay.Reassembler` → 按通道分流至 `protoRxCh(64)` / `rpcWaiters[req_id]` / `pendingMedia` |
| `udpPort.callbackLoop` | 独立回调协程 | 最新值覆盖交付 `onStatus` / `onMedia`，避免慢回调反压 UDP 接收环 |
| `udpPort.keepaliveLoop` | 1 Hz 定时协程 | 定期重发 `OpSubscribe`，维持树莓派 3.5s 订阅者租约 |

## 4. UDP 多通道隔离流

```mermaid
flowchart LR
  UDP["UDP Socket"] --> RX["rxLoop (14B Decode + Reassembler)"]
  RX -->|ChanProtoRx| PQ["protoRxCh (容量 64, 满丢最旧)"] --> Read["Conn.Poll / Request"]
  RX -->|ChanAgentRsp| RPC["rpcWaiters[req_id] 精确唤醒"]
  RX -->|ChanAgentRsp / MediaFrame| CB["callbackLoop -> onStatus / onMedia"]
```

## 5. 对外接口与关键不变量

- **控制面与媒体面彻底解耦**：`rxLoop` 独立完成 JPEG/媒体重组与回调投递，绝不阻塞 `Conn.Request` 或 `Conn.RequestAgentCmd`。
- **带 `req_id` 同步 RPC**：`RequestAgentCmd` 自动分配非零单调 `req_id` 并带超时等待精确匹配回包，消除 UDP 并发控制请求错配。
- **有序关闭**：`udpPort.Close()` 先发送 `OpUnsubscribe`，再关闭通道与 Socket 并 `wg.Wait()` 完整回收 3 个后台协程。

## 6. 构建、测试与关联文档

```bash
go test -race -count=1 ./pkg/transport
```

- 串口与中继协议细节：[docs/protocol.md](../../docs/protocol.md)
- 上游调用方：[edge/agent/README.md](../../edge/agent/README.md)、[host/ioctl/README.md](../../host/ioctl/README.md)
