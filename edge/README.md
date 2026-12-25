# `edge/` — 树莓派车端边缘计算层

## 1. 职责边界

- **负责**：运行在车端树莓派上的常驻守护进程，作为 STM32 串口与 PC 无线驾驶舱之间的统一枢纽，负责控制权仲裁（PC vs 视觉）、Protocol v2 串口桥接、Relay v2 UDP 实时中继与可选本地 ONNX 视觉推理驱动。
- **不负责**：底层视觉采集/推理/跟踪算法实现（归 [vision/](../vision/README.md)）与底层实时底盘闭环（归 [firmware/](../firmware/README.md)）。

## 2. 目录与模块图谱

| 子目录 | 职责说明 | 模块文档 |
| :--- | :--- | :--- |
| `edge/agent/` | 统一边缘代理 `car-agent`（支持纯中继无视觉编译与 `-tags ort` 完整视觉编译） | [agent/README.md](agent/README.md) |

## 3. 核心状态归属

- **控制权与视觉态唯一持有者**：`Hub`（`owner ∈ {pc, vision}`、`visionMode ∈ {off, stream, detect, track}`、`ownerGen uint64` 代际令牌）。
- **串口唯一读写所有者**：`edge/agent` 独占打开 STM32 UART（如 `/dev/ttyUSB0` 或 `/dev/serial0`），所有 PC 与视觉控制帧均经 `sendControlledFrame` 串行落盘。

## 4. 车端边缘拓扑流

```mermaid
flowchart LR
  PC["host/desktop / host/ioctl"] <-->|"Wi-Fi UDP Relay v2 (:9000)"| Agent["edge/agent (car-agent)"]
  Cam["CSI / USB 相机"] --> Vis["vision/{capture,detect,follow} (-tags ort)"] --> Agent
  Agent <-->|"UART 115200bps (Protocol v2)"| STM32["STM32F103 固件"]
```

## 5. 对外接口与关键不变量

- 支持两种编译形态：默认零 CGo 纯 Go 编译（纯串口-UDP 中继）与 `-tags ort` 编译（集成 GoCV/rpicam + ONNX Runtime 视觉闭环）。
- 串口连续失败 10 次或收到终止信号时立即取消共享 `runCtx` 并汇合退出，杜绝拔掉串口后的进程死锁。

## 6. 构建、测试与关联文档

```bash
go test -race -count=1 ./edge/agent
go build -o /dev/null ./edge/agent
go build -tags ort -o /dev/null ./edge/agent
```

- 边缘代理详解：[edge/agent/README.md](agent/README.md)
- 全栈架构与控制权仲裁：[docs/architecture.md](../docs/architecture.md)
- Relay v2 规范：[docs/protocol.md](../docs/protocol.md)
