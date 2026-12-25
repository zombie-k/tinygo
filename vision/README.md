# `vision/` — 视觉采集、统一 ONNX 检测、级联跟踪与 3D 仿真

## 1. 职责边界

- **负责**：车端与离线研发共用的完整视觉与仿真工具链，覆盖相机采集（GoCV / `rpicam-vid`）、统一 ONNX Runtime 推理底座与 5 个检测插件、二维云台-底盘级联跟踪控制律、HTTP/SSE 调试桥接、纯离线预览工具与 3D 物理在环仿真器。
- **不负责**：STM32 串口桥接与 UDP 中继控制权仲裁（归 [edge/agent](../edge/agent/README.md)）。

## 2. 目录与子包图谱

| 子目录 | 职责说明 | 模块文档 |
| :--- | :--- | :--- |
| `capture/` | 线程安全 `Slot[T]`、带通知通道的三缓冲 `FrameSlot`、`rpicam-vid`（64B 对齐 + 硬件 180°）与 GoCV 零拷贝 JPEG 编码 | [capture/README.md](capture/README.md) |
| `detect/` | 全栈唯一规范 `Box`、统一 `ORTDetector` 执行底座、融合双线性预处理、有上限 NMS 与 5 个薄后处理插件 | [detect/README.md](detect/README.md) |
| `follow/` | 云台-底盘级联控制律、针孔/关键点测距、三级抗抖、C1 传感融合、主动扫描、`bridge` SSE 服务与 `preview`/`simstep` CLI | [follow/README.md](follow/README.md) |
| `sim/` | 3D 物理闭环仿真器（支持 2D 云台、C1 传感器反馈与阿克曼/差速运动学，可由真实 Go `simstep` 驱动） | [sim/README.md](sim/README.md) |

## 3. 依赖 DAG 与单一 Schema 真相

```mermaid
flowchart LR
  Cap["vision/capture"] --> Det["vision/detect (唯一 Box / Keypoint Schema)"]
  Det --> Fol["vision/follow (唯一 Command / Decision / Params / SensorFeedback Schema)"]
  Fol --> Bridge["follow/bridge (SSE)"]
  Fol --> SimStep["follow/cmd/simstep"] --> Sim["vision/sim (Python 3D 仿真)"]
  Fol --> Preview["follow/cmd/preview (离线无控车)"]
```

## 4. 关键性能与构建不变量

- **默认零 CGo 可测**：`vision/capture`、`vision/detect`、`vision/follow` 的纯 Go 逻辑与全部核心单测无需 OpenCV/ORT 即可执行 `go test -race`。
- **统一 `-tags ort` 门禁**：当宿主机存在 `opencv4`（或设置 `ORT_CHECK=1`）时，`scripts/test.sh` 自动编译 `edge/agent`、`preview` 并运行 `go test -tags ort ./vision/detect/...`。
- **全栈零重复 DTO**：`detect.Box` 与 `follow.{Command,Decision,Params,SensorFeedback}` 直接带规范 `snake_case` JSON 标签，被 `pkg/relay`、`bridge`、`simstep` 与上位机共用。

## 5. 构建、测试与关联文档

```bash
go test -race -count=1 ./vision/capture ./vision/detect/... ./vision/follow/...
go build -o /dev/null ./vision/follow/cmd/simstep
python3 -m unittest discover -s vision/sim -p 'test_*.py'
```

- 视觉测距与级联控制理论：[docs/control-theory.md](../docs/control-theory.md)
- 全栈架构图：[docs/architecture.md](../docs/architecture.md)
