# vision — 视觉跟随子系统

本目录包含视觉感知、摄像头采集、纯 Go 跟随控制律与 3D 闭环仿真，服务 `firmware/app/follow` 差速云台车。完整架构原理与部署手册见：

- **设计原理（五种可插拔检测器 / 关键点估距与举手暂停 / 三层防抖滤波 / 二维云台串级）**：[`docs/vision-design.md`](../docs/vision-design.md)
- **部署实操（模型获取 / 树莓派上车 / PC 预览 / 3D 仿真 / `VFOVDeg` 标定 / INT8 量化）**：[`docs/person-follow.md`](../docs/person-follow.md)

## 目录分层（严格 DAG）

| 路径                                                         | 标签       | 职责                                                         |
| ------------------------------------------------------------ | ---------- | ------------------------------------------------------------ |
| `detect/` + `detect/{yolo,ultraface,yunet,scrfd,yolo26pose}/` | 无 / `ort` | 可插拔 ONNX 检测引擎（`init()` 自注册，动态适配 YOLO / UltraFace / YuNet / SCRFD / YOLO26n-pose） |
| `models/{yolo,ultraface,yunet,scrfd,yolo26}/`                | —          | 本地 ONNX 权重（`*.onnx` 不进 git）                          |
| `capture/`                                                   | 无 / `ort` | 通用 `Slot[T]` / 三缓冲 `FrameSlot`、旋转与 OpenCV 采图（`camera_cv.go`） |
| [`follow/`](follow/README.md)                                | 无         | 纯 Go 控制核心（零 OpenCV/串口）：三模式（`chassis`/`gimbal`/`cascade`）、三层防抖、5点瞳距/17点双肩估距与举手暂停、节拍器 |
| `follow/bridge/`                                             | 无         | PC 调试用 WebSocket/SSE/JSON 3D 桥接服务                     |
| [`follow/cmd/preview/`](follow/cmd/preview/README.md)        | `ort`      | Ubuntu PC 可视化调试入口（录像/相机/5点与17点骨架叠加/可选 `-port`/`-udp`/`-ws`） |
| `follow/cmd/simstep/`                                        | 无         | 纯 Go NDJSON 单一真相源仿真步进 CLI                          |
| [`sim/`](sim/README.md)                                      | —          | Python（`sim_core.py`/`sim3d.py`）与浏览器（`sim3d.html`）3D 闭环仿真器 |

> 树莓派生产入口统一收口于顶层 [`edge/agent`](../edge/agent)（`-tags ort -vision`），复用 `lib/onnxruntime/`（1.22.0，按架构自动匹配 Linux x64 / aarch64 / Windows）。

## 常用命令速查

```bash
# 1) 纯 Go 单测（无 OpenCV / ORT 依赖，覆盖 5 插件 + 关键点估距 + 举手暂停）
go test -race ./vision/detect/... ./vision/follow/... ./firmware/app/follow/ -count=1

# 2) PC 实时预览（-detector auto 自动路由 5 种模型）
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx -track-mode gimbal
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo26/yolo26n-pose-320.onnx -track-mode cascade -ws :8765

# 3) 树莓派生产运行（模式 B 带 UDP 中继；模式 C 独跑加 -listen ""）
go run -tags ort ./edge/agent -port /dev/ttyUSB0 -baud 115200 \
  -vision -camera 0 -track-mode gimbal \
  -model vision/models/scrfd/det_500m.onnx

# 4) 3D 闭环仿真与 Python 单测
python3 -m unittest discover -s vision/sim -p 'test_*.py'
xdg-open vision/sim/sim3d.html
```

## 模型获取与导出（Ultralytics → ONNX）

```bash
# YuNet 2026may（~230 KB 人脸+5点）
curl -L -o vision/models/yunet/face_detection_yunet_2026may.onnx \
  "https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2026may.onnx"

# SCRFD-500M（从 InsightFace 官方 buffalo_sc 包解压 det_500m.onnx，~2.5 MB）
curl -L -o /tmp/buffalo_sc.zip \
  "https://github.com/deepinsight/insightface/releases/download/v0.7/buffalo_sc.zip"
unzip -j /tmp/buffalo_sc.zip "det_500m.onnx" -d vision/models/scrfd/

# YOLO26n-pose（320px 原生免 NMS 行人+17点，支持双肩估距与举手暂停）
python3 -c 'from ultralytics import YOLO; YOLO("yolo26n-pose.pt").export(format="onnx", imgsz=320, opset=12, dynamic=False, nms=False, half=False)'
mv yolo26n-pose.onnx vision/models/yolo26/yolo26n-pose-320.onnx

# YOLOv8n（经典行人检测）
python3 -c 'from ultralytics import YOLO; YOLO("yolov8n.pt").export(format="onnx", imgsz=320, opset=12, dynamic=False, nms=False, half=False)'
cp yolov8n.onnx vision/models/yolo/yolov8n-320.onnx
```

> 关键约束：`opset=12`、`dynamic=False`、`nms=False`（NMS/免 NMS 均在 Go 侧完成）、`half=False`（FP32；Pi 4B 加速请用 `scripts/quantize-yolo-int8.py` 静态 INT8 量化）。完整部署与标定见 [`docs/person-follow.md`](../docs/person-follow.md)。