# `vision/detect/` — 统一 ONNX 检测底座与 5 插件注册表

## 1. 职责边界

- **负责**：定义全栈唯一的规范检测框与关键点契约（`Box`、`Keypoint`、`RawFrame`），提供统一双线性预处理（letterbox/stretch）、带候选上限的 NMS、开闭原则插件注册表，以及在 `-tags ort` 下供全部 5 个模型插件复用的 `ORTDetector` 执行底座。
- **不负责**：视频采集（归 [vision/capture](../capture/README.md)）与跟踪控制律（归 [vision/follow](../follow/README.md)）。

## 2. 目录与文件图谱

| 文件 / 子包 | 职责说明 |
| :--- | :--- |
| `detect.go` | `Detector` 接口、`RawFrame`、`TargetProfile`（`person`/`face`）与跨平台默认 `libonnxruntime` 路径 |
| `box.go` | 全栈唯一规范 `Box`（带 `snake_case` JSON 标签 + 可选 `Keypoints []Keypoint`）、面积/IoU 与带 `maxCandidates` 上限的 `NMS` |
| `preprocess.go` | 统一双线性插值 letterbox 与 stretch 预处理（静态测试与实时视频共用同一数学路径，消除插值漂移） |
| `registry.go` | 开闭原则检测器注册表（`Register`/`Open`/`AutoKind`），支持按模型名自动路由插件 |
| `ort_runner.go` | `//go:build ort` 统一静态/动态输出张量 `ORTDetector` 底座与惰性 `EnsureORT` 初始化 |
| `yolo/` / `yolo26pose/` | 全身行人检测（YOLOv8n）与 17 点 COCO 姿态关键点检测（YOLO26-pose）薄后处理插件 |
| `ultraface/` / `yunet/` / `scrfd/` | 人脸检测（含 YuNet/SCRFD 5 点人脸关键点）薄后处理插件 |
| `detect_test.go` | 预处理、有上限 NMS、注册表与插件后处理单元测试（5 组 `Test*`，支持 `-tags ort`） |

## 3. 核心数据结构与边界

| 类型 | 关键字段与单位 | 说明 |
| :--- | :--- | :--- |
| `Box` | `X, Y, W, H float64`（像素）、`Score float64`（`[0,1]`）、`Keypoints []Keypoint` | 全栈唯一 DTO，被 `follow`、`pkg/relay`、`bridge` 直接复用 |
| `Keypoint` | `X, Y float64`（像素）、`Conf float64`（`[0,1]`） | 5 点人脸（左右眼/鼻/左右嘴角）或 17 点 COCO 骨架 |
| `NMS` | `maxCandidates` 前置截断上限 | 防止暗场低阈值爆出数千框触发 `O(N²)` 延迟尖刺 |

## 4. 统一推理与插件注册流

```mermaid
flowchart LR
  Init["插件 init() -> detect.Register(kind, factory)"] --> Open["detect.Open(kind, modelPath, ortLib)"]
  Raw["RawFrame (BGR)"] --> Pre["preprocess.go (双线性 letterbox / stretch)"]
  Pre --> ORT["ort_runner.go (ORTDetector.Detect)"]
  ORT --> Post["各插件薄 Decode() + 有上限 NMS -> []detect.Box"]
```

## 5. 对外接口与关键不变量

- **严格位于视觉 DAG 最底层**：`vision/detect` 零内部项目依赖，严禁反向导入 `follow`、`relay` 或 `transport`。
- **插值路径唯一**：`preprocess.go` 的双线性预处理同时服务实时帧与单测输入，杜绝离线评测与实车精度漂移。

## 6. 构建、测试与关联文档

```bash
go test -race -count=1 ./vision/detect/...
go test -tags ort -count=1 ./vision/detect/...
```

- 级联跟踪下游：[vision/follow/README.md](../follow/README.md)
- INT8 量化工具：[tools/README.md](../../tools/README.md)
