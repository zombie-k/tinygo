# `vision/follow/` — 二维云台-底盘级联视觉跟随与调试工具

## 1. 职责边界

- **负责**：实现纯 Go、零 CGo 依赖的行人/人脸视觉跟踪控制律（`chassis`/`gimbal`/`cascade` 三模式），整合关键点瞄准、针孔/俯仰双估距、三级连续时间抗抖、C1 车端传感融合防撞与主动扫描，并作为 `Command`/`Decision`/`Params`/`SensorFeedback` 的唯一 JSON Schema 真相源；同时提供 SSE 调试桥接（`bridge/`）、纯离线预览（`cmd/preview/`）与仿真步进器（`cmd/simstep/`）。
- **不负责**：视频采图、ONNX 推理（归 `vision/capture`、`vision/detect`）与串口/UDP 传输（归 `edge/agent`）。

## 2. 目录与文件图谱

| 文件 / 子包 | 职责说明 |
| :--- | :--- |
| `types.go` | 全栈唯一 JSON DTO：`TrackMode`、`State`、`Command`、`Decision`、`SensorFeedback` |
| `params.go` | `Params`（带完整 `snake_case` JSON 标签）、`DefaultParams`（`ForwardPitch=75°`）、`DefaultFaceParams` 与 `EffectiveDeadzone()` |
| `geometry.go` | 关键点/上躯干 `aimPoint` 解算、针孔几何测距与云台俯仰角双估距融合 |
| `filter.go` | 三级抗抖：连续时间 One-Euro 滤波、单一施密特迟滞死区与零旁路非对称加减速斜坡 |
| `safety.go` | C1 遥测融合防撞状态机：IR 防抖、正前超声减速/软刹/滞回/丢回波保持（`HOLD` 保留 `sonarScale` + AK 最低油门保护） |
| `scan.go` | 表驱动双层主动扫描与待机重捕获状态机（`REACQUIRE -> SCAN`） |
| `tracker.go` | 主编排器 `Tracker.Step(now, boxes, fb)`：状态机流转、双轴云台 PD 与串级底盘外环 |
| `sched.go` | 串口/视觉发包节拍调度器 `LinkSched`（与 `edge/agent` 100 Hz 循环协同） |
| `bridge/server.go` | 精简 HTTP + 原生 SSE `/events` 调试桥接（直接序列化 `follow` 类型，无额外 WebSocket 栈） |
| `cmd/preview/` | 纯离线可视化预览工具（`-tags ort`，本地采图 + 检测 + HUD/骨架叠加，**零控车写操作**） |
| `cmd/simstep/` | 供 `vision/sim` 调用的单源 Go 控制律 stdin/stdout JSON 步进器（支持直接 JSON patch 覆盖 `Params`） |
| `tracker_test.go` | 测距、滤波、C1 融合、扫描、云台/串级跟踪与并发安全单测（6 组 `Test*`） |

## 3. 核心参数与物理约定

| 参数 / 字段 | 默认值 / 单位 | 说明 |
| :--- | :--- | :--- |
| `ForwardPitch` | **`75°`**（`DefaultForwardPitchDeg`） | 与 AkeMan 固件云台 Pitch 水平中位严格一致 |
| `VFOVDeg` | `33.1°`（可按实装镜头覆盖） | 行人/人脸双预设统一可配置垂直视场角 |
| `SonarSlowDistMM` / `SonarStopDistMM` / `SonarReleaseDistMM` | `900 / 500 / 660 mm` | C1 软减速、软刹与滞回释放门限 |
| `EffectiveDeadzone()` | `max(Deadzone, GimbalDeadzone)` | 控制与 HUD 唯一共享死区半径口径 |

## 4. 级联跟踪与传感融合流

```mermaid
flowchart LR
  Boxes["[]detect.Box + Keypoints"] --> Filter["filter.go (One-Euro 框滤波)"]
  Filter --> Geom["geometry.go (aimPoint + 针孔/俯仰双估距)"]
  FB["SensorFeedback (STM32 24B 遥测)"] --> C1["safety.go (C1 IR/声呐减速与阻断)"]
  Geom --> Track["tracker.go (内环云台 Yaw/Pitch PD + 外环底盘串级)"]
  C1 --> Track
  Track --> Out["follow.Command + follow.Decision"]
```

## 5. 对外接口与关键不变量

- **单源仿真闭环**：`cmd/simstep` 直接反序列化 `Params` JSON patch 并执行真实 `Tracker.Step`，保证仿真与实车控制律零漂移。
- **`HOLD` 与最低油门安全**：目标短时遮挡进入 `HOLD` 时仍保持 C1 `sonarScale` 减速，并在阿克曼模式下维护 `MinMoveThrottle` 防死区挂停。

## 6. 构建、测试与关联文档

```bash
go test -race -count=1 ./vision/follow/...
go build -o /dev/null ./vision/follow/cmd/simstep
go build -tags ort -o /dev/null ./vision/follow/cmd/preview
```

- 测距公式、三级滤波与级联控制律详解：[docs/control-theory.md](../../docs/control-theory.md)
- 3D 物理仿真：[vision/sim/README.md](../sim/README.md)
