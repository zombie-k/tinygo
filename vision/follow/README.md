# vision/follow — 纯 Go 视觉跟随控制核心

本包（`package follow`）实现零 OpenCV、零 ONNX Runtime、零串口依赖的纯 Go 视觉跟随控制律与节拍器，被树莓派车端中枢 [`edge/agent`](../../edge/agent)、PC 调试工具 [`cmd/preview`](cmd/preview/README.md) 与步进器 `cmd/simstep` 共用。

- 架构与算法原理（三层防抖滤波、单目双估距、二维云台串级双环）：[`docs/vision-design.md`](../../docs/vision-design.md)
- 部署、实操、PC 调试与 3D 仿真联动：[`docs/person-follow.md`](../../docs/person-follow.md)

## 文件与子包

| 文件 / 子包 | 构建标签 | 职责 |
|---|---|---|
| `types.go` | 无 | `Box`/`RawFrame`/`TargetProfile` 别名、`TrackMode`（`chassis`/`gimbal`/`cascade`）、`Command`、`Decision` |
| `params.go` | 无 | `Params`、`DefaultParams`（行人）/ `DefaultFaceParams`（人脸）与三模式映射 |
| `filter.go` | 无 | 三层防抖滤波：One-Euro 框滤波、施密特死区滞回、油门斜率限幅（0 急停旁路） |
| `geometry.go` | 无 | 单目双估距（针孔 vs 俯仰三角）、IoU 连续性锁存与恒速预测 |
| `tracker.go` | 无 | `Tracker` 状态机（`Update`/`UpdateDebug`）、连续时间 PD 转向、二维云台快内环与底盘串级慢外环 |
| `sched.go` | 无 | 100ms 驾驶/云台节拍与 200ms PING 探活判定 |
| `bridge/` | 无 | 零依赖 WebSocket/SSE/JSON 3D 仿真桥接服务（`/ws`、`/events`、`/state`） |
| [`cmd/preview/`](cmd/preview/README.md) | `ort` | 纯本地离线 PC 可视化调试入口（录像/相机/5点与17点骨架叠加/可选 `-ws` 3D 桥接；实车控车与远程拉流统一走 `edge/agent` + `host/desktop`） |
| `cmd/simstep/` | 无 | 纯 Go NDJSON 单一真相源仿真步进 CLI |

## 测试与运行

```bash
# 纯 Go 单测与竞态检查（无需 OpenCV / ORT）
go test -race -count=1 ./vision/detect/... ./vision/follow/...

# PC 本地离线可视化预览（全量参数、3D 桥接与 HUD 图例见 cmd/preview/README.md）
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx -track-mode cascade
```

> 完整 `cmd/preview` 权威手册（17 个启动参数、纯本地预览与 3D 桥接、快捷键与排障表）：[`cmd/preview/README.md`](cmd/preview/README.md)。检测器插件在 `vision/detect/`，采图与三缓冲在 `vision/capture/`，ONNX 权重在 `vision/models/`。
