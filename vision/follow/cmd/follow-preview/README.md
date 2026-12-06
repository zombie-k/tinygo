# `follow-preview` — Ubuntu PC 视觉跟踪可视化调试与实时 3D 桥接

复用与树莓派完全一致的 `Detector.DetectBGR` 和 `Tracker.UpdateDebug`，**不连串口、不向 STM32 发控制命令**，适合在 Ubuntu PC 上接入摄像头或录像回放调试检测、选框、IoU 锁与控制律，并可通过 `-ws :8765` 实时桥接到 3D 仿真器（`vision/sim/sim3d.py` 或 `vision/sim/sim3d.html`）。

## 运行命令

```bash
# 1. USB 摄像头实时调试（默认 -detector auto，支持 YOLOv8n/YOLO11n 与 UltraFace 自动切换）
go run -tags ort ./vision/follow/cmd/follow-preview \
  -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx

# 1b. 切换为 UltraFace 人脸检测 + 纯二维云台模式（Pitch+Yaw 居中追踪，底盘静止）
go run -tags ort ./vision/follow/cmd/follow-preview \
  -camera 0 \
  -model vision/models/ultraface/version-RFB-320.onnx \
  -track-mode gimbal

# 1c. 二维云台快内环 + 底盘串级慢外环模式（观察 HUD 中 PIT/YAW 与大偏角油门衰减）
go run -tags ort ./vision/follow/cmd/follow-preview \
  -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -track-mode cascade

# 2. 离线视频回放并开启截图目录
go run -tags ort ./vision/follow/cmd/follow-preview \
  -video walk.mp4 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -save-dir /tmp/snaps

# 3. 开启实时桥接（同时提供 /ws WebSocket、/events SSE、/state JSON 与托管 sim3d.html）
go run -tags ort ./vision/follow/cmd/follow-preview \
  -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -ws :8765

# 4. 无窗口终端日志模式（仍可配合 -ws :8765 向 3D 仿真推流）
go run -tags ort ./vision/follow/cmd/follow-preview \
  -video walk.mp4 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -headless -ws :8765
```

## 画面颜色与快捷键

- **灰色细框**：被过滤（置信度 `< 0.45` 或高度 `< 8%` 画面高）
- **青色细框**：合格候选框
- **浅青色细框（与选中框重叠时）**：选中目标的原始未滤波检测框（`RawSelected`），用于与粗框直观对比 One-Euro 滤波效果
- **高亮粗框 + 误差连线**：经 One-Euro 滤波后实际参与控制律的目标框（绿色 `TARGET` / 金色 `LOCKED` IoU 连续性锁 / 红色 `VETO` 距离否决）
- **快捷键**：`Space` / `p` 暂停，`r` 重置跟踪器，`s` 保存当前叠加帧 PNG，`q` / `ESC` 退出
