# 视觉跟踪 PC 可视化调试、实时桥接与 3D 闭环仿真

- 适用代码：`vision/follow/{tracker.go,params.go,filter.go,geometry.go}`（`Decision` / `UpdateDebug`）、`vision/follow/bridge/server.go`（零依赖 WS/SSE 桥接，上限 32 订阅者、2s SSE 保活）、`vision/follow/cmd/preview/*`、`vision/follow/cmd/simstep/*`、`vision/sim/{sim_core.py,sim3d.py,test_sim.py,sim3d.html}`
- 目标环境：Ubuntu PC（桌面调试，**默认不连串口；可选 `-port` 直连或 `-udp` 远程预览**）

本文档说明视觉行人跟随系统的桌面验证、实时桥接与双端（Python + 浏览器）3D 闭环仿真工具：

1. **真实视频流跟踪调试 Demo（`vision/follow/cmd/preview`）**：在 Ubuntu PC 上接入摄像头或录像文件，运行与树莓派完全一致的 YOLOv8n / UltraFace 推理与 `Tracker` 控制律，在 OpenCV 窗口实时叠加候选框、目标框、死区、误差向量和全部控制决策参数。
2. **零依赖实时桥接服务（`vision/follow/bridge`）**：为 `preview` 增加 `-ws :8765` 参数，使用纯 Go 标准库同时提供 `/ws`（RFC 6455 WebSocket，供 `sim3d.html`）、`/events`（SSE 2s 保活，供 `sim3d.py`）和 `/state`（JSON 快照），限制最大 32 并发订阅者并设置 HTTP 读头/空闲超时。
3. **纯 Go 步进桥接 CLI（`vision/follow/cmd/simstep`）**：通过 stdin/stdout NDJSON 直接调用 `vision/follow.Tracker.UpdateDebug`，向仿真器/自动化脚本提供单一真相源。
4. **双端 3D 闭环仿真器（`vision/sim/sim3d.py` & `vision/sim/sim3d.html`）**：默认参数已与 `vision/follow/params.go` 对齐（`VFOV = 33.1°`、`Pitch = [15°, 175°]`、`PitchMaxDegPerSec = 60°/s`、`PitchGain = 50`）。Python 版采用 `sim_core.py` + `sim3d.py` 分层实现；HTML 版支持浏览器零依赖离线预览。

## 1. 工程布局与解耦原则

```text
vision/
├── follow/
│   ├── params.go / tracker.go / filter.go / geometry.go  # 核心控制律：Decision 快照与 Tracker.UpdateDebug()
│   ├── bridge/server.go       # 零依赖实时桥接服务端（/ws WebSocket + /events 2s保活SSE + /state，上限32订阅）
│   └── cmd/
│       ├── preview/           # Ubuntu PC 可视化调试入口（支持无串口、-port 直连、-udp 远程预览与 -ws 推流）
│       └── simstep/           # 纯 Go NDJSON 步进 CLI（单一真相源）
└── sim/
    ├── sim_core.py            # 纯 Python 控制律、350mm 声呐门控、ArcadeMix、针孔投影与 SSE 客户端
    ├── sim3d.py               # Python 版 3D 闭环仿真器（matplotlib 交互界面，功能与 HTML 对齐）
    ├── test_sim.py            # Python 仿真核心单元测试
    ├── sim3d.html             # 浏览器版零依赖 3D 闭环仿真器（支持 WebSocket 实时桥接）
    └── README.md
```

## 2. `Tracker.UpdateDebug` 决策快照与桥接协议

`vision/follow` 中的 `Decision` 快照与 `bridge/server.go` 广播的 `Frame` JSON 一一对应：

- **控制指令 (`cmd`)**：`throttle`（油门 `0..25`）、`turn`（转向 `-55..55`）、`pitch`（云台俯仰角 `15..175°`）、`yaw`（水平云台 `10..170°`）。
- **决策诊断 (`decision`)**：`state`（`IDLE`/`TRACK`/`VETO`/`HOLD`/`RETURN`）、`selected_index`、`track_locked`（IoU ≥ 0.20 锁存）、`horiz_err` / `vert_err`、`height_ratio`、`box_dist_mm`、`pitch_dist_mm`（含像素纵向残差角）、`dist_disagree`、`bottom_clipped`（底边 ≥ 96% 画面高）、`top_clipped`（顶边 ≤ 4% 画面高）、`pitch_moved`。
- **检测框与物理参数 (`boxes`, `params`)**：所有检测框原图像素坐标及当前 `cam_height_mm`、`person_height_mm`、`vfov_deg` 等参数。

慢消费者自动丢弃积压旧帧，永不阻塞 `cmd/preview` 的 YOLO 检测主循环。

## 3. 实时桥接联动用法（PC 摄像头 → 3D 仿真）

1. **启动 PC 视觉检测与桥接服务**：

```bash
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -ws :8765
```

2. **连接 Python 版或浏览器版 3D 仿真器**：

```bash
# Python 版 3D 仿真器（标准库 SSE 连接 /events，推荐阅读和二次开发）
python3 vision/sim/sim3d.py --bridge http://127.0.0.1:8765

# 浏览器版 3D 仿真器（访问托管页后点击“连接桥接”即可连接 ws://127.0.0.1:8765/ws）
xdg-open http://127.0.0.1:8765/
```

收到实景帧后，仿真器使用针孔模型与单目估距将 2D 检测框**反投影回 3D 世界坐标**，同步更新三维行人位置、云台俯仰角、3D 视锥与小车差速运动。

## 4. 坐标系、针孔投影与离线仿真场景

仿真器采用右手三维世界坐标系（`+X` 前、`+Y` 左、`+Z` 上，地面 `Z=0`）：

$$\alpha = (\theta_{\text{servo}} - 90^\circ) \cdot \text{PitchSign}, \qquad f_y = \frac{H}{2 \tan(\text{VFOV} / 2)} \approx 807.6\text{ px}\;(\text{VFOV}=33.1^\circ)$$

$$u = \frac{W}{2} - f_y \frac{y_c}{x_c}, \qquad v = \frac{H}{2} - f_y \frac{z_c}{x_c}$$

Python 版（`vision/sim/sim3d.py`）与 HTML 版（`vision/sim/sim3d.html`）均内置相同 6 种模式：

| 模式 | 验证目标 |
|------|----------|
| `circle`（绕圈） | 连续水平跟踪、转向增益与死区稳定性 |
| `zigzag`（折线） | 左右频繁换向与云台俯仰跟随响应 |
| `approach`（逼近） | 油门线性区间、近距半身裁切 `BottomClipped` 跳过否决、350mm 声呐停车 |
| `cross`（双人交叉） | 干扰行人穿插时 IoU ≥ 0.20 目标连续性锁防跳变 |
| `manual`（手动） | 键盘 `W/A/S/D` 或方向键控人，测试出画 `HOLD → LOST` 与云台回中 |
| `live`（实时桥接） | 接收 `cmd/preview -ws :8765` 实时实景检测与控制决策 |
