# 3D 行人跟随闭环仿真器（Python 版 & 浏览器 HTML 版）

本目录提供两套 3D 闭环仿真器：Python 版 `sim_core.py` 已删除手写控制律副本，直接通过 NDJSON 桥接调用 Go 生产控制律 `vision/follow/cmd/simstep`（单一真相源），默认参数与 `vision/follow/params.go` 对齐（`VFOV = 33.1°`、`Pitch = [15°, 175°]`、`PitchMaxDegPerSec = 60°/s`），复现 `firmware/control/link.go` 350mm 超声急停与 `ArcadeMix`，并支持与 Ubuntu PC 实景检测程序 `vision/follow/cmd/preview -ws :8765` 实时联动：

| 文件 | 运行方式 | 特点 |
|------|----------|------|
| `sim3d.py` + `sim_core.py` | `python3 vision/sim/sim3d.py` | **推荐阅读与二次开发**：纯 Python + `matplotlib`/`numpy`，代码清晰，支持 SSE 实时桥接与单元测试 |
| `sim3d.html` | 浏览器直接打开或由 `-ws` 托管 | 零依赖单文件离线运行，支持 WebSocket 实时桥接 |
| `test_sim.py` | `python3 -m unittest discover -s vision/sim` | 仿真控制律、门控、针孔投影与实时桥接反投影单元测试 |

## 1. 启动 Python 版 3D 仿真（推荐）

依赖：`python3`、`numpy`、`matplotlib`（Ubuntu 下 `sudo apt install python3-numpy python3-matplotlib` 或 `pip install numpy matplotlib`）。

```bash
# 默认绕圈场景
python3 vision/sim/sim3d.py

# 指定场景：circle / zigzag / approach / cross / manual
python3 vision/sim/sim3d.py --scenario cross

# 无界面渲染单帧截图（适合 SSH 或自动化回归）
python3 vision/sim/sim3d.py --scenario approach --steps 45 --save-preview /tmp/sim3d.png
```

## 2. 启动实时桥接（PC 摄像头实景 → 3D 仿真器同步联动）

第一步，在终端 1 启动 Ubuntu PC 视觉跟踪调试程序并开启 `-ws :8765` 桥接服务（零外部 Go 依赖，同时提供 `/ws` WebSocket、`/events` SSE 与 `/state` JSON）：

```bash
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -ws :8765
```

第二步，任选以下一种仿真端连接即可实时看到真实摄像头目标在 3D 坐标系中的位置与小车/云台响应：

```bash
# 方式 A：Python 3D 仿真端（通过标准库 SSE 连接 /events，无需额外依赖）
python3 vision/sim/sim3d.py --bridge http://127.0.0.1:8765

# 方式 B：浏览器 3D 仿真端（直接访问桥接托管页，点击顶部“连接桥接”）
xdg-open http://127.0.0.1:8765/
```

## 3. 内置场景与交互

- **5 个离线场景**：`circle`（绕圈）、`zigzag`（折线穿行）、`approach`（逼近测试 350mm 声呐停与底边裁切 `BottomClipped`）、`cross`（双人交叉验证 IoU ≥ 0.20 锁存）、`manual`（键盘 `WASD` / 方向键自由移动行人）+ **`live` 实时桥接模式**。
- **4 种视角**：`3D Persp`、`Top`、`Side`、`Chase`（支持鼠标左键拖拽旋转、滚轮缩放）。
- **故障注入与实时调参**：`Stall 300ms` 模拟镜头卡死停机保护；滑条实时调节 `CamHeightMM`、`PersonHeightMM`、`VFOVDeg`、`MaxThrottle`、`TurnGain`、`PitchStep`、`DisagreeRatio`。
