# `preview` — 纯本地离线视觉跟随调试与 3D 桥接手册

`vision/follow/cmd/preview` 是本仓库 PC 端视觉跟随的**纯本地离线可视化调试入口**，直接复用与树莓派 `edge/agent` 同源的 `vision/capture`、`vision/detect` 与 `vision/follow` 控制律，支持两大运行形态：

1. **纯本地摄像头 / 离线录像预览**（不连小车，零串口/UDP 依赖，调试模型、5/17 关键点、测距、滤波与云台算法）
2. **3D 仿真实时桥接（`-ws :8765`）**（可叠加在摄像头/录像/无窗口模式上，同时暴露 `/ws`、`/events`、`/state` 与 `/` 仿真页）

> **实车部署与远程图传说明**：实车闭环控车（模式 B/C）及 PC 远程拉流、关键点渲染、三态热切与在线调参统一由 **`edge/agent` + Qt 地面站（`host/desktop`）** 承担，详见 [`docs/host-architecture.md`](../../../../docs/host-architecture.md)。  
> 架构与算法原理见 [`docs/vision-design.md`](../../../../docs/vision-design.md)，整车部署与模型下载见 [`docs/person-follow.md`](../../../../docs/person-follow.md)。

---

## 1. 构建前置与依赖说明

### 1.1 为什么必须带 `-tags ort`

`vision/follow/cmd/preview` 目录下全部 2 个 Go 源码文件（`main.go`、`overlay.go`）顶部均声明了 `//go:build ort`。不带 `-tags ort` 编译时 Go 工具链会报错 `build constraints exclude all Go files`。原因如下：

- **GoCV (`gocv.io/x/gocv`)**：负责 OpenCV 采图（摄像头/视频文件）、画面旋转、HUD 叠加渲染与 HighGUI 预览窗口（需要本机安装 OpenCV 开发库与 `pkg-config`，启用 `CGO_ENABLED=1`）。
- **ONNX Runtime (`onnxruntime_go`)**：负责加载 5 种 ONNX 检测器模型并在 CPU 上推理（仓库内置 1.22.0 CPU 动态库，纯 Go 单元测试无需安装 ORT/OpenCV，因此用 `ort` 构建标签隔离）。

### 1.2 编译与运行精确命令

请始终在**仓库根目录**执行（确保相对路径默认模型、动态库与 `sim3d.html` 可直接命中）：

```bash
# 查看全部启动参数与当前平台的默认 -ort 路径
go run -tags ort ./vision/follow/cmd/preview -h

# 直接运行（示例：本机摄像头 0 + 默认 YOLO 模型）
go run -tags ort ./vision/follow/cmd/preview -camera 0

# 编译为独立二进制（推荐反复调试时使用，避免每次 go run 重编 CGo）
CGO_ENABLED=1 go build -tags ort -o /tmp/follow-preview ./vision/follow/cmd/preview
/tmp/follow-preview -camera 0
```

### 1.3 ONNX Runtime 动态库路径自动推导（`-ort`）

> 注意：参数名是 **`-ort`**（不是 `-ort-lib`）。

默认值由 `vision/detect/detect.go` 中的 `detect.DefaultORTLib()` 按当前 `GOOS/GOARCH` 自动推导：

| 平台 (`GOOS/GOARCH`) | `-ort` 默认值（相对仓库根目录） |
|---|---|
| `linux/amd64` | `lib/onnxruntime/libonnxruntime_x64.so.1.22.0` |
| `linux/arm64` | `lib/onnxruntime/libonnxruntime_aarch64.so.1.22.0` |
| `windows/*` | `lib/onnxruntime/onnxruntime.dll` |
| 其他平台（如 macOS） | `""`（空字符串，启动时必须手动传 `-ort <动态库绝对路径>`） |

`detect.EnsureORT` 会调用 `ort.SetSharedLibraryPath(sharedLib)` 初始化 ORT（日志级别设为 `Error` 以屏蔽旧版 ONNX initializer 警告刷屏）。如果不在仓库根目录启动，请显式传入绝对路径，例如：

```bash
/tmp/follow-preview -ort /home/kekys/github/tinygo/lib/onnxruntime/libonnxruntime_x64.so.1.22.0 \
  -model /home/kekys/github/tinygo/vision/models/yunet/face_detection_yunet_2026may.onnx
```

---

## 2. 全量启动参数总表（17 个 Flag，100% 对照源码）

所有参数定义位于 [`main.go`](main.go#L40-L56)。启动时会先校验 `-rotate`、`-detector`、`-track-mode`、`-yaw-sign`、`-pitch-sign` 的合法性（非法值直接以退出码 `2` 报错退出），随后按需启动 `-ws` 桥接服务并加载本地检测器。

### 2.1 摄像头与图像输入

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-camera` | `string` | `"0"` | 未设 `-video` | 摄像头设备号（纯整数字符串如 `"0"`、`"2"`，内部经 `strconv.Atoi` 转为 OpenCV 设备索引）或 GStreamer 管道字符串（如 `libcamerasrc ! ... ! appsink`）。内部走独立采集协程 + 三缓冲 `FrameSlot` 并设 `VideoCaptureBufferSize=1` 以消除驱动帧队延迟；连续 50 次读帧失败将报错退出。 |
| `-video` | `string` | `""` | **优先于 `-camera`** | 离线视频文件路径（如 `walk.mp4`）。走同步逐帧读取并采用视频帧时间戳 `VideoCapturePosMsec` 推进控制律时钟，便于随时暂停与精确复现调参；播放完毕自动退出。 |
| `-rotate` | `int` | `0` | `-camera` 与 `-video` 均生效 | 画面顺时针旋转角度，经 `capture.NormalizeRotateDeg` 归一化到 `{0, 90, 180, 270}`（支持负角如 `-90` → `270`；非 90° 倍数退出码 `2`）。摄像头倒装填 `180`。 |

> **说明（源码未暴露的输入项）**：`preview` 未提供分辨率、帧率或左右镜像 CLI flag；分辨率/帧率由 OpenCV 默认协商，或通过 `-camera` 传入 GStreamer 管道显式指定。

### 2.2 模型与检测器

| Flag | 类型 | 默认值 | 详细含义与踩坑提示 |
|---|---|---|---|
| `-detector` | `string` | `"auto"` | 检测器插件名（不区分大小写）：`auto`（按 ONNX 输入/输出张量签名自动识别）、`yolo`、`ultraface`、`yunet`、`scrfd`、`yolo26pose` 及各插件别名（见下表）。若传入未知名称，退出码 `2` 并列出全部已注册插件。 |
| `-model` | `string` | `"vision/models/yolo/yolov8n-320.onnx"` | ONNX 模型权重路径。仓库不提交 `.onnx` 文件，首次运行前需按 [`docs/person-follow.md`](../../../../docs/person-follow.md) 下载或导出对应权重，否则报文件不存在。 |
| `-ort` | `string` | 平台自动推导（Linux x64 为 `"lib/onnxruntime/libonnxruntime_x64.so.1.22.0"`） | `libonnxruntime` 动态库路径。离开仓库根目录运行时需传绝对路径，否则 ORT 初始化失败。 |

#### 五种检测器插件、别名与控制律预设差异

`preview` 加载检测器后，会根据 `det.Target()`（`TargetPerson` 或 `TargetFace`）调用 `follow.DefaultParamsForTarget(...)`（见 [`vision/follow/params.go`](../../params.go#L94-L179)）自动加载对应物理控制律预设：

| 插件 (`Kind`) | CLI 别名 (`Aliases`) | 目标语义 | 解码预筛阈值 (`DefaultDecodeMinScore`) | 控制律预设 | 关键点能力与附加行为 |
|---|---|---|---|---|---|
| `yolo` | `yolov8`, `yolov8n`, `yolo11`, `yolo11n` | `TargetPerson` | `0.25`（NMS IoU `0.45`） | `DefaultParams` | 无关键点；框高/俯仰双估距 |
| `yolo26pose` | `yolo26-pose`, `yolo26n-pose`, `pose` | `TargetPerson` | `0.45`（原生免 NMS） | `DefaultParams` | **17 点 COCO 骨架**；双肩宽估距（抗半身裁切）+ **单手举过头顶 0.5s 切换 `PAUSED` 暂停/恢复** |
| `ultraface` | `ultra`, `face` | `TargetFace` | `0.45`（NMS IoU `0.30`） | `DefaultFaceParams` | 无关键点；人脸框高估距 |
| `yunet` | `yunet2026`, `yunet-face` | `TargetFace` | `0.60`（NMS IoU `0.30`） | `DefaultFaceParams` | **5 点人脸关键点**；双瞳距估距 |
| `scrfd` | `scrfd500m`, `scrfd-500m`, `buffalo_sc` | `TargetFace` | `0.50`（NMS IoU `0.40`） | `DefaultFaceParams` | **5 点人脸关键点**；强抗逆光/侧脸 + 双瞳距估距 |

**行人预设（`DefaultParams`）vs 人脸预设（`DefaultFaceParams`）核心差异**：

| 控制律参数 | 行人 (`TargetPerson`) | 人脸 (`TargetFace`) | 说明 |
|---|---:|---:|---|
| `MinScore`（控制律采信置信度） | `0.45` | `0.65` | 低于此值在 HUD 中画为灰色过滤框 |
| `MinHeight`（最小有效框高占比） | `0.08` (8%) | `0.04` (4%) | 低于此值视作远景噪点丢弃（灰框） |
| `FarHeight`（满油门框高占比） | `0.18` (18%) | `0.08` (8%) | 框高 `<= FarHeight` 时油门达上限 `MaxThrottle=25` |
| `NearHeight`（停车框高占比） | `0.55` (55%) | `0.28` (28%) | 框高 `>= NearHeight` 时油门归 `0` |
| `PersonHeightMM`（物理参考高度） | `1700 mm` | `220 mm` | 针孔框高估距 `d_box` 用 |
| `TorsoCenterMM`（目标中心离地高度） | `850 mm` | `1550 mm` | 俯仰三角估距 `d_pit` 用 |

### 2.3 跟踪控制律与云台参数

| Flag | 类型 | 默认值 | 详细含义与踩坑提示 |
|---|---|---|---|
| `-track-mode` | `string` | `"chassis"` | 跟踪模式（不区分大小写）：<br>• `chassis`（别名 `""`、`1d`）：`YawEnabled=false, ChassisFollowEnabled=true`，单轴俯仰 + 底盘直追水平误差；<br>• `gimbal`（别名 `pan-tilt`、`pantilt`、`2d`）：`YawEnabled=true, ChassisFollowEnabled=false`，纯二维云台（Yaw+Pitch），底盘油门/转向恒为 `0`；<br>• `cascade`（别名 `follow`、`2d-follow`）：`YawEnabled=true, ChassisFollowEnabled=true`，二维云台快内环 + 底盘追云台偏角慢外环。 |
| `-yaw-sign` | `float64` | `1` | 水平云台方向符号，**仅允许 `1` 或 `-1`**（否则退出码 `2`）。目标右移时若云台向左反追，请改传 `-yaw-sign -1`。 |
| `-pitch-sign` | `float64` | `1` | 俯仰云台方向符号，**仅允许 `1` 或 `-1`**（否则退出码 `2`）。`+1` 表示舵机角增大为低头；若抬头/低头反向，改传 `-pitch-sign -1`。 |
| `-yaw-kp` | `float64` | `-1` | 覆盖水平云台角速度比例增益 `Params.YawGain`（单位 `°/s`）。`< 0` 使用默认值 `65`；传入 `0` 会显式关闭水平 P 项。 |
| `-yaw-kd` | `float64` | `-1` | 覆盖水平云台微分阻尼 `Params.YawKd`（单位 `°`）。`< 0` 使用默认值 `14.0`。 |
| `-pitch-kp` | `float64` | `-1` | 覆盖俯仰云台角速度比例增益 `Params.PitchGain`（单位 `°/s`）。`< 0` 使用默认值 `50`。 |
| `-pitch-kd` | `float64` | `-1` | 覆盖俯仰云台微分阻尼 `Params.PitchKd`（单位 `°`）。`< 0` 使用默认值 `10.0`。 |

#### 未暴露为 CLI Flag 的固定控制律默认参数（位于 [`vision/follow/params.go`](../../params.go)）

若需修改下列参数，需调整 `vision/follow/params.go` 后重新编译：

- **底盘限幅与斜坡**：`MaxThrottle=25`（不发倒车）、`MaxTurn=55`（右为正）、单轴 `TurnGain=70` / `TurnKd=8`；油门加速斜坡 `35/s`、减速斜坡 `120/s`（目标为 `0` 立即急停）。
- **云台限位与速率**：`ForwardPitch=80°`、`MinPitch=15°`、`MaxPitch=175°`、`PitchMaxDegPerSec=60°/s`、`LevelPitch=90°`；`ForwardYaw=90°`、`MinYaw=10°`、`MaxYaw=170°`、`YawMaxDegPerSec=80°/s`。
- **死区与三层滤波**：单轴水平/垂直死区 `Deadzone=0.06`、`VertDeadzone=0.06`；二维云台启用后双轴同步展开至 `GimbalDeadzone=0.08`；施密特滞回比 `DeadzoneHysteresis=0.5`（内门槛为外门槛一半）；One-Euro 框滤波 `MinCutoff=1.2Hz`、`Beta=5.0`、`DCutoff=1.0Hz`。
- **串级外环**：`ChassisYawDeadzoneDeg=8°`、`ChassisYawGain=1.4`、`ChassisYawKd=0.20`、`ChassisTurnOnlyYawDeg=35°`（云台偏角 `>= 35°` 时油门归零，原地转正车头）。
- **单目双估距与 VETO**：`CamHeightMM=200`、`VFOVDeg=33.1°`、`DisagreeRatio=0.40`（偏差超 40% 触发 `VETO` 锁油门为 0）、`MinPitchDeg=5°`。
- **丢目标保持与定时扫描**：`LostAfter=300ms`（保持原速度跨过单帧漏检）、`PitchHold=500ms`（归零后保持云台角再平滑回中）；二维云台居中待机满 `ScanInterval=10s` 执行水平扫描，单侧幅度 `ScanHalfRangeDeg=80°`、速度 `ScanDegPerSec=30°/s`、端点停顿 `ScanDwell=400ms`（`PAUSED` 状态禁止扫描）。

### 2.4 3D 桥接输出

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-ws` | `string` | `""` | 任意本地模式均可叠加（含 `-camera`、`-video`、`-headless`） | 实时 3D 桥接 HTTP/WS 服务监听地址（如 `:8765` 或 `127.0.0.1:8765`），同时提供 `/ws` (WebSocket)、`/events` (SSE)、`/state` (JSON 快照) 与 `/` 托管 3D 仿真页（上限 32 订阅者，慢消费者自动丢旧帧不阻塞推理）。 |
| `-sim-html` | `string` | `"vision/sim/sim3d.html"` | 仅 `-ws` 非空时生效 | `-ws` 根路径 `/` 托管的 3D 仿真 HTML 文件路径。若文件不存在，`/` 会降级返回纯文本端点说明而不报错退出。 |

### 2.5 调试与窗口控制

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-headless` | `bool` | `false` | 任意模式均可使用 | 无窗口模式：不创建 OpenCV 窗口（无 SSH X11 / 无显示器环境必加），每帧向标准输出打印一行决策日志。无窗口模式下键盘快捷键不可用，需用 `Ctrl+C`（`SIGINT`）或 `SIGTERM` 退出。 |
| `-save-dir` | `string` | `"."` | 非 `-headless` 按 `s` 时生效 | 按 `s` 保存当前带 HUD 叠加层截图（PNG）的输出目录，命名为 `follow_preview_001.png` 递增。**目录必须已存在**，`gocv.IMWrite` 不会自动创建目录。 |

### 2.6 启动流程与输入优先级总览

```text
启动 → 校验 -rotate / -detector / -track-mode / -yaw-sign / -pitch-sign
     → 若 -ws 非空：启动 3D 桥接服务
     → 加载本地检测器（-detector / -model / -ort）
     → 图像源选择：
        ├─ -video 非空 ──► 同步逐帧读取离线视频（忽略 -camera）
        └─ -video 为空 ──► 独立采集协程 + 三缓冲 FrameSlot（-camera）
```

---

## 3. 两种典型运行模式手把手教程

### 模式 1：纯本地摄像头 / 离线录像预览（零硬件验证）

适合在 PC 上验证模型权重是否匹配、关键点与骨架是否正确、双估距 `d_box`/`d_pit` 与云台输出是否平滑，完全不碰串口与网络。

```bash
# 1a. YuNet 5 点人脸 + 纯二维云台（观察 5 点关键点、瞳距估距与丢目标 10s 自动扫描）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx \
  -track-mode gimbal

# 1b. YOLO26n-pose 17 点全身 + 二维云台串级（测试举手 0.5s 暂停/恢复与半身双肩估距）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yolo26/yolo26n-pose-320.onnx \
  -track-mode cascade

# 1c. 离线录像复现调参（调整云台 Kp/Kd 并把截图存到 /tmp/snaps）
mkdir -p /tmp/snaps
go run -tags ort ./vision/follow/cmd/preview \
  -video walk_test.mp4 \
  -rotate 180 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -track-mode cascade \
  -yaw-kp 55 -yaw-kd 16 -pitch-kp 45 -pitch-kd 12 \
  -save-dir /tmp/snaps
```

### 模式 2：3D 仿真实时桥接模式（`-ws :8765`）

`-ws` 可与本地摄像头、离线录像及 `-headless` 任意叠加，内置零外部依赖 HTTP/WebSocket 服务（[`vision/follow/bridge/server.go`](../../bridge/server.go)）：

| 端点 | 协议 | 用途 |
|---|---|---|
| `/` | HTTP | 直接托管 `-sim-html` 指定的 `vision/sim/sim3d.html` 浏览器 3D 仿真页 |
| `/ws` | RFC 6455 WebSocket | 供浏览器 `sim3d.html` 实时订阅逐帧 `cmd` / `decision` / `boxes` / `params` |
| `/events` | SSE（2s 保活心跳） | 供 Python `vision/sim/sim3d.py` 实时订阅 |
| `/state` | HTTP JSON | 返回最近一帧完整状态快照（支持 `curl` 调试） |

**联调步骤**：

```bash
# 终端 1：启动 preview 并开启 :8765 桥接（也可换成 -video walk.mp4）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yolo26/yolo26n-pose-320.onnx \
  -track-mode cascade \
  -ws :8765

# 终端 2（方式 A）：启动 Python 3D 闭环仿真器连接 SSE 桥接
python3 vision/sim/sim3d.py --bridge http://127.0.0.1:8765

# 终端 2（方式 B）：浏览器打开托管的 3D 仿真页（自动连同源 /ws）
xdg-open http://127.0.0.1:8765/

# 快速探活查看当前最新一帧 JSON 快照
curl -s http://127.0.0.1:8765/state | python3 -m json.tool
```

> **需要实车闭环控车或远程看树莓派实况？**  
> 树莓派侧启动 `edge/agent -port /dev/serial0 -listen :9000 -vision-mode detect|track -model ...`，PC 侧启动 Qt 地面站 `python3 host/desktop/main.py --port udp://<树莓派IP>:9000`（原生支持 5 点人脸 / 17 点人体骨架叠加、三态热切与在线调参），详见 [`docs/host-architecture.md`](../../../../docs/host-architecture.md)。

---

## 4. 窗口交互快捷键与 HUD 画面图例

### 4.1 预览窗口键盘快捷键（对照 [`main.go`](main.go#L285-L309)）

> 快捷键仅在非 `-headless` 的 OpenCV 窗口获得焦点时生效，大小写字母均支持：

| 按键 | 行为 |
|---|---|
| `q` / `Q` / `ESC` | 退出程序 |
| `Space` / `p` / `P` | 暂停 / 继续画面刷新与推理 |
| `r` / `R` | 重建本地 `Tracker`，清空滤波与锁存，云台回中（`Pitch=80°`, `Yaw=90°`） |
| `s` / `S` | 保存当前叠加帧为 `<save-dir>/follow_preview_001.png`（顺序递增） |

> 不支持窗口内键盘调参或热切 `track-mode`；实车在线调 `Kp/Kd` 与 `stream`/`detect`/`track` 三态热切请使用 Qt 地面站 `host/desktop/dashboard_qt.py`。

### 4.2 画面几何框、关键点与连线图例（对照 [`overlay.go`](overlay.go)）

| 视觉元素 | 颜色 / 线型 | 含义 |
|---|---|---|
| **中心十字线** | 白青细线 + 中心实心点 | 图像几何中心 `(W/2, H/2)`，控制律零误差基准点 |
| **中心矩形框** | 淡黄细框（1px） | 有效水平/垂直死区边界（`EffectiveDeadzone()`：单轴 `±6%`，二维云台展开至 `±8%`）；目标中心落入死区内不再驱动转向/云台 |
| **深灰细框（1px）** | 深灰 + `#idx score h=xx%` | 被控制律过滤的候选框（置信度 `< MinScore` 或框高 `< MinHeight`） |
| **浅青细框（1px，独立）** | 浅青 + `#idx score h=xx%` | 通过门槛但未被选中的合格候选框 |
| **浅青细框（1px，与粗框套叠）** | 浅青（无单独文字） | 选中目标的**原始未滤波检测框 `RawSelected`**，用于与外层粗框直观对比 One-Euro 滤波平滑效果 |
| **亮绿粗框（3px）** | 亮绿 + `[TARGET]` | 经 One-Euro 滤波后实际参与控制律的选中目标框（首次捕获或无 IoU 锁） |
| **金色粗框（3px）** | 金色 + `[LOCKED]` | 经恒速预测 + IoU 连续性锁定的稳定目标框（防多人交叉切目标；注：内部恒速预测框仅用于匹配，画面不单独绘制预测矩形） |
| **天蓝粗框（3px）** | 天蓝 + `[PAUSED]` | `yolo26pose` 举手 0.5s 触发的底盘暂停状态（底盘归零，云台继续追人） |
| **亮红粗框（3px）** | 亮红 + `[VETO]` | 单目双估距互验否决（`d_box` 与 `d_pit` 偏差 `> 40%`，强制油门归零防误冲） |
| **误差向量线** | 品红粗线（2px） | 从画面中心指向滤波后目标中心 `(tx, ty)` 的偏差连线；目标中心带彩色实心点 + 白青外环 |
| **5 点人脸关键点** | 青（右/左眼）、亮黄（鼻尖）、橘红（右/左嘴角） | `yunet` / `scrfd` 输出（仅置信度 `>= 1e-6` 且有限值绘制；选中目标点径 3px，其余 2px） |
| **17 点 COCO 人体骨架** | 天蓝连线（16 条）+ 金色关节点 | `yolo26pose` 输出（仅关键点置信度 `>= 0.30` 绘制；选中目标线宽 2px/点径 3px） |

> 选中框顶部标签格式：`[TAG] <置信度> h=<框高占比%> dx=<归一化水平误差> dy=<归一化垂直误差>`（右/下为正，范围 `[-1, 1]`）。

### 4.3 顶部状态栏与状态字含义

顶部黑色半透明栏共两行：

```text
STATE:TRACK  [cascade] | THR:+18%  TRN:+12  PIT: 84  YAW: 96 | FPS:28.4  INF:14.2ms
DET:yolo26pose  BOXES:2  d_box:1.85m  d_pit:1.79m  clip:false  dis:false  [Q]Quit [P]Pause [R]Reset [S]Snap
```

- **全部 7 种控制律状态字**：

  | 状态字 | 顶栏颜色 | 触发条件与物理含义 |
  |---|---|---|
  | `TRACK` | 亮绿 | 正常锁住目标，按 `chassis` / `gimbal` / `cascade` 输出控制 |
  | `PAUSED` | 天蓝 | `yolo26pose` 单手举过头顶满 `0.5s` 切换进入：底盘油门与转向强制归 `0`、禁止自动扫描，云台继续追踪；再举手 `0.5s` 恢复 `TRACK` |
  | `VETO` | 亮红 | 满足“底盘未转、云台静止归零且偏角 `<10°`、目标上下沿未裁切”时，针孔估距 `d_box` 与俯仰估距 `d_pit` 相对偏差 `> 40%`，强制油门归 `0` |
  | `HOLD` | 金色 | 丢失目标后的短期保持：`0 ~ 300ms`（`LostAfter`）保持原速度跨过单帧漏检；`300 ~ 800ms`（`LostAfter + PitchHold`）油门/转向归零，云台保持最后角度 |
  | `RETURN` | 金色 | 丢失目标超过 `800ms`，云台从当前角平滑回中至 `ForwardPitch=80°`、`ForwardYaw=90°` |
  | `SCAN` | 天蓝 | 二维云台模式且未 `PAUSED`，居中待机满 `10s` 后触发水平巡检（优先往目标消失侧扫至 `±80°` 限位 → 停顿 `400ms` → 扫对侧 → 停顿 `400ms` → 回中），发现目标立即切回 `TRACK` |
  | `IDLE` | 浅青 | 开机尚未见过目标，或回中/扫描结束后静置待机 |

- **数值指标说明**：
  - `THR` / `TRN`：目标油门（`0..25`）与转向（`-55..+55`，右为正）；
  - `PIT` / `YAW`：目标俯仰角（`15..175°`）与水平角（`10..170°`）；
  - `FPS` / `INF`：指数平滑（0.85/0.15）端到端帧率与单帧 ONNX 推理耗时（ms）；
  - `d_box` / `d_pit`：针孔框高/关键点估距（m）与俯仰三角估距（m），不可用时显示 `--`；
  - `clip` / `dis`：目标框是否触及画面底沿（`BottomClipped`，触发抗半身裁切逻辑）以及双估距是否超差（`DistDisagree`）。

### 4.4 底部实时仪表条

- **左侧 `THR` 条（绿色）**：单向油门占比条，满格对应 `Params.MaxThrottle`（默认 `25`）。
- **中部 `TURN` 条（金色）**：双向转向条，中间白青竖线为 `0`，向左延伸为左转（负值），向右延伸为右转（正值），满格对应 `±Params.MaxTurn`（默认 `±55`）。
- **右侧角标尺 `P:<Pitch> Y:<Yaw>(<+YawOffsetDeg>)`**：显示当前俯仰角、水平角以及相对正前方 `ForwardYaw=90°` 的有符号偏角（串级外环驱动底盘转正的输入量）。

---

## 5. 常见报错与排障速查表

| 现象 / 报错信息 | 常见根因 | 排查与解决方法 |
|---|---|---|
| `build constraints exclude all Go files` | 编译/运行漏加 `-tags ort` | 使用 `go run -tags ort ./vision/follow/cmd/preview ...` |
| `missing libonnxruntime.so path` 或 `Error loading ONNX shared library` | 不在仓库根目录运行导致相对 `-ort` 找不到；或在 macOS 等默认返回空路径的平台未指定 `-ort` | 回到仓库根目录执行，或显式传 `-ort <libonnxruntime 绝对路径>` |
| `auto-detect model failed (...)` 或 `unsupported detector` | 模型文件损坏、导出参数不匹配（如 YOLO26-pose 导出时误开 `nms=True` 或未设 `opset=12`），或 `-detector` 拼错 | 核对报错中各插件打印的张量形状拒绝原因；按 [`docs/person-follow.md`](../../../../docs/person-follow.md) 重新下载/导出权重，或先用 `-detector auto` |
| `preview: camera error: ... read failed 50 consecutive times` 或打不开摄像头 | `/dev/video0` 被其他进程占用、无 `video` 组权限、设备号不是 `0`，或树莓派 Bookworm 下 CSI 摄像头未走 libcamera | 运行 `v4l2-ctl --list-devices` 确认设备号（试 `-camera 1` / `-camera 2`）；确保用户在 `video` 组；树莓派 CSI 摄像头加 `libcamerify` 前缀或传 `libcamerasrc` GStreamer 管道 |
| 画面上下颠倒或云台输出方向与预期相反 | 摄像头倒装未加 `-rotate 180`；或舵机安装极性与默认 `+1` 相反（注意固件 `board.PCB` 默认 `YAW_INVERT=true`） | 画面倒置加 `-rotate 180`；用 `-track-mode gimbal` 核对目标右移/下移时的 `Yaw`/`Pitch` 变化方向，必要时传 `-yaw-sign -1` 或 `-pitch-sign -1` |
| 画面卡顿或推理耗时偏高 | 模型在当前 CPU 上过重（如未量化 YOLOv8n-640）或窗口渲染占用较高 | 追脸优先用 `yunet`（230KB）或 `scrfd`，追全身用 `yolo26n-pose-320` 或 INT8 量化 `yolov8n-320-int8.onnx`；无显示器或测纯吞吐时加 `-headless` |
| 按 `s` 保存截图没有任何输出 | `-save-dir` 指定的目录不存在，导致 `gocv.IMWrite` 失败 | 先 `mkdir -p <save-dir>`，待窗口出现有效画面后再按 `s` |
