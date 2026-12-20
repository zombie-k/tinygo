# `preview` — 视觉跟随可视化调试、串口直连、UDP 远程联调与 3D 桥接完整手册

`vision/follow/cmd/preview` 是本仓库 PC 端视觉跟随的**唯一权威可视化调试入口**，直接复用与树莓派 `edge/agent` 同源的 `vision/capture`、`vision/detect` 与 `vision/follow` 控制律，支持四大运行形态：

1. **纯本地摄像头 / 离线录像预览**（不连小车，调试模型、关键点、测距、滤波与云台算法）
2. **串口直连小车（`-port /dev/ttyUSB0`）**（PC/树莓派直连 STM32 `akeman`/`arcade` 固件实时闭环驱动；亦支持 `-port udp://<pi>:9000` 走 PC 算力 + 树莓派中继）
3. **UDP 远程拉流联调（`-udp udp://<pi-ip>:9000`）**（零本地相机与模型，直接订阅树莓派 `edge/agent` 的同步 `Meta + JPEG` 流、同款 HUD 渲染并远程切换控制权/复位）
4. **3D 仿真实时桥接（`-ws :8765`）**（可叠加在本地或 `-udp` 任一模式上，同时暴露 `/ws`、`/events`、`/state` 与 `/` 仿真页）

> 架构与算法原理见 [`docs/vision-design.md`](../../../../docs/vision-design.md)，整车部署与模型下载见 [`docs/person-follow.md`](../../../../docs/person-follow.md)，树莓派中枢与多端架构见 [`docs/host-architecture.md`](../../../../docs/host-architecture.md)。

---

## 1. 构建前置与依赖说明

### 1.1 为什么必须带 `-tags ort`

`vision/follow/cmd/preview` 目录下全部 4 个 Go 源码文件（`main.go`、`serial.go`、`udp_remote.go`、`overlay.go`）顶部均声明了 `//go:build ort`。不带 `-tags ort` 编译时 Go 工具链会报错 `build constraints exclude all Go files`。原因如下：

- **GoCV (`gocv.io/x/gocv`)**：负责 OpenCV 采图（摄像头/视频文件）、画面旋转、JPEG 解码、HUD 叠加渲染与 HighGUI 预览窗口（需要本机安装 OpenCV 开发库与 `pkg-config`，启用 `CGO_ENABLED=1`）。
- **ONNX Runtime (`onnxruntime_go`)**：负责加载 5 种 ONNX 检测器模型并在 CPU 上推理（仓库内置 1.22.0 CPU 动态库，纯 Go 单元测试无需安装 ORT/OpenCV，因此用 `ort` 构建标签隔离）。

> 即使在 `-udp` 远程拉流模式下不加载 ONNX 模型，仍需要 GoCV 解码 JPEG 与渲染窗口，因此同样必须带 `-tags ort` 运行。

### 1.2 编译与运行精确命令

请始终在**仓库根目录**执行（确保相对路径默认模型、动态库与 `sim3d.html` 可直接命中）：

```bash
# 查看全部启动参数与当前平台的默认 -ort 路径
go run -tags ort ./vision/follow/cmd/preview -h

# 直接运行（示例：本机摄像头 0 + 默认 YOLO 模型）
go run -tags ort ./vision/follow/cmd/preview -camera 0

# 编译为独立二进制（推荐反复联调时使用，避免每次 go run 重编 CGo）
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
| 其他平台（如 macOS） | `""`（空字符串，启动本地检测时必须手动传 `-ort <动态库绝对路径>`） |

`detect.EnsureORT` 会调用 `ort.SetSharedLibraryPath(sharedLib)` 初始化 ORT（日志级别设为 `Error` 以屏蔽旧版 ONNX initializer 警告刷屏）。如果不在仓库根目录启动，请显式传入绝对路径，例如：

```bash
/tmp/follow-preview -ort /home/kekys/github/tinygo/lib/onnxruntime/libonnxruntime_x64.so.1.22.0 \
  -model /home/kekys/github/tinygo/vision/models/yunet/face_detection_yunet_2026may.onnx
```

---

## 2. 全量启动参数总表（20 个 Flag，100% 对照源码）

所有参数定义位于 [`main.go`](main.go#L41-L61)。**重要前置行为**：`main.go` 会在进入 `-udp` 分支**之前**校验 `-rotate`、`-detector`、`-track-mode`、`-yaw-sign`、`-pitch-sign` 的合法性（非法值直接以退出码 `2` 报错退出），并先启动 `-ws` 桥接服务。

### 2.1 摄像头与图像输入

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-camera` | `string` | `"0"` | 未设 `-udp` 且未设 `-video` | 摄像头设备号（纯整数字符串如 `"0"`、`"2"`，内部经 `strconv.Atoi` 转为 OpenCV 设备索引）或 GStreamer 管道字符串（如 `libcamerasrc ! ... ! appsink`）。内部走独立采集协程 + 三缓冲 `FrameSlot` 并设 `VideoCaptureBufferSize=1` 以消除驱动帧队延迟；连续 50 次读帧失败将报错退出。 |
| `-video` | `string` | `""` | 未设 `-udp`；**优先于 `-camera`** | 离线视频文件路径（如 `walk.mp4`）。走同步逐帧读取并采用视频帧时间戳 `VideoCapturePosMsec` 推进控制律时钟，便于随时暂停与精确复现调参；播放完毕自动退出。 |
| `-rotate` | `int` | `0` | 本地 `-camera` 与 `-video` 均生效；`-udp` 下忽略（仍校验合法性） | 画面顺时针旋转角度，经 `capture.NormalizeRotateDeg` 归一化到 `{0, 90, 180, 270}`（支持负角如 `-90` → `270`；非 90° 倍数退出码 `2`）。摄像头倒装填 `180`。 |

> **说明（源码未暴露的输入项）**：`preview` 未提供分辨率、帧率或左右镜像 CLI flag；分辨率/帧率由 OpenCV 默认协商，或通过 `-camera` 传入 GStreamer 管道显式指定。

### 2.2 模型与检测器

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-detector` | `string` | `"auto"` | 未设 `-udp`（`-udp` 下仅校验合法性） | 检测器插件名（不区分大小写）：`auto`（按 ONNX 输入/输出张量签名自动识别）、`yolo`、`ultraface`、`yunet`、`scrfd`、`yolo26pose` 及各插件别名（见下表）。若传入未知名称，退出码 `2` 并列出全部已注册插件。 |
| `-model` | `string` | `"vision/models/yolo/yolov8n-320.onnx"` | 未设 `-udp` | ONNX 模型权重路径。仓库不提交 `.onnx` 文件，首次运行前需按 [`docs/person-follow.md`](../../../../docs/person-follow.md) 下载或导出对应权重，否则报文件不存在。 |
| `-ort` | `string` | 平台自动推导（Linux x64 为 `"lib/onnxruntime/libonnxruntime_x64.so.1.22.0"`） | 未设 `-udp` | `libonnxruntime` 动态库路径。离开仓库根目录运行时需传绝对路径，否则 ORT 初始化失败。 |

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

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-track-mode` | `string` | `"chassis"` | 未设 `-udp`（`-udp` 下仅校验合法性） | 跟踪模式（不区分大小写）：<br>• `chassis`（别名 `""`、`1d`）：`YawEnabled=false, ChassisFollowEnabled=true`，单轴俯仰 + 底盘直追水平误差；<br>• `gimbal`（别名 `pan-tilt`、`pantilt`、`2d`）：`YawEnabled=true, ChassisFollowEnabled=false`，纯二维云台（Yaw+Pitch），底盘油门/转向恒为 `0`；<br>• `cascade`（别名 `follow`、`2d-follow`）：`YawEnabled=true, ChassisFollowEnabled=true`，二维云台快内环 + 底盘追云台偏角慢外环。 |
| `-yaw-sign` | `float64` | `1` | 未设 `-udp`（`-udp` 下仅校验合法性） | 水平云台方向符号，**仅允许 `1` 或 `-1`**（否则退出码 `2`）。目标右移时若云台向左反追，请改传 `-yaw-sign -1`。 |
| `-pitch-sign` | `float64` | `1` | 未设 `-udp`（`-udp` 下仅校验合法性） | 俯仰云台方向符号，**仅允许 `1` 或 `-1`**（否则退出码 `2`）。`+1` 表示舵机角增大为低头；若抬头/低头反向，改传 `-pitch-sign -1`。 |
| `-yaw-kp` | `float64` | `-1` | 未设 `-udp`；值 `>= 0` 时覆盖 | 覆盖水平云台角速度比例增益 `Params.YawGain`（单位 `°/s`）。`< 0` 使用默认值 `65`；传入 `0` 会显式关闭水平 P 项。 |
| `-yaw-kd` | `float64` | `-1` | 未设 `-udp`；值 `>= 0` 时覆盖 | 覆盖水平云台微分阻尼 `Params.YawKd`（单位 `°`）。`< 0` 使用默认值 `14.0`。 |
| `-pitch-kp` | `float64` | `-1` | 未设 `-udp`；值 `>= 0` 时覆盖 | 覆盖俯仰云台角速度比例增益 `Params.PitchGain`（单位 `°/s`）。`< 0` 使用默认值 `50`。 |
| `-pitch-kd` | `float64` | `-1` | 未设 `-udp`；值 `>= 0` 时覆盖 | 覆盖俯仰云台微分阻尼 `Params.PitchKd`（单位 `°`）。`< 0` 使用默认值 `10.0`。 |

#### 未暴露为 CLI Flag 的固定控制律默认参数（位于 [`vision/follow/params.go`](../../params.go)）

若需修改下列参数，需调整 `vision/follow/params.go` 后重新编译：

- **底盘限幅与斜坡**：`MaxThrottle=25`（不发倒车）、`MaxTurn=55`（右为正）、单轴 `TurnGain=70` / `TurnKd=8`；油门加速斜坡 `35/s`、减速斜坡 `120/s`（目标为 `0` 立即急停）。
- **云台限位与速率**：`ForwardPitch=80°`、`MinPitch=15°`、`MaxPitch=175°`、`PitchMaxDegPerSec=60°/s`、`LevelPitch=90°`；`ForwardYaw=90°`、`MinYaw=10°`、`MaxYaw=170°`、`YawMaxDegPerSec=80°/s`。
- **死区与三层滤波**：单轴水平/垂直死区 `Deadzone=0.06`、`VertDeadzone=0.06`；二维云台启用后双轴同步展开至 `GimbalDeadzone=0.08`；施密特滞回比 `DeadzoneHysteresis=0.5`（内门槛为外门槛一半）；One-Euro 框滤波 `MinCutoff=1.2Hz`、`Beta=5.0`、`DCutoff=1.0Hz`。
- **串级外环**：`ChassisYawDeadzoneDeg=8°`、`ChassisYawGain=1.4`、`ChassisYawKd=0.20`、`ChassisTurnOnlyYawDeg=35°`（云台偏角 `>= 35°` 时油门归零，原地转正车头）。
- **单目双估距与 VETO**：`CamHeightMM=200`、`VFOVDeg=33.1°`、`DisagreeRatio=0.40`（偏差超 40% 触发 `VETO` 锁油门为 0）、`MinPitchDeg=5°`。
- **丢目标保持与定时扫描**：`LostAfter=300ms`（保持原速度跨过单帧漏检）、`PitchHold=500ms`（归零后保持云台角再平滑回中）；二维云台居中待机满 `ScanInterval=10s` 执行水平扫描，单侧幅度 `ScanHalfRangeDeg=80°`、速度 `ScanDegPerSec=30°/s`、端点停顿 `ScanDwell=400ms`（`PAUSED` 状态禁止扫描）。

### 2.4 通信与输出模式

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-port` | `string` | `""` | 未设 `-udp` | 可选 STM32 串口设备（如 `/dev/ttyUSB0`、`/dev/serial0`）或 UDP 中继端点（`udp://<pi-ip>:9000`）。留空则纯预览不发控制。**注意**：若同时传入 `-udp` 与 `-port`，`-udp` 优先直接进入远程拉流模式，`-port` 被完全忽略。 |
| `-baud` | `int` | `115200` | 仅 `-port` 为本地串口时生效 | STM32 串口波特率（固件统一为 `115200` 8N1）。当 `-port` 为 `udp://...` 或使用 `-udp` 时该值被忽略。 |
| `-udp` | `string` | `""` | **最高模式优先级**（需为 `udp://host:port` 格式） | 远程拉流模式：不打开本机摄像头、不加载模型与 ORT，直接订阅树莓派 `edge/agent` 推送的同步 `Meta + JPEG` 并以同款 HUD 渲染。若地址不带 `udp://` 前缀会报 `-udp requires udp://host:port` 退出。 |
| `-ws` | `string` | `""` | **任意模式均可叠加**（含本地、`-port`、`-udp`、`-headless`） | 实时 3D 桥接 HTTP/WS 服务监听地址（如 `:8765` 或 `127.0.0.1:8765`），同时提供 `/ws` (WebSocket)、`/events` (SSE)、`/state` (JSON 快照) 与 `/` 托管 3D 仿真页（上限 32 订阅者，慢消费者自动丢旧帧不阻塞推理）。 |
| `-sim-html` | `string` | `"vision/sim/sim3d.html"` | 仅 `-ws` 非空时生效 | `-ws` 根路径 `/` 托管的 3D 仿真 HTML 文件路径。若文件不存在，`/` 会降级返回纯文本端点说明而不报错退出。 |

### 2.5 调试与窗口控制

| Flag | 类型 | 默认值 | 生效条件 | 详细含义与踩坑提示 |
|---|---|---|---|---|
| `-headless` | `bool` | `false` | 任意模式均可使用 | 无窗口模式：不创建 OpenCV 窗口（无 SSH X11 / 无显示器环境必加），每帧向标准输出打印一行决策日志。注意：无窗口模式下键盘快捷键不可用，需用 `Ctrl+C`（`SIGINT`）或 `SIGTERM` 退出。 |
| `-save-dir` | `string` | `"."` | 非 `-headless` 按 `s` 时生效 | 按 `s` 保存当前带 HUD 叠加层截图（PNG）的输出目录。本地预览命名为 `follow_preview_001.png` 递增，`-udp` 模式命名为 `follow_remote_001.png` 递增。**目录必须已存在**，`gocv.IMWrite` 不会自动创建目录。 |

### 2.6 模式优先级与互斥关系总览

```text
启动 → 校验 -rotate / -detector / -track-mode / -yaw-sign / -pitch-sign
     → 若 -ws 非空：启动 3D 桥接服务
     → 分流判断：
        ├─ -udp 非空 ──► [模式 3：UDP 远程拉流]（忽略 -camera/-video/-model/-ort/-port/-baud 及本地控制参数）
        └─ -udp 为空 ──► 加载本地检测器（-detector / -model / -ort）
                         ├─ 图像源：-video 非空 ──► 同步读视频（忽略 -camera）
                         │          -video 为空 ──► 三缓冲采图（-camera）
                         └─ 控制输出：-port 为空 ──► [模式 1：纯本地预览]
                                      -port 非空 ──► [模式 2：直连 STM32 或经 UDP 中继发控车帧]
```

---

## 3. 四种典型运行模式手把手教程

### 模式 1：纯本地摄像头 / 离线录像预览（零硬件验证）

适合在 PC 上验证模型权重是否匹配、关键点与骨架是否正确、双估距 `d_box`/`d_pit` 与云台输出是否平滑，完全不碰串口。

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

### 模式 2：串口直连小车（`-port /dev/ttyUSB0`）

将 PC（或接了显示器的树莓派）通过 USB-TTL 或板载 UART 直连已刷入 `firmware/app/arcade` 或 `firmware/app/akeman` 的 STM32。

> **实车首次测试务必架空驱动轮**，准备好 PS2 手柄（按 `SELECT` 可硬件级急停抢回控制权）。

```bash
# 先用纯二维云台（底盘不转）核对 Yaw/Pitch 方向；若反向则加 -yaw-sign -1 或 -pitch-sign -1
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx \
  -track-mode gimbal \
  -port /dev/ttyUSB0 -baud 115200

# 方向确认无误后切入串级跟随（云台快内环 + 底盘慢外环）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yolo26/yolo26n-pose-320.onnx \
  -track-mode cascade \
  -port /dev/ttyUSB0 -baud 115200
```

**串口直连内部运行机制（对照 [`serial.go`](serial.go)）**：

1. **Offboard 握手（`enterOffboard`）**：按序发送 3 帧同步 `Request`（每帧 500ms 超时，要求返回 `RESULT_OK`）：`SetMode(MODE_OFFBOARD)` → `Arm(true)` → `Drive(0, 0)`，随后发送 `TelemetryEnable(true)` 开启 10Hz 遥测回传并清空缓存队列。
2. **稳态发包节拍（10ms Tick + `follow.LinkSched`）**：
   - **驾驶帧 `CMD_CHASSIS_DRIVE`**：每 **100ms** 必发一次（远小于固件 500ms Offboard 看门狗超时），油门或转向变化时立刻发送；
   - **云台帧 `CMD_STEERING_GIMBAL`**：角度变化时发送。**单轴与双轴差异**：无论 `chassis`（单轴）还是 `gimbal`/`cascade`（双轴），源码**统一走双轴 `CMD_STEERING_GIMBAL` 帧**；单轴模式下自动固定 `yaw = 90°` 居中下发，避免在 `akeman` 固件上误触 PCA9685 `ch0` 前轮转向，也避免在 `arcade` 固件上报不支持错误；
   - **探活帧 `CMD_SYSTEM_PING`**：每 **200ms** 发送一次（不续命 500ms 驾驶看门狗）。
3. **失帧与遥测看门狗**：
   - 实时摄像头超过 **300ms** 无新帧时，主循环每 **100ms** 喂空检测结果触发目标丢失停车回中；
   - 启动 **400ms** 宽限期后，若收到遥测显示 STM32 离开 Offboard / 解除武装 / `FAILSAFE` 置位，或收到首帧遥测后连续静默超过 **1500ms**，立即停机并退出；
   - 超声测距变化 `>= 50mm` 或 `< 400mm` 时在终端打印 `sonar <距离>mm`。
4. **退出安全停车（`sendOffboardStop`）**：按 `q`/`ESC`、`Ctrl+C` 或发生链路异常时，以 15ms 间隔依次发送 `OffboardStopFrames` 四帧：`Drive(0, 0)` → `System.Stop` → `Arm(false)` → `Mode(MODE_RC)`。

> **衍生用法：PC 算力 + 树莓派纯中继（`-port udp://<pi-ip>:9000`）**  
> `-port` 同样接受 `udp://<pi-ip>:9000`（经 `pkg/transport.Open` 走 `ChanProtoTx` 隧道）。此时**摄像头和模型跑在 PC 上**，树莓派仅需无 `-vision` 启动纯中继 `go run ./edge/agent -port /dev/serial0 -listen :9000` 把控制帧透传给 STM32。**切勿将其与下文的 `-udp` 远程拉流模式混淆**。

---

### 模式 3：UDP 远程拉流模式（重点：PC 远程看树莓派实况与联调）

在实车部署时，摄像头接在树莓派上，推理和控制律全部在树莓派 `edge/agent` 内闭环运行。PC 通过 `-udp udp://<树莓派IP>:9000` 零负载接入：既能看到与本地预览一致的决策 HUD，又能一键在 `vision` / `pc` 间切换控制权或复位跟踪器。

#### 3.1 数据流向与多端架构

```text
  [树莓派摄像头]
        │  BGR (FrameSlot 三缓冲)
        ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 树莓派 edge/agent（独占 STM32 串口 -port /dev/serial0，监听 UDP :9000）│
  │                                                                     │
  │  visionPlugin (ort) ──► visionCmdSlot ──► Hub.visionDriveLoop ──────┼──► UART 115200 ──► [STM32 akeman/arcade]
  │         │                                   ▲            │          │       (仅 OwnerVision 时下发控制帧)
  │         │ Meta + JPEG                       │ 仲裁/三态   │ 遥测回传  │
  │         ▼                                   │            ▼          │
  │     Hub.mediaTxLoop ══ ChanMediaFrame ══════╪══► UDP :9000 ◄────────┼──◄── ChanAgentCmd (subscribe/set_owner/reset)
  │     Hub.serialRxLoop ═ ChanProtoRx ═════════╪══► (多订阅广播，≤32)   │      ChanProtoTx  (手操/急停/读传感器)
  └─────────────────────────────────────────────┼───────────────────────┘
                                                │ Wi-Fi / 以太网 UDP
                    ┌───────────────────────────┴───────────────────────────┐
                    ▼                                                       ▼
   [PC: preview -udp udp://<pi>:9000]                        [PC: Qt 地面站 host/desktop]
   • 发 subscribe(want_video=true) + 1s 心跳                  • 发 subscribe / set_vision(三态热切) / 调参
   • 收 ChanMediaFrame → 本地叠加 HUD / 转发 -ws 3D 桥接       • 收遥测 + 视频 + AgentRsp
   • 按 Space 发 set_owner / 按 r 发 reset_tracker            • 急停(STOP) 无条件最高优先级抢占控制权
```

- **谁连谁**：树莓派 `edge/agent` 是 UDP 服务端（默认 `-listen :9000`）；PC `preview -udp` 是客户端，主动向 `<pi-ip>:9000` 发送订阅心跳。
- **视频流从哪来**：树莓派 `edge/agent` 仅在至少有一个订阅者声明 `want_video=true` 时才执行 JPEG 编码（默认质量 70）并按 `MTU=1200B` 分片经 `ChanMediaFrame` 广播（每 8 片锁外让步 `250µs`，不阻塞遥测与急停）。无 PC 观看时树莓派零 JPEG 编码、零 UDP 发包。
- **控制帧发往哪**：
  - `preview -udp` **不向 STM32 发驾驶/云台帧**（`ChanProtoTx` 零写入）；小车的控制帧由树莓派 `edge/agent` 本地 `visionDriveLoop` 直接经串口发给 STM32。
  - `preview -udp` 仅通过 `ChanAgentCmd` 向树莓派发送控制面信令：`subscribe`（建链与 1s 保活）、`unsubscribe`（退出）、`reset_tracker`（按 `r`）、`set_owner`（按 `Space`）。
- **能否与 Qt 地面站（`host/desktop/dashboard_qt.py`）同时开？**
  - **完全可以同时开！** 树莓派 `Hub.subs` 按对端 `IP:Port` 隔离（上限 `maxUDPPeers = 32`），分片重组器也按对端独立隔离，所有订阅者同时收到 `ChanMediaFrame`、`ChanProtoRx` 与 `ChanAgentRsp`。
  - 推荐组合：用 **Qt 地面站** 切换 `stream`/`detect`/`track` 三态、在线微调 `Kp/Kd`、查看电池/遥测与急停，同时开 **`preview -udp`** 看大窗完整叠加 HUD 或联动 `-ws :8765` 3D 仿真。注意不要两头同时反复切控制权，以最后到达树莓派的指令为准。

#### 3.2 树莓派侧 `edge/agent` 精确启动命令

树莓派侧必须用 `-tags ort` 编译/运行（否则传入 `-vision-mode` 会直接报错退出），且 `-port` 必须是本地串口设备（`/dev/serial0` 或 `/dev/ttyUSB0`）：

```bash
# 场景 A：仅检测不控车（推荐默认联调起手式！保持 OwnerPC，对 STM32 零发包）
# 连接 preview -udp 后立即可见检测框；在 preview 窗口按 Space 即可热切进 TRACK 开追
go run -tags ort ./edge/agent \
  -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode detect \
  -camera 0 -rotate 180 \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx \
  -track-mode gimbal

# 场景 B：无模型纯图传（看摄像头视野、标定画面旋转与 A4 纸 VFOV，绝不控车）
# -vision-mode stream 下传 -model ""（或默认模型不存在且未显式传 -model）即纯图传 has_detector=false
go run -tags ort ./edge/agent \
  -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode stream -model "" \
  -camera 0 -rotate 180

# 场景 C：开机直接视觉闭环控车（模式 B：边控车边允许 PC 随时接入观看/接管）
# 注：旧开关 -vision 等价于 -vision-mode track
go run -tags ort ./edge/agent \
  -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode track \
  -camera 0 -rotate 180 \
  -model vision/models/yolo26/yolo26n-pose-320.onnx \
  -track-mode cascade

# 场景 D：纯中继（无视觉，不需 -tags ort）——注意：此模式下无视频流，preview -udp 看不到画面！
# 仅配合 Qt 手操或 preview -port udp://<pi>:9000 使用
go run ./edge/agent -port /dev/serial0 -baud 115200 -listen :9000
```

> **提示**：树莓派 `edge/agent` 的 `-detector` 帮助文案虽然只写了 `auto / yolo / ultraface`，但 `edge/agent/vision_ort.go` 已 blank-import 全部 5 种插件（`yolo`、`ultraface`、`yunet`、`scrfd`、`yolo26pose`），默认 `-detector auto` 可自动识别全部 5 种模型。

#### 3.3 PC 侧 `preview` 精确 UDP 启动命令

假设树莓派局域网 IP 为 `192.168.1.50`：

```bash
# 1. 标准远程可视化窗口（零本地相机与模型开销）
go run -tags ort ./vision/follow/cmd/preview \
  -udp udp://192.168.1.50:9000

# 2. 远程拉流 + 指定截图保存目录 + 同步推送到本机 3D 仿真桥接
mkdir -p /tmp/remote-snaps
go run -tags ort ./vision/follow/cmd/preview \
  -udp udp://192.168.1.50:9000 \
  -save-dir /tmp/remote-snaps \
  -ws :8765

# 3. 无显示器 / SSH 终端仅打印远程逐帧状态日志
go run -tags ort ./vision/follow/cmd/preview \
  -udp udp://192.168.1.50:9000 \
  -headless
```

#### 3.4 连接建立、控制权仲裁与 `stream`/`detect`/`track` 三态联动

1. **连接与心跳**：
   - `transport.Open("udp://...")` 立即发送一次 `subscribe(want_video=false)` 并启动 **1 秒周期心跳**；
   - `runRemoteUDP` 紧接着注册 `SetMediaHandler`，将 `wantVideo` 置 `true` 并立刻补发 `subscribe(want_video=true)`，此后每秒保活心跳均携带 `want_video=true`；
   - 后台协程持续 `conn.Poll(20ms)` 驱动 UDP 接收与分片重组，收到帧写入无锁最新帧槽（始终渲染最新帧，不积压延迟）。
2. **硬不变量：`VisionTrack ⟺ OwnerVision`**（见 [`edge/agent/hub.go`](../../../../edge/agent/hub.go)）：

   | 树莓派 `vision_mode` | `Owner` | 树莓派对 STM32 行为 | `preview -udp` 画面内容 | 在 `preview -udp` 按 `Space` 的效果 |
   |---|---|---|---|---|
   | `off`（纯中继） | `pc` | 仅透传 PC 帧 | **无画面**（不发 `ChanMediaFrame`） | 无效（`vision plugin is not enabled`） |
   | `stream`（无模型 `has_detector=false`） | `pc` | **零发包** | 纯实景图，`STATE:STREAM` | 被拒绝（无检测器无法切 `vision`） |
   | `stream`（已加载模型） | `pc` | **零发包** | 纯实景图，`STATE:STREAM` | 切换为 `OwnerVision` + **`track`** 并握手开追 |
   | `detect` | `pc` | **零发包**（无订阅时连推理都跳过） | 实景图 + 全部检测候选框，`STATE:DETECT` | 切换为 `OwnerVision` + **`track`** 并握手开追 |
   | `track` | `vision` | 100ms 闭环控车 + 遥测看门狗 | 完整控制 HUD（`TRACK`/`PAUSED`/`VETO`/`HOLD`/`RETURN`/`SCAN`/`IDLE`） | 切换为 `OwnerPC` + 降级为 **`detect`**，发有序退权三帧 `Drive(0,0)→Arm(false)→Mode(RC)`（不锁 `FAILSAFE`，PS2 云台立即可用） |

3. **Agent 拦截与被动打断规则**：
   - 当树莓派处于 `OwnerVision`（`track`）时，任何 PC 端经 `ChanProtoTx` 发出的写命令（油门/转向/舵机/切模式/调参）都会被 `Hub` **拦截并回复 `RESULT_BUSY`**；仅放行只读帧（`System.Ping`/`Status`、`Sonar.Read`、`Line.Read`、`IMU.ReadYaw`）和**最高优先级急停**（`System.Stop`/`Chassis.Stop`，立即切回 `OwnerPC` 并降级为 `detect`）。
   - **Fail-Closed 遥测看门狗**：进入 `track` 超过 `600ms` 启动宽限期后，一旦 STM32 遥测超时（`> 1500ms`）或操作员用 PS2 切出 Offboard / 按 `SELECT` 急停，树莓派立即自动降级回 `detect` + `OwnerPC`（遥测新鲜时不发 `Mode(RC)`，绝不覆盖 PS2 切入的避障或循迹模式）。
4. **断线重连与退出行为**：
   - **自动重连**：若 `preview -udp` 先于 `edge/agent` 启动，或树莓派中途重启，PC 端会忽略瞬态 `ECONNREFUSED`（ICMP 端口不可达），依靠后台 1s `subscribe` 心跳在树莓派上线后 **≤ 1 秒自动恢复出图**。
   - **网络中断**：PC 断网超 `3500ms`（`subscriberTTL`），树莓派自动清理订阅者并停止 JPEG 编码，**树莓派本地视觉跟随（如有）不受影响继续运行**。
   - **安全退出注意**：在 `preview -udp` 按 `q`/`ESC` 或 `Ctrl+C` 退出时，仅发送 `OpUnsubscribe` 通知树莓派停推视频流，**不会停车也不会释放树莓派的 `OwnerVision`**！若要同时停下正在 `track` 的小车，请**先按 `Space` 确认切回 `OwnerPC`（或用 Qt / PS2 急停）再退出**。

#### 3.5 UDP 模式下 Flag 生效清单与已知渲染差异

- **生效的 Flag（5 个）**：`-udp`、`-headless`、`-save-dir`、`-ws`、`-sim-html`。
- **仍做合法性校验但不参与运行（5 个）**：`-rotate`、`-detector`、`-track-mode`、`-yaw-sign`、`-pitch-sign`（若填错值仍会退出码 `2`，合法值则直接忽略，以树莓派侧配置为准）。
- **完全被忽略的 Flag（10 个）**：`-camera`、`-video`、`-model`、`-ort`、`-port`、`-baud`、`-yaw-kp`、`-yaw-kd`、`-pitch-kp`、`-pitch-kd`。
- **渲染细微差异（源码事实）**：
  - `pkg/relay.VisionBox` 仅传输 `{x, y, w, h, score}`，不含关键点数组；`mediaToOverlayInputs` 也不透传 `BottomClipped`/`DistDisagree`。因此在 `-udp` 模式下**不绘制 5 点/17 点关键点骨架**，顶栏 `clip:` 与 `dis:` 固定显示 `false`（其余状态字、候选框、原始/滤波选中框、死区框、误差向量、估距与油门/转向条完全一致）。
  - 顶栏复用本地 HUD 文案仍显示 `[P]Pause`，但在 `-udp` 模式下 **`p` 键无效**，改为 **`Space` 切换远端控制权（`vision` ↔ `pc`）**。

---

### 模式 4：3D 仿真实时桥接模式（`-ws :8765`）

`-ws` 可与模式 1（本地摄像头/录像）、模式 2（串口直连）、模式 3（`-udp` 远程拉流）及 `-headless` 任意叠加，内置零外部依赖 HTTP/WebSocket 服务（[`vision/follow/bridge/server.go`](../../bridge/server.go)）：

| 端点 | 协议 | 用途 |
|---|---|---|
| `/` | HTTP | 直接托管 `-sim-html` 指定的 `vision/sim/sim3d.html` 浏览器 3D 仿真页 |
| `/ws` | RFC 6455 WebSocket | 供浏览器 `sim3d.html` 实时订阅逐帧 `cmd` / `decision` / `boxes` / `params` |
| `/events` | SSE（2s 保活心跳） | 供 Python `vision/sim/sim3d.py` 实时订阅 |
| `/state` | HTTP JSON | 返回最近一帧完整状态快照（支持 `curl` 调试） |

**联调步骤**：

```bash
# 终端 1：启动 preview 并开启 :8765 桥接（也可换成 -video walk.mp4 或 -udp udp://<pi>:9000）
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

> 在 `-udp` 模式下叠加 `-ws :8765` 时，仅当树莓派推送的 `FrameMeta.Vision != nil`（即树莓派开启了 `stream`/`detect`/`track`）才会向桥接订阅者广播帧。

---

## 4. 窗口交互快捷键与 HUD 画面图例

### 4.1 预览窗口键盘快捷键（对照 [`main.go`](main.go#L358-L401) 与 [`udp_remote.go`](udp_remote.go#L112-L135)）

> 快捷键仅在非 `-headless` 的 OpenCV 窗口获得焦点时生效，大小写字母均支持。本地模式与 `-udp` 远程模式按键行为存在差异，请对照下表：

| 按键 | 本地预览 / 串口直连模式 | `-udp` 远程拉流模式 |
|---|---|---|
| `q` / `Q` / `ESC` | 退出程序；若连接了 `-port`，自动下发 `OffboardStopFrames` 四帧安全停车回 RC | 发送 `OpUnsubscribe` 并退出本机预览（**不改变树莓派控制权，也不会停车**） |
| `Space` | **暂停 / 继续**：暂停画面刷新与推理；若连了 `-port`，立即将 `Throttle=0, Turn=0` 停车、云台保持当前角 | **切换远端控制权（`vision` ↔ `pc`）**：发 `OpSetOwner`；从 `vision` 切 `pc` 会降级为 `detect` 并有序退权回 RC，从 `pc` 切 `vision` 会升级为 `track` |
| `p` / `P` | 与 `Space` 相同（暂停 / 继续） | **无绑定（无效）** |
| `r` / `R` | 重建本地 `Tracker`，清空滤波与锁存，云台回中（`Pitch=80°`, `Yaw=90°`），连 `-port` 时同步下发回中指令 | 发送 `OpResetTracker`，指示树莓派端在下一拍重建 `Tracker` 并回中 |
| `s` / `S` | 保存当前叠加帧为 `<save-dir>/follow_preview_001.png`（顺序递增） | 保存当前叠加帧为 `<save-dir>/follow_remote_001.png`（顺序递增） |

> 没有其他隐藏快捷键（不支持窗口内键盘调参或热切 `track-mode`；在线调 Kp/Kd 与三态热切请使用 Qt 地面站 `host/desktop/dashboard_qt.py`）。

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

- **全部状态字（7 种控制律状态 + 2 种远程扩展状态）**：

  | 状态字 | 顶栏颜色 | 触发条件与物理含义 |
  |---|---|---|
  | `TRACK` | 亮绿 | 正常锁住目标，按 `chassis` / `gimbal` / `cascade` 输出控制 |
  | `PAUSED` | 天蓝 | `yolo26pose` 单手举过头顶满 `0.5s` 切换进入：底盘油门与转向强制归 `0`、禁止自动扫描，云台继续追踪；再举手 `0.5s` 恢复 `TRACK` |
  | `VETO` | 亮红 | 满足“底盘未转、云台静止归零且偏角 `<10°`、目标上下沿未裁切”时，针孔估距 `d_box` 与俯仰估距 `d_pit` 相对偏差 `> 40%`，强制油门归 `0` |
  | `HOLD` | 金色 | 丢失目标后的短期保持：`0 ~ 300ms`（`LostAfter`）保持原速度跨过单帧漏检；`300 ~ 800ms`（`LostAfter + PitchHold`）油门/转向归零，云台保持最后角度 |
  | `RETURN` | 金色 | 丢失目标超过 `800ms`，云台从当前角平滑回中至 `ForwardPitch=80°`、`ForwardYaw=90°` |
  | `SCAN` | 天蓝 | 二维云台模式且未 `PAUSED`，居中待机满 `10s` 后触发水平巡检（优先往目标消失侧扫至 `±80°` 限位 → 停顿 `400ms` → 扫对侧 → 停顿 `400ms` → 回中），发现目标立即切回 `TRACK` |
  | `IDLE` | 浅青 | 开机尚未见过目标，或回中/扫描结束后静置待机 |
  | `STREAM` | 亮绿* | 仅 `-udp` 模式：树莓派处于 `-vision-mode stream` 纯图传态，未跑检测器与控制律 |
  | `DETECT` | 亮绿* | 仅 `-udp` 模式：树莓派处于 `-vision-mode detect` 仅检测态，画候选框但不控车 |

  <sub>* `overlay.go` 仅对 `VETO`/`PAUSED`/`SCAN`/`HOLD`/`RETURN`/`IDLE` 设特殊色，未命中分支默认使用亮绿 `colSelected`。</sub>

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
| `preview: open serial /dev/ttyUSB0: permission denied` / `no such file` | 当前用户不在 `dialout` 组、串口线松动或设备名变更（如 `/dev/ttyACM0`、`/dev/serial0`） | 执行 `sudo usermod -aG dialout $USER` 后重新登录；用 `ls /dev/ttyUSB* /dev/ttyACM* /dev/serial*` 确认设备路径 |
| `startup dev=0x01 cmd=... result=...` 或 `offboard dropped mode=... flags=0x...` | STM32 固件版本过旧、波特率不是 `115200`、PS2 手柄按下了 `SELECT` 急停触发 `FAILSAFE`（bit7），或超声前方 `<350mm` 触发障碍门控 | 确认已刷入最新 `firmware/app/arcade` 或 `firmware/app/akeman`；清除车头 38cm 内障碍物；先解除 STM32 `FAILSAFE` 后重启 `preview -port` |
| `preview -udp` 打开窗口但一直黑屏 / 终端无输出 | ① 树莓派 `edge/agent` 未带 `-vision-mode` 启动（纯中继不推流）；② 防火墙拦截 UDP `9000` 或回包随机端口；③ 地址漏写 `udp://` 或 IP 不通；④ 树莓派 `-listen ""` 关了网络 | ① 确认树莓派启动日志打印 `udp=... \| vision_mode=stream\|detect\|track`；② 检查 `ufw`/防火墙放行 UDP `9000` 及局域网双向互通；③ 确认参数为 `-udp udp://<pi-ip>:9000` |
| `preview -udp` 看得到图，但车不动 / 按 `Space` 切不进 `vision` | ① 树莓派处于 `stream` 且 `has_detector=false`（未加载模型）；② 树莓派在 `detect` 态尚未切 `track`；③ STM32 遥测未通或已被 PS2 急停导致树莓派 Fail-Closed 自动降级回 `detect`；④ 车轮未上电或编码器速度环堵转锁存 | ① 启动 `edge/agent` 时传有效 `-model`；② 在窗口按 `Space` 观察树莓派日志或 Qt 状态是否切到 `owner=vision / vision_mode=track`；③ 检查串口 TX/RX 接线与共地（遥测 1500ms 无回包会强制退权）；④ 无编码器底盘在 Qt 中关闭速度闭环 `CMD_CHASSIS_SET_CLOSED_LOOP(0)` |
| Qt 手操/调参发命令返回 `RESULT_BUSY` | 当前 `Owner == OwnerVision`（`track` 态），`edge/agent` 按白名单拦截了所有 PC 写命令 | 在 `preview -udp` 按 `Space` 或在 Qt 切回 `detect`/`stream` 释放控制权（或直接点急停）后再手操 |
| 画面上下颠倒或云台反方向越追越偏 | 摄像头倒装未加 `-rotate 180`；或舵机安装极性与默认 `+1` 相反（注意固件 `board.PCB` 默认 `YAW_INVERT=true`） | 画面倒置加 `-rotate 180`；架空车轮用 `-track-mode gimbal` 逐轴核对：目标右移镜头左偏则加 `-yaw-sign -1`，目标下移镜头抬头则加 `-pitch-sign -1` |
| 画面卡顿、延迟大或 `-udp` 偶发丢帧 | Wi-Fi 信号弱导致大 JPEG 分片丢包；模型在树莓派上过重（如未量化 YOLOv8n-640） | 树莓派追脸优先用 `yunet`（230KB）或 `scrfd`，追全身用 `yolo26n-pose-320` 或 INT8 量化 `yolov8n-320-int8.onnx`；检查 5GHz Wi-Fi 信号；无显示器主机加 `-headless` 省去渲染开销 |
| 按 `s` 保存截图没有任何输出 | `-save-dir` 指定的目录不存在，导致 `gocv.IMWrite` 失败；或 `-udp` 尚未收到首帧图像 | 先 `mkdir -p <save-dir>`，待窗口出现有效画面后再按 `s` |
