# 二维云台串级控制（Pitch + Yaw + 底盘协同）与视觉分层架构

本文档系统说明两部分内容：
1. 重构后的 **`vision/` 四柱清晰目录架构**（`detect` / `capture` / `follow` + `{vehicle,bridge}` / `sim`）；
2. **二维云台（俯仰 + 水平）与差速底盘串级双环协同跟随**的控制原理、三种工作模式、协议 `CMD_STEERING_GIMBAL`、STM32 固件实现与实车调试步骤。

> 相关文档：
> - 可插拔视觉检测器架构与 UltraFace 移植：[`vision-pluggable-detectors.md`](vision-pluggable-detectors.md)
> - 视觉跟踪三层防抖滤波（One-Euro / 施密特滞回 / 油门斜率限幅）：[`vision-tracking-filter.md`](vision-tracking-filter.md)
> - 串口协议总表：[`protocol.md`](protocol.md)

---

## 1. 重构后的 `vision/` 分层目录架构

重构将原先堆在 `vision/follow/` 下的 4 类异构职责彻底拆开，形成严格的 DAG 单向依赖：

```text
vision/
├── detect/                  # 【感知层】可插拔 ONNX 检测引擎（零 follow / OpenCV / 串口依赖）
│   ├── detect.go / box.go / registry.go / ort.go
│   ├── yolo/                # YOLOv8n / YOLO11n 行人插件（init 自注册）
│   └── ultraface/           # UltraFace 1MB 人脸插件（init 自注册）
├── models/                  # 【权重层】本地 ONNX 模型（*.onnx 不进 git）
│   ├── yolo/yolov8n-320.onnx
│   └── ultraface/{version-RFB-320,version-slim-320,version-RFB-640}.onnx
├── capture/                 # 【采集层】通用摄像头输入：Slot[T] / FrameSlot 三缓冲 + 旋转 + OpenCV 采图
│   ├── slot.go / rotate.go / camera_cv.go (//go:build ort)
├── follow/                  # 【纯控制核心】零 OpenCV、零串口、零 HTTP/WS！
│   ├── types.go             # Box/RawFrame 别名、TrackMode、Command（含 Pitch+Yaw）、Decision
│   ├── params.go            # Params、行人/人脸预设与 3 种跟踪模式映射
│   ├── filter.go            # One-Euro 框滤波、施密特死区滞回、油门斜率限幅
│   ├── geometry.go          # 单目双估距（针孔 vs 俯仰三角）、IoU 关联与恒速预测
│   ├── tracker.go           # Tracker 状态机、二维云台快内环、底盘串级慢外环
│   ├── vehicle/             # 【车端串口子包】只给树莓派 cmd/follow 使用
│   │   ├── frames.go        # Startup / Stop / PitchFrame / GimbalFrame（CMD_STEERING_GIMBAL）
│   │   ├── sched.go         # 100ms 驾驶/双轴云台、200ms PING 节拍
│   │   └── runner.go        # RunLink / RunBench / 遥测掉线检测与安全停机
│   ├── bridge/              # 【3D 调试桥接子包】只给 PC cmd/follow-preview 使用
│   │   └── server.go        # WebSocket / SSE / JSON 3D 仿真推流服务
│   └── cmd/
│       ├── follow/          # 树莓派生产组合根（零 HTTP/WS 依赖）
│       └── follow-preview/  # PC 无串口可视化调试组合根（零串口/协议依赖）
└── sim/                     # 【仿真层】3D 闭环仿真器
```

---

## 2. 二维云台 + 底盘串级双环控制原理

### 2.1 为什么不能让水平舵机和底盘同时直接追 `horizErr`？

云台水平舵机与差速底盘转向都在水平面上旋转，属于**冗余自由度**：
- 云台极轻、响应比底盘快一个数量级。若两者同时看 `horizErr`，云台瞬间把人拉回画面正中后 `horizErr = 0`，底盘以为目标在正前方不再转向，导致小车歪着脖子直行（且前向超声/IR 盯着车头正前而不是目标）；
- 若两者同时叠加转动，极易产生总角度过冲并来回画龙震荡。

### 2.2 标准解法：三种正交工作模式

通过 `Params.YawEnabled` 与 `Params.ChassisFollowEnabled`（命令行 `-track-mode`）切换三种模式：

| 模式 (`-track-mode`) | `YawEnabled` | `ChassisFollowEnabled` | 适用场景 | 控制策略 |
|---|---:|---:|---|---|
| `chassis`（默认兼容） | `false` | `true` | 经典单轴俯仰跟人 | 水平舵机锁 90°；俯仰追 `verr`，底盘 PD 直接追 `horizErr` |
| `gimbal`（纯二维云台） | `true` | `false` | 桌面追脸、先单独整定云台内环 | Pitch + Yaw 双轴紧盯目标居中，底盘 `Throttle=0, Turn=0` |
| `cascade`（串级协同） | `true` | `true` | 实车二维云台 + 底盘协同跟随 | **快内环**云台追图像误差 + **慢外环**底盘追云台偏角回正 |

### 2.3 串级双环数学模型（`TrackCascade`）

```mermaid
flowchart LR
    BOX["One-Euro 平滑框"] --> HERR["图像水平误差 horizErr<br/>+ 施密特滞回死区"]
    BOX --> VERR["图像垂直误差 vertErr<br/>+ 施密特滞回死区"]
    VERR --> PITCH["俯仰内环<br/>25°/s → pitch (55°..125°)"]
    HERR --> YAW["水平快内环<br/>50°/s → yaw (30°..150°)"]
    YAW --> OFF["云台相对车头偏角<br/>yawOffsetDeg = (yawF - 90°) × YawSign"]
    OFF --> OUTER["底盘慢外环<br/>死区 ±8°（滞回 4°）+ 连续时间 PD<br/>→ Turn"]
    OFF --> SCALE["大偏角油门安全保护<br/>|off| ≥ 35°: 油门=0 原地转正<br/>8°..35°: 按 cos(off) 衰减"]
    BOX --> TH["框高油门 + 双估距 VETO<br/>（要求 !pitchMoved & !yawMoved & |off|<10°）"]
    TH --> SCALE
    SCALE --> SLEW["油门斜率限幅（0 立即急停）<br/>→ Throttle"]
```

1. **水平云台快内环**（[`tracker.go`](../vision/follow/tracker.go) `trackYawErr`）：
   - 方向定义：`YawSign = +1` 表示舵机角度增大时镜头向右转（若舵机倒装，通过 `-yaw-sign -1` 翻转）；
   - 有符号偏角始终满足右偏为正：
     $$\theta_{\text{yaw}} = (\text{yaw}_F - \text{ForwardYaw}) \cdot \text{YawSign}$$
   - 每拍以帧率无关角速度限幅（默认 `50°/s`，硬/软限位 `[30°, 150°]`）追踪 `horizErr`：
     $$\Delta\text{yaw} = \text{clamp}\big(\text{horizErr}\cdot K_{\text{yaw}}\cdot\text{YawSign},\; -\omega_{\max}\Delta t,\; +\omega_{\max}\Delta t\big)$$
2. **底盘转向慢外环**（[`tracker.go`](../vision/follow/tracker.go) `cascadeChassisTurn`）：
   - 对 $\theta_{\text{yaw}}$ 过施密特滞回死区（外门槛 `8°`，退出内门槛 `4°`），小幅转头不惊动底盘；
   - 超出死区后经连续时间 PD 驱动底盘转向（默认 $K_p = 1.4/\text{deg},\, K_d = 0.20\,\text{s/deg},\, \tau = 0.12\,\text{s}$）：
     $$\text{Turn} = \text{clamp}\big(\text{round}(\theta_{\text{active}}\cdot K_p + \dot{\theta}_{\text{filt}}\cdot K_d),\; -\text{MaxTurn},\; +\text{MaxTurn}\big)$$
3. **前向超声保护与大偏角油门策略**（`scaleThrottleForYaw`）：
   - $|\theta_{\text{yaw}}| \ge 35^\circ$（`ChassisTurnOnlyYawDeg`）：**油门强制归 0**，先原地把车头转正再前进；
   - $8^\circ < |\theta_{\text{yaw}}| < 35^\circ$：前进油门乘以 $\cos(\theta_{\text{yaw}})$ 平滑衰减。
4. **双估距 VETO 与目标丢失协同**：
   - VETO 仅在 `chassisYawErrDeg == 0 && !pitchMoved && !yawMoved && |yawOffsetDeg| < 10°` 时允许生效，防止云台转头中途误停车；
   - 目标丢失 `< 300ms` 保持；`300ms..800ms` 停车且双轴云台保持最后角度；`> 800ms` 进入 `RETURN`，**俯仰与水平同步按各自角速度平滑回 90°**。

---

## 3. 协议与 STM32 固件实现

### 3.1 协议扩展：`CMD_STEERING_GIMBAL = 0x04`

在单一真相源 [`pkg/protocol/schema.json`](../pkg/protocol/schema.json) 的 `DEV_STEERING (0x02)` 下新增原子双轴命令（不改动原有 `CMD_STEERING_ANGLE = 0x01` 的 1 字节语义，`akeman`/`arcade`/`tt` 零影响）：

| 字段 | 值 | 说明 |
|---|---|---|
| `DEV` | `0x02` (`DEV_STEERING`) | 舵机设备 |
| `CMD` | `0x04` (`CMD_STEERING_GIMBAL`) | 二维云台双轴原子角度命令 |
| `PAYLOAD` | 2 字节 `[pitch_u8, yaw_u8]` | 范围均为 `0..180°`，越界返回 `RESULT_BAD_PARAM` |
| 权限 | `PERM_TUNE` + `HasSteeringServo` | 未武装或 Link 模式可写，无舵机车型返回 `RESULT_UNSUPPORTED` |

- 当 `Command.YawSet == true`（`gimbal`/`cascade` 模式）时，[`edge/agent/hub.go`](../edge/agent/hub.go) 与 [`vision/follow/cmd/preview/serial.go`](../vision/follow/cmd/preview/serial.go) 自动发 2 字节 `GimbalFrame(seq, pitch, yaw)`；
- 当 `Command.YawSet == false`（`chassis` 模式）时，仍发 1 字节 `PitchFrame(seq, pitch)`，完全向后兼容旧固件。

### 3.2 STM32 固件（`firmware/app/follow`）

- 通道分配（以 [`firmware/app/follow/config.go`](../firmware/app/follow/config.go) 为准）：
  - `pitchChannel = 15`（PCA9685 ch15），机械限位 `[15°, 175°]`（脉宽硬限位由角度常数自动推导）；
  - `yawChannel = 14`（PCA9685 ch14），机械限位 `[10°, 170°]`（`YAW_INVERT = true`）；
  - `sonarChannel = 1`（PCA9685 ch1），支持 RC 右摇杆 `RY` 及上位机 `CMD_SONAR_SET_SERVO`。
- I2C1 / OLED DMA 互斥与安全回中（[`firmware/app/follow/io.go`](../firmware/app/follow/io.go)）：
  - `writePitchAngle` 与 `writeYawAngle` 各自维护去重缓存，且在 `dispRun.Busy()`（OLED DMA 传输中）时跳过写入、不刷新缓存，下一 10ms 拍自动补写；
  - 发生 `Stop` / 进入 `Failsafe` 边沿 / 离开 `Offboard` 时，`clearHostOverrides()` 将 **Pitch 与 Yaw 同时安全回中 90°**。

---

## 4. 实机调试三步法与常用命令

### 第 1 步：PC 桌面先验证视觉与模式切换（无串口）

```bash
# 模式 A：纯二维云台追脸（UltraFace，底盘 THR/TRN 恒为 0，HUD 实时观察 PIT/YAW）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/ultraface/version-RFB-320.onnx \
  -track-mode gimbal

# 模式 B：二维云台 + 底盘串级跟随（YOLOv8n，同时可连 -ws :8765 3D 预览）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -track-mode cascade \
  -ws :8765
```

### 第 2 步：烧录新版 `firmware/app/follow` 并标定 `YawSign`（先用 `gimbal` 模式）

1. 编译并烧录跟随固件：`./scripts/build.sh && ./scripts/flash.sh /tmp/follow.elf`
2. 轮子离地，先以 `-track-mode gimbal` 启动树莓派进程：
   ```bash
   go run -tags ort ./vision/follow/cmd/follow \
     -port /dev/serial0 -baud 115200 \
     -model vision/models/ultraface/version-RFB-320.onnx \
     -track-mode gimbal
   ```
3. 手拿目标在镜头前向右移动：
   - 若云台镜头向右追随目标：说明 `-yaw-sign 1` 正确；
   - 若云台反而向左逃离：加上 **`-yaw-sign -1`** 即可反向修正。
4. 确认水平转动至 `30°..150°` 端点时不拉扯 CSI 排线（如排线较短，收紧 `config.go` 中的 `YAW_MIN_DEG`/`YAW_MAX_DEG` 与 `params.go` 中的 `MinYaw`/`MaxYaw`）。

### 第 3 步：开启串级跟随（`-track-mode cascade`）

```bash
go run -tags ort ./vision/follow/cmd/follow \
  -port /dev/serial0 -baud 115200 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -track-mode cascade \
  -yaw-sign 1
```

架空轮子验证协同逻辑：目标移到镜头右侧 $\rightarrow$ 云台立刻右转 $\rightarrow$ 偏角超过 8° 后左轮加速右轮减速开始右转 $\rightarrow$ 偏角超 35° 时油门归 0 原地转正 $\rightarrow$ 目标回到中心且云台回正后车轮停转。

---

## 5. 树莓派摄像头选型（USB UVC vs OV5647 CSI）与 `VFOVDeg` 30 秒标定

### 5.1 树莓派运行环境说明（标准 Go vs TinyGo）

- **STM32F103 单片机**（`firmware/app/follow`）：使用 **TinyGo** 编译裸机固件；
- **树莓派 4B**（`vision/follow/cmd/follow`）：运行完整 Linux（Raspberry Pi OS），使用**标准 Go（linux/arm64）+ GoCV（OpenCV）+ ONNX Runtime（CGo）** 编译运行，不通过 TinyGo 驱动摄像头。

### 5.2 USB 摄像头（UVC）与 OV5647 CSI 摄像头对比

| 对比维度 | USB 免驱摄像头（UVC，推荐） | OV5647 CSI 摄像头（500 万像素 / 65°） |
|---|---|---|
| **树莓派驱动接入** | 即插即用，原生暴露 V4L2 `/dev/video0`，直接用默认 `-camera 0` 运行，与 Ubuntu PC 调试完全一致 | 树莓派内核原生支持（`/boot/firmware/config.txt` 开启 `camera_auto_detect=1` 或 `dtoverlay=ov5647`），但在新版 OS (Bookworm) 下 OpenCV 直接读 `/dev/video0` 常无法出图，需配合 `libcamerify` 或 GStreamer `libcamerasrc` 管道 |
| **二维云台走线** | **友好**：软圆线更耐俯仰 + 水平双轴反复弯折，不易扯断 | **痛点**：CSI 扁平排线偏硬，双轴旋转易拉扯、折断或接触不良，必须严格收紧软硬限位 |
| **分辨率与算力** | `640×480 @ 15~30fps` 与模型输入（`320×320` / `320×240`）高度匹配 | 500 万像素在本任务中仍需降采样到 `640×480`，高像素优势无法发挥 |
| **云台舵机负重** | 优先选**轻量化裸板 USB 模组**（若桌面摄像头外壳/底座过重，9g 小舵机易抖动或带不动） | 极轻（几克），对小舵机云台最友好 |

**OV5647 在树莓派 Bookworm 下的参考启动方式**（无需修改任何 Go 代码）：
```bash
# 方式 1：GStreamer libcamerasrc 管道（需 OpenCV 编译带 GStreamer 支持）
go run -tags ort ./vision/follow/cmd/follow \
  -port /dev/serial0 -baud 115200 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -camera "libcamerasrc ! video/x-raw,width=640,height=480,framerate=15/1 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1"

# 方式 2：使用 libcamera 兼容包装直接读设备 0
libcamerify go run -tags ort ./vision/follow/cmd/follow \
  -port /dev/serial0 -baud 115200 \
  -model vision/models/yolo/yolov8n-320.onnx \
  -camera 0
```

### 5.3 未知摄像头 `VFOVDeg` 30 秒物理标定法（A4 纸竖放法）

[`vision/follow/params.go`](../vision/follow/params.go) 中默认 `VFOVDeg = 67` 是按树莓派 Camera Module 3 Wide（超广角）给出的初值。手头无规格书的普通 USB 摄像头（通常 45°–55°）或 65° 对角线镜头（4:3 垂直视角约 42°–50°），可用一张标准 A4 纸 30 秒实测：

1. 打开摄像头实时预览：`go run -tags ort ./vision/follow/cmd/follow-preview -camera 0`。
2. 将一张标准 **A4 纸竖直放置**（高度固定 $H = 29.7\,\text{cm}$），正对镜头前后移动，直到纸的**顶边与底边刚好贴满画面的最上沿与最下沿**。
3. 用尺子量出此时**镜头前端到 A4 纸的垂直距离 $D$（厘米）**，按针孔几何公式计算：
   $$\text{VFOVDeg} = 2\cdot\arctan\!\left(\frac{H}{2D}\right)\cdot\frac{180}{\pi} = 2\cdot\arctan\!\left(\frac{29.7}{2D}\right)\cdot\frac{180}{\pi}$$

**常用距离速查表（A4 竖放，高 29.7 cm）：**

| 镜头到 A4 纸距离 $D$ | 对应 `VFOVDeg` | 常见镜头类型 |
|---:|---:|---|
| `22 cm` | **68°** | 超广角（如 Pi Camera v3 Wide） |
| `25 cm` | **61°** | 广角模组 |
| `30 cm` | **53°** | 常见 USB 摄像头 |
| `35 cm` | **46°** | 常见 USB 摄像头 |
| `40 cm` | **41°** | 65° 对角线（4:3）或偏窄镜头 |
| `45 cm` | **37°** | 窄视角镜头 |

一行命令行直接计算（将 `D=32.0` 替换为实测厘米数）：
```bash
python3 -c "import math; D=32.0; print(f'VFOVDeg = {2*math.degrees(math.atan(29.7/(2*D))):.1f}')"
```

> **影响范围说明**：
> - **纯二维云台模式（`-track-mode gimbal`）完全不依赖 `VFOVDeg`**（仅基于像素误差居中，不估距、不发油门）；
> - 仅在控制油门前进、需要 `d_box` 与俯仰 `d_pitch` 互验（VETO，默认容忍 ±40% 相对误差）时才需要较准确的 `VFOVDeg`，实测误差控制在 **±3° 以内**即完全满足工程要求，测出后填入 [`vision/follow/params.go`](../vision/follow/params.go) 中的 `VFOVDeg` 即可。
