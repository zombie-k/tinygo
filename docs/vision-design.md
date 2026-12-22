# 视觉感知架构、防抖滤波与二维云台串级控制设计

- **定位**：`vision/` 唯一架构与控制律设计文档（涵盖五种可插拔检测器、关键点数据契约、5 点瞳距/17 点双肩估距、举手暂停手势、三层防抖滤波与二维云台串级设计）。整车部署、模型获取、PC 预览、3D 仿真、标定与 INT8 量化见 [`person-follow.md`](person-follow.md)。

---

## 1. `vision/` 四柱分层架构（严格 DAG）

```text
vision/
├── detect/                          # 【感知层】可插拔 ONNX 检测引擎（零 follow / OpenCV / 串口依赖）
│   ├── detect.go                    # 核心契约：Box / Keypoint / RawFrame / TargetProfile / Detector
│   ├── box.go / registry.go         # 共享几何（IoU/NMS/ClipBox）+ 纯 Go 驱动自注册与 InferKind
│   ├── preprocess.go                # 共享零分配单趟双线性 Letterbox 预处理底座
│   ├── ort.go                       # //go:build ort：ORT 公共初始化、SessionOptions、Open()
│   ├── yolo/{yolo,ort}.go           # YOLOv8n / YOLO11n 行人插件（init 自注册）
│   ├── ultraface/{ultraface,ort}.go # UltraFace 1MB 人脸插件（init 自注册）
│   ├── yunet/{yunet,ort}.go         # OpenCV Zoo YuNet (~230KB) 人脸+5点插件（init 自注册）
│   ├── scrfd/{scrfd,ort}.go         # InsightFace SCRFD-500M 人脸+5点插件（init 自注册）
│   └── yolo26pose/{yolo26pose,ort}.go # YOLO26n-pose 免NMS行人+17点插件（init 自注册）
├── models/{yolo,ultraface,yunet,scrfd,yolo26}/  # 【权重层】本地 *.onnx（不进 git）
├── capture/                         # 【采集层】Slot[T] / 三缓冲 FrameSlot + 旋转 + OpenCV / 原生 rpicam-vid 采图
│   └── slot.go / rotate.go / camera_rpicam.go / camera_cv.go (//go:build ort)
├── follow/                          # 【纯控制核心】零 OpenCV / 串口 / 协议 / HTTP！
│   ├── types.go / params.go / filter.go / geometry.go / tracker.go / sched.go
│   ├── bridge/server.go             # PC 调试用 WS/SSE/JSON 3D 桥接服务
│   └── cmd/{preview,simstep}/       # PC 可视化调试（含 5点/17点骨架与 PAUSED HUD）& 纯 Go 步进器
└── sim/                             # 【仿真层】Python & HTML 3D 闭环仿真器
```

> 树莓派生产组合根位于顶层 [`edge/agent`](../edge/agent)（`-tags ort -vision`）；纯 Go 单测（`go test ./vision/detect/... ./vision/follow/...`）毫秒级运行，零 CGo 依赖。

---

## 2. 可插拔检测引擎（`vision/detect`）

### 2.1 统一数据契约（`Box` + `Keypoint`）与共享预处理

[`vision/detect/detect.go`](../vision/detect/detect.go) 直接在 `Box` 上挂载可选切片 `Keypoints []Keypoint`（`X, Y, Conf`），旧插件保持 `nil` 零开销，无需拆分多套检测器接口：

- **人脸 5 点（`yunet` / `scrfd`）**：`[0]` 右眼（画面左）、`[1]` 左眼（画面右）、`[2]` 鼻尖、`[3]` 右嘴角、`[4]` 左嘴角；
- **人体 17 点（`yolo26pose`）**：标准 COCO-17 顺序（`0` 鼻、`1..2` 双眼、`3..4` 双耳、`5..6` 左右肩、`7..8` 左右肘、`9..10` 左右腕、`11..12` 左右髋、`13..14` 左右膝、`15..16` 左右踝）。

[`vision/detect/preprocess.go`](../vision/detect/preprocess.go) 提供 `ComputeLetterbox` / `FillLetterboxBGR` / `FillLetterboxImage`，单趟融合等比双线性缩放、可选 `BGR→RGB` 交换、归一化与填充并原地写入 ORT 预分配输入切片，热路径零堆分配。

### 2.2 Go 驱动自注册与 `KindAuto` 零冲突路由

参照 Go `database/sql` 模式：`vision/detect` 不依赖具体模型，各插件在纯 Go `init()` 注册布局匹配器 `RegisterMatcher`，在 `//go:build ort` 的 `init()` 注册 ORT 工厂 `RegisterFactory`；组合根（`edge/agent`、`cmd/preview`）按需 blank-import：

```go
import (
    "github.com/zombie-k/tinygo/vision/detect"
    _ "github.com/zombie-k/tinygo/vision/detect/scrfd"
    _ "github.com/zombie-k/tinygo/vision/detect/ultraface"
    _ "github.com/zombie-k/tinygo/vision/detect/yolo"
    _ "github.com/zombie-k/tinygo/vision/detect/yolo26pose"
    _ "github.com/zombie-k/tinygo/vision/detect/yunet"
    "github.com/zombie-k/tinygo/vision/follow"
)
det, err := detect.Open(detect.KindAuto, modelPath, ortLib)
params := follow.DefaultParamsForTarget(det.Target(), frameW, frameH)
```

`detect.Open` 一次加载 `libonnxruntime`（`sync.Once` + `WithLogLevelError()`，3 线程留核）并探测张量形状自动匹配（5 种插件的输出张量个数与维度天然互斥）：

| 插件                                                         | 别名                               | `Target()`     | 输入签名                                              | 输出签名                                                     | 预处理 & 还原                                                |
| ------------------------------------------------------------ | ---------------------------------- | -------------- | ----------------------------------------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| [`vision/detect/yolo`](../vision/detect/yolo/yolo.go)        | `yolo`/`yolov8n`/`yolo11n`         | `TargetPerson` | `[1,3,S,S]`（`S%32==0`，动态 `256/320/640`）          | **1 张量** `[1,C,N]` 或 `[1,N,C]`（`N=(S/8)²+(S/16)²+(S/32)²`） | 居中 Letterbox（灰边 114/255）`RGB/255`；`MapBox` + `NMS(0.45)` |
| [`vision/detect/ultraface`](../vision/detect/ultraface/ultraface.go) | `ultraface`/`face`                 | `TargetFace`   | `[1,3,H,W]`（`240×320`/`480×640`）                    | **2 张量** `scores [1,N,2]` + `boxes [1,N,4]`                | 单趟双线性拉伸 `(RGB-127)/128`；直接 `x*W, y*H` + `CandidateSize=200` + `NMS(0.30)` |
| [`vision/detect/yunet`](../vision/detect/yunet/yunet.go)     | `yunet`/`yunet2026`/`yunet-face`   | `TargetFace`   | 动态或静态 `[1,3,H,W]`（32 倍数，动态绑定 `320×256`） | **12 张量** `cls/obj/bbox/kps_{8,16,32}`（末维 `1/1/4/10`）  | 左上对齐零填充、**BGR 原值 `[0,255]`**；$\sqrt{\text{cls}\cdot\text{obj}}$ + 指数宽高 + 5 点 + `NMS(0.30)` |
| [`vision/detect/scrfd`](../vision/detect/scrfd/scrfd.go)     | `scrfd`/`scrfd500m`/`buffalo_sc`   | `TargetFace`   | 动态或静态 `[1,3,H,W]`（32 倍数，动态绑定 `320×320`） | **9 张量** stride `8/16/32` × `score[1]/bbox[4]/kps[10]`（兼容 2D/3D） | 左上对齐填充（`-127.5/128`）、**RGB** `(v-127.5)/128`；每格 2 锚点距离解码 + 5 点 + `NMS(0.40)` |
| [`vision/detect/yolo26pose`](../vision/detect/yolo26pose/yolo26pose.go) | `yolo26pose`/`yolo26n-pose`/`pose` | `TargetPerson` | `[1,3,S,S]`（`S%32==0`，推荐 `320` 或 `640`）         | **1 张量** `[1,K,57]`（原生免 NMS，$K \ne N_{\text{anchor}}$） | 居中 Letterbox（灰边 114/255）`RGB/255`；单行 `[xyxy,conf,cls,17×3]` **免 NMS** 逆映射 |

**接入新模型插件**：新建 `vision/detect/<model>/{<model>,ort,<model>_test}.go` 并在 `init()` 自注册，放权重到 `vision/models/<model>/`，在 `edge/agent/vision_ort.go` 与 `cmd/preview/main.go` 加一行 `_ import`——**`vision/detect` 与 `vision/follow` 零改动**。

---

## 3. 控制律几何参数、关键点估距与举手暂停

[`vision/follow/geometry.go`](../vision/follow/geometry.go) 用两套单目距离做安全互验（相对差 `> 40%` 触发 `VETO` 锁油门为 0；框底边 `≥ 0.96·FrameH` 半身裁切或俯角 `< 5°` 时自动跳过俯仰 VETO）：
$$d_{\text{box}} = \frac{H_{\text{real}} \cdot f_y}{h_{\text{box}}}, \qquad d_{\text{pitch}} = \frac{H_{\text{cam}} - H_{\text{targetCenter}}}{\tan((\theta_{\text{servo}} - \theta_{\text{level}})\cdot\text{PitchSign})}$$

### 3.1 关键点尺度估距（`keypointDistanceMM`，自动回退）

当检测框附带关键点（且置信度 `≥ 0.40`）时，优先用稳定人体解剖尺度替代易畸变的边界框高度：

- **5 点人脸瞳距估距（`yunet` / `scrfd`）**：以标称成年人瞳距 `DefaultFaceIPDMM = 63 mm` 计算 $d_{\text{ipd}} = 63\cdot f_y / d_{\text{eye,px}}$，并换算为与 `PersonHeightMM` 同量纲的等效高比直接驱动油门，免疫帽檐、刘海、口罩导致的框高跳变。若瞳距 $< 6\text{ px}$、超出脸宽 `25%–85%` 或鼻尖明显偏出双眼外侧（大角度侧脸透视缩短），自动回退框高估距。
- **17 点人体双肩宽估距（`yolo26pose`）**：以标称 COCO 双肩关节间距 `DefaultShoulderWidthMM = 400 mm` 计算 $d_{\text{sh}} = 400\cdot f_y / w_{\text{sh,px}}$，油门尺度取 $\max(h/H,\; h_{\text{sh,eq}}/H)$——**即使人走近触发 `BottomClipped`（半身裁切）或坐姿，双肩宽仍能精准估距并立即刹停**；严重侧身（肩宽 `< 14%` 框高）或肩宽 `< 12 px` 时自动回退框高估距。

### 3.2 17 点姿态“举手暂停 / 恢复”手势（`isHandRaised` + `Tracker`）

- **判定条件（[`geometry.go`](../vision/follow/geometry.go)）**：仅对 17 点姿态框生效；要求肩部低于头部有效基准（鼻/眼最高有效点）至少 `4 px`，且左腕(`9`)或右腕(`10`)有效（`Conf ≥ 0.40`）、严格高于头部基准，且若同侧肘部(`7/8`)有效则腕高于肘。
- **防抖与状态机（[`tracker.go`](../vision/follow/tracker.go)）**：
    - 连续举手满 **`0.5 s`** 切换 `PAUSED` ↔ `TRACK`；期间允许 `< 0.2 s` 的单帧手腕漏检不清空计时；
    - 切换后置防连发锁，须放下手 **`≥ 0.2 s`** 才允许下一次切换；
    - **`PAUSED` 态安全语义**：底盘油门与转向立即经 `thSlew.resetToZero()` 归零急停，**二维云台继续跟踪操作员**以便随时再次举手恢复；若操作员离画超时，`PAUSED` 态跨目标丢失保持锁存（防止路人误唤醒），也可调用 `Tracker.SetPaused(false)` 或重置跟踪器解除。

### 3.3 `DefaultParams` vs `DefaultFaceParams`

`follow.DefaultParamsForTarget` 按 `det.Target()` 自动选配（核对 [`vision/follow/params.go`](../vision/follow/params.go)）：

| 参数                                                 | `TargetPerson` (`yolo` / `yolo26pose`) | `TargetFace` (`ultraface` / `yunet` / `scrfd`) | 说明                                           |
| ---------------------------------------------------- | -------------------------------------: | ---------------------------------------------: | ---------------------------------------------- |
| `PersonHeightMM` / `TorsoCenterMM`                   |                         `1700` / `850` |                                 `220` / `1550` | 物理框高与框中心离地高（mm）                   |
| 关键点标称尺度                                       |          双肩 `400 mm`（`yolo26pose`） |              瞳距 `63 mm`（`yunet` / `scrfd`） | 无关键点时回退 `PersonHeightMM`                |
| `NearHeight` / `FarHeight` / `MinHeight`             |               `0.55` / `0.18` / `0.08` |                       `0.28` / `0.08` / `0.04` | 框高占比：太近停 / 远封顶 / 噪点丢弃           |
| `MinScore`                                           |                                 `0.45` |                                         `0.65` | 置信度门槛                                     |
| `VFOVDeg`                                            |                                 `33.1` |               `33.1`（继承自 `DefaultParams`） | 已按实测镜头标定；若换 67° 广角镜头须重测      |
| `MinPitch` / `MaxPitch` / `PitchGain` / `PitchKd`    |    `15°` / `175°` / `50 °/s` / `10.0°` |                                           同左 | 俯仰限位、角速度增益与微分阻尼（上限 `60°/s`） |
| `MinYaw` / `MaxYaw` / `YawGain` / `YawKd`            |    `10°` / `170°` / `65 °/s` / `14.0°` |                                           同左 | 水平限位、角速度增益与微分阻尼（上限 `80°/s`） |
| `ChassisYawDeadzoneDeg` / `Gain` / `Kd` / `TurnOnly` |          `8°` / `1.4` / `0.20` / `35°` |                                           同左 | 串级底盘外环参数                               |

> 纯人脸模型（`ultraface`/`yunet`/`scrfd`）仅识别正脸/微侧脸，人背对时自动安全停车；背后追人请使用 `yolo` 或 `yolo26pose`。

---

## 4. 三层防抖滤波与连续时间 PD 控制

[`vision/follow/filter.go`](../vision/follow/filter.go) 与 [`vision/follow/tracker.go`](../vision/follow/tracker.go) 将**目标关联（原始框 IoU ≥ 0.20 + 恒速预测）**与**控制计算（滤波框）**分流，防止滤波滞后拖累快速目标锁定：

```mermaid
flowchart LR
    RAW["[]Box (+ Keypoints)"] --> PICK["pickIndex (原始框)<br/>IoU ≥ 0.20 + 恒速预测"]
    PICK --> L1["L1: boxOneEuro<br/>归一化 (cx,cy,w,h) 自适应低通"]
    PICK --> KP["关键点估距 (5点瞳距/17点肩宽)<br/>+ 17点举手 0.5s PAUSED 开关"]
    L1 --> L2["L2: 施密特死区滞回<br/>horizHyst / vertHyst"]
    L1 --> TH["框高/关键点油门 + 双估距 VETO"]
    KP --> TH
    L2 --> CTRL["连续时间 PD 转向 /<br/>角速度限速二维云台"]
    TH --> L3["L3: throttleSlewLimiter<br/>+35/s, -120/s, 0 立即急停旁路"]
    CTRL --> CMD["Command (Throttle, Turn, Pitch, Yaw)"]
    L3 --> CMD
```

1. **L1 One-Euro 框滤波（`boxOneEuro`）**：在归一化 `[0,1]` 坐标上用低通后的速度 $|\hat{\dot{x}}_k|$ 动态调节截止频率 $f_c = f_{c,\min} + \beta |\hat{\dot{x}}_k|$（默认 `MinCutoff=1.2Hz`, `Beta=5.0`, `DCutoff=1.0Hz`），实现静止衰减 70%–85% 高频抖动、快动几乎零拖尾，且跨分辨率和 5–60fps 一致。
2. **L2 施密特滞回死区（`deadzoneHysteresis`）**：拆为外进入门槛 $D$ 与内退出门槛 $D_{\text{exit}} = 0.5\cdot D$（`DeadzoneHysteresis=0.5`），消除死区边界 `0 ↔ ±5` 抽搐。
3. **L3 油门斜率限幅（`throttleSlewLimiter`）**：加速 `35/s`、非零减速 `120/s`（`dt>0.5s` 夹紧不旁路），**目标 `≤0` 立即旁路归零急停**，确保 VETO / PAUSED / 近距 / 丢目标零延迟刹车。
4. **连续时间 PD 转向（[`tracker.go`](../vision/follow/tracker.go)）**：用真实 `seenDt` 做低通微分（$\tau=0.10\text{s}$），`turn = clamp(round(err*TurnGain + dErrFilt*TurnKd), ±MaxTurn)`（默认 `TurnGain=70, TurnKd=8, MaxTurn=55`）；有意不加积分项防停稳过冲。丢目标满 `LostAfter=300ms` 或多人切换目标时立即复位滤波器与微分记忆。

| 调参症状                               | 调整参数                              | 方向                              |
| -------------------------------------- | ------------------------------------- | --------------------------------- |
| 静止框仍抖 / 想关闭滤波                | `BoxFilterMinCutoff`（默认 `1.2`）    | 调小至 `0.6–0.9` / 设 `0` 关闭    |
| 快走时绿框（滤波）明显落后青框（原始） | `BoxFilterBeta`（默认 `5.0`）         | 调大至 `8.0–12.0`                 |
| 起步猛抬头 / 太肉                      | `ThrottleMaxAccelPerSec`（默认 `35`） | 调小至 `20` / 调大至 `50`         |
| 高速左右画龙 / 转向细抖                | `TurnKd`（默认 `8.0`）                | 画龙调大 `10–14` / 细抖调小 `4–6` |

---

## 5. 二维云台快内环 + 底盘串级慢外环

水平云台与差速转向属于冗余自由度，若同时直追 `horizErr` 会造成歪头直行或叠加震荡。通过 `-track-mode` 正交切换三种模式：

| 模式                   | `YawEnabled` | `ChassisFollowEnabled` | 控制策略                                                |
| ---------------------- | -----------: | ---------------------: | ------------------------------------------------------- |
| `chassis`（默认兼容）  |      `false` |                 `true` | 水平锁 90°；俯仰追 `verr`，底盘 PD 直追 `horizErr`      |
| `gimbal`（纯二维云台） |       `true` |                `false` | Pitch + Yaw 双轴居中追踪，底盘 `Throttle=0, Turn=0`     |
| `cascade`（串级协同）  |       `true` |                 `true` | **快内环**云台追图像误差 + **慢外环**底盘追云台偏角回正 |

在 `cascade` 模式下（[`tracker.go`](../vision/follow/tracker.go)）：

- **水平快内环**：以 `YawMaxDegPerSec=80°/s`（`YawGain=65, YawKd=14.0`，软限 `[10°, 170°]`）追踪 `horizErr`，云台相对车头偏角 $\theta_{\text{yaw}} = (\text{yaw}_F - 90^\circ)\cdot\text{YawSign}$。
- **底盘慢外环**：对 $\theta_{\text{yaw}}$ 过施密特死区（外 `8°` / 内 `4°`），超出后经连续时间 PD（`Kp=1.4/deg, Kd=0.20 s/deg`）回正车头；小幅转头不惊动底盘。
- **大偏角油门保护**：$|\theta_{\text{yaw}}| \ge 35^\circ$ 时油门归 0 先原地转正（保前向超声对准行进方向）；$8^\circ < |\theta_{\text{yaw}}| < 35^\circ$ 按 $\cos(\theta_{\text{yaw}})$ 平滑衰减。
- **VETO & 丢目标**：VETO 要求转向为 0、双轴未动且 $|\theta_{\text{yaw}}| < 10^\circ$；丢目标 `<300ms` 保持，`300..800ms` 停车且云台保持，`>800ms` 双轴同步平滑回 90°。

---

## 6. `CMD_STEERING_GIMBAL` 协议与 STM32 固件映射

`pkg/protocol/schema.json` 在 `DEV_STEERING (0x02)` 下定义原子双轴命令 `CMD_STEERING_GIMBAL = 0x04`：载荷 2 字节 `[pitch_u8, yaw_u8]`（`0..180°`），权限 `PERM_TUNE` + `CAP_GIMBAL`（与 ch0 前轮转向 `0x01/0x02/0x03` 严格隔离）。`edge/agent` 在 `chassis` 模式下同样发 `CMD_STEERING_GIMBAL(pitch, 90)` 避免误触 `akeman` ch0。

STM32 执行器统一收口在 [`firmware/control/gimbal.go`](../firmware/control/gimbal.go) 与 [`firmware/internal/apprun/peripherals.go`](../firmware/internal/apprun/peripherals.go)，`firmware/app/arcade` 与 `firmware/app/akeman` 两套固件均默认启用：

- **通道与限位**（[`firmware/board/board.go`](../firmware/board/board.go) `board.PCB` 与 [`firmware/app/arcade/config.go`](../firmware/app/arcade/config.go)）：俯仰 **PCA9685 ch3** `[15°, 175°]`（居中 `80°`），水平 **PCA9685 ch2** `[10°, 170°]`（`YAW_INVERT=true`，硬件输出层取反，保持逻辑角 `>90°` 向右，居中 `90°`），声呐 **ch1**，前轮转向 **ch0**（仅 `akeman`）。
- **安全平滑与回中**：10ms 主循环以 `SlewDegPerTick=2°`（200°/s）斜坡平滑推进，防止失联/急停回中时猛甩排线；RC 模式支持 PS2 十字键手控（20ms/° = 50°/s）及 `○` 一键回中；I2C1 写入通过 `i2cbus.EnterControl` 抢占 OLED DMA。