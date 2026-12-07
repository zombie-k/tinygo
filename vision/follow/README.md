# vision/follow

行人/人脸跟随的库，包名是 `follow`。设计、实现、几何原理和模型导出在 [`../README.md`](../README.md)，可插拔检测器与 UltraFace 移植详解在 [`docs/vision-pluggable-detectors.md`](../../docs/vision-pluggable-detectors.md)，底盘门控和烧录在 [`docs/person-follow.md`](../../docs/person-follow.md)。

| 路径 | 跑在哪 | 包 |
|------|--------|----|
| `vision/follow` | 笔记本 `go test`；被 `edge/agent` 与 `cmd/preview` import | `follow` |
| `vision/follow/cmd/preview` | Ubuntu PC 可视化调试工具（录像/本机相机/可选串口/3D 桥接） | `main` |
| `edge/agent`（`-vision`） | 树莓派唯一车端中枢（模式 C 独跑 / 模式 B 中继 + 视觉插件） | `main` |
| `firmware/app/follow` | STM32。差速、双轴云台、声呐舵机 | `main`（TinyGo 入口，和 `akeman` 一样） |

```bash
go test ./vision/detect/... ./vision/follow/... -count=1
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx
```

不带 `ort` 标签的测试不链接 OpenCV，也不链接 ONNX Runtime。

## 架构

库是一条单向管道，中间只交换两个类型：`Box`（原图像素里的人框）和 `Command`（这一拍的油门、转向、俯仰角）。检测不知道串口，控制律不知道模型，串口循环不知道摄像头。

```text
采集分辨率的图
    │  camera_cv.go   CaptureLatest     只在 //go:build ort
    ▼
Slot[image.Image]          容量 1，新帧盖掉旧帧
    │  infer_ort.go   Detector.Detect   只在 //go:build ort
    │  yolo.go        FillInput / Decode / NMS / MapBox   纯 Go，测试走这里
    ▼
[]Box
    │  law.go         Tracker.Update
    ▼
Command
    │  slot.go        Slot[Command]
    ▼
linkrun.go  RunLink
    │  sched.go       100ms 驾驶、俯仰变化立刻发、200ms PING
    │  linkframes.go  组已有协议帧，不新造命令号
    ▼
pkg/transport → UART → firmware/app/follow
```

`cmd/follow/main.go` 不写控制律。它按三个入口把上面的函数接起来：

| 参数 | 做什么 | 不做什么 |
|------|--------|----------|
| `-image` | 解码一张照片 → `NewDetector` → `Detect` → `NewTracker(...).Update`，打印框和 `cmd` | 不开串口，不开摄像头 |
| `-bench` | `link.Open` → `RunBench`：进 Link 后按停、直行、右转、左转各约 1 秒 | 不加载模型，不发俯仰 |
| 其余 | `runFollow`：先 `RunLink`，再加载模型和摄像头 | 见下一节 |

`-image` 退出码：有人是 0，没有合格框是 2 并打印 `no person`。

### 上车时的三条并发线

`runFollow` 把慢的事情和必须准时的事情拆开。固件超过 500ms 没有新的驾驶帧会解除武装，模型和摄像头的打开时间可能超过这个数，所以串口先跑。

```text
main 线程                         采集 goroutine              串口 goroutine
runFollow                         CaptureLatest               RunLink
  │                                 │                           │
  │ link.Open                       │                           │ enterLink
  │ go RunLink ───────────────────────────────────────────────► │   Mode(3) → Arm(1) → Drive(0,0)
  │ NewDetector（可能很慢）          │                           │   之后每圈 Send 当前 Slot
  │ go CaptureLatest ──────────────►│ OpenVideoCapture          │
  │                                 │ 读到一帧就 Store          │
  │ 循环：                          │                           │
  │   frames.Load                   │                           │
  │   det.Detect                    │                           │
  │   分辨率变了就新建 Tracker       │                           │
  │   tr.Update → latest.Store ─────────────────────────────────►│ Load 后按 sched 决定发不发
```

两个槽都是 `Slot[T]`：互斥锁保护的一份最新值，没有队列。检测比 100ms 慢时，串口继续发上一份 `Command`，不会把过期指令排成队。采集比检测快时，旧图像直接被盖掉。视觉循环只 `Store`，不调用 `Send`。串口的读和写只在 `RunLink` 那一个 goroutine 里。

`Tracker` 记着上一拍指令和当前俯仰角。分辨率一变就丢掉它新建，因为 `Params.FrameW/FrameH` 是采集分辨率，不是模型的 320。

Ctrl+C 取消 `context`。`RunLink` 和 `RunBench` 在退出时走 `sendStop`：驾驶 0,0，急停，解除武装，回到手动。

### 一张图怎么变成框

`yolo.go` 不碰 ONNX Runtime，测试直接喂张量和 `image.Image`。`infer_ort.go` 的 `Detect` 把库接上：

1. `FillInput`：短边比例缩放进 320×320，多出来的边填 114/255，排成 NCHW、RGB、0..1。
2. `sess.Run`：输入名缺省 `images`，输出名缺省 `output0`。只接受 `[1,84,2100]` 或 `[1,2100,84]`。
3. 锚点在前时 `ToChannelsFirst` 转成通道优先。
4. `DecodeYOLOv8`：前 4 通道是 cx,cy,w,h，通道 4 是 COCO person。分数低于 0.45 丢掉。
5. `NMS`：IoU 大于 0.45 的较低分框丢掉。
6. `MapBox`：去掉灰边、除掉缩放，框回到采集分辨率。控制律只看这套坐标。

### 一拍指令怎么算

`law.go` 的 `Tracker.Update`：

1. `pick`：分数 ≥ 0.45，框高 ≥ 画面 8%。剩下的先比面积，再比谁更靠近水平中心，再比分数。
2. 没有合格框时走 `lost`：从未见到人则油门、转向为 0，俯仰停在前视。见过之后，300ms 内沿用上一拍油门和转向；满 300ms 两者归零；俯仰再保持 500ms，然后每拍最多 2° 回到 90°。水平不搜索。
3. 有人时 `commandFor`：水平误差 × 70 得到转向，夹在 ±55，死区 0.06。框高决定油门，近了（框高 ≥ 画面 55%）是 0，远了（≤ 18%）封顶 25，跟随不发倒车。
4. `trackPitch` 把躯干中心往画面垂直中央带，每拍最多 2°。只有转向已经是 0、并且这一拍俯仰没有动，`distancesDisagree` 才允许把油门改成 0。两种距离差过 40% 就停：俯仰距离是 `(镜头高度 − 躯干中心高度) / tan(俯角)`，框高距离是针孔模型。贴着水平（俯角不到 5°）时不核对。

### 一拍指令怎么上串口

`linkframes.go` 只组帧：

- `StartupFrames`：`Mode(Link)` → `Arm(1)` → `Drive(0,0)`。前三帧在 `enterLink` 里用 `Request`，等 OK。
- 稳态用 `Send`，不等响应。`ShouldSendDrive`：满 100ms，或油门、转向变了，立刻发。只有俯仰变了不刷新驾驶计时。PING 每 200ms 一次，也不刷新这 500ms。
- `PitchFrame`：已有的 `DEV_STEERING` / `CMD_STEERING_ANGLE`，通道 0，0..180。在 `firmware/app/follow` 里这是云台俯仰。`akeman` 里同一条命令仍是前轮，两套固件不能烧错。水平舵机不在这帧里。
- `StopFrames`：`Drive(0,0)` → 急停 → 解除武装 → 手动。

`drain` 顺手读遥测。mode 不是 Link、未武装，或 failsafe（flags bit7）时 `LinkBroken` 为真，跟随停止发非零油门。超声距离只打印。没收到遥测不算断开。

## 文件

| 文件 / 子包 | 构建标签 | 职责 |
|------|----------|------|
| `types.go` | 无 | `Box`/`RawFrame`/`TargetProfile` 别名、`TrackMode`（`chassis`/`gimbal`/`cascade`）、`Command`、`Decision` |
| `params.go` | 无 | `Params`、行人/人脸几何预设与三模式配置 |
| `filter.go` | 无 | 三层防抖滤波：One-Euro 框滤波、施密特死区滞回、油门斜率限幅 |
| `geometry.go` | 无 | 单目双估距、IoU 连续性锁存与恒速预测 |
| `tracker.go` | 无 | `Tracker` 状态机、二维云台快内环与底盘串级慢外环 |
| `sched.go` | 无 | 100ms 驾驶/云台节拍与 200ms 探活判定（零协议/串口依赖） |
| `bridge/` | 无 | PC 调试用 WebSocket/SSE/JSON 3D 仿真桥接服务 |
| `cmd/preview/` | `ort` | PC 可视化调试入口（`detect` + `capture` + `follow` + `follow/bridge` + 可选串口/UDP） |

> 检测插件在 [`../detect/`](../detect/)，通用采图与三缓冲在 [`../capture/`](../capture/)，ONNX 权重在 [`../models/`](../models/)。详见 [`docs/vision-pluggable-detectors.md`](../../docs/vision-pluggable-detectors.md)、[`docs/vision-tracking-filter.md`](../../docs/vision-tracking-filter.md) 与 [`docs/vision-2d-gimbal-cascade.md`](../../docs/vision-2d-gimbal-cascade.md)。

`DefaultCamera` 在 `camera_cv.go`：640×480、15fps、BGR，`appsink` 的 `drop=true max-buffers=1`。管道打不开时用 `-camera 0`。
