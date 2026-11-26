# 视觉跟随

树莓派看见人，算出油门、转向和俯仰角，按已有串口协议发给 `firmware/app/follow`。这个目录只讲视觉这一侧：怎么设计、代码怎么接、几何原理，以及模型怎么导出。底盘门控、烧录和实车步骤在 [`docs/person-follow.md`](../docs/person-follow.md)。

包在 `vision/follow`（`package follow`）。树莓派进程在 `vision/follow/cmd/follow`。权重放在 `vision/follow/models/`，`*.onnx` 不进 git。

## 设计

三条线分开，不要合成一个 `package main`：

| 路径 | 跑在哪 | 包 |
|------|--------|----|
| `vision/follow` | 笔记本 `go test`，也被树莓派进程 import | `follow` |
| `vision/follow/cmd/follow` | 树莓派。OpenCV 采集，ONNX Runtime 推理 | `main`，构建标签 `ort` |
| `firmware/app/follow` | STM32。差速、俯仰、水平锁中 | `main`（TinyGo 入口） |

图像不进 STM32。视觉侧不新造命令号，不改 `akeman` / `arcade` / `tt`。水平舵机由固件锁在中位，这里不发水平角。

库是一条单向管道。检测、控制律、串口互不知道对方的设备：

```text
采集分辨率的图
    │  camera_cv.go   CaptureLatest          只在 ort
    ▼
Slot[image.Image]          容量 1，新帧盖掉旧帧
    │  infer_ort.go   Detector.Detect        只在 ort
    │  yolo.go        FillInput / 解码 / NMS / MapBox
    ▼
[]Box                      原图像素，左上角 + 宽高
    │  law.go         Tracker.Update
    ▼
Command                    油门、转向、俯仰角
    │  Slot[Command]
    ▼
linkrun.go  RunLink
    │  sched.go       100ms 驾驶、俯仰变化立刻发、200ms PING
    │  linkframes.go  组已有协议帧
    ▼
host/link → UART → firmware/app/follow
```

`Slot` 只有一份最新值。检测比 100ms 慢时，串口继续发上一份指令，不把旧指令排成队。采集比检测快时，旧图像直接被盖掉。

上车时三条线同时跑。固件超过 500ms 没有新的驾驶帧会解除武装，打开模型和摄像头可能超过这个时间，所以串口先启动：

```text
main                              采集                         串口
runFollow                         CaptureLatest                RunLink
  link.Open                                                    enterLink
  go RunLink ───────────────────────────────────────────────►  Mode(3) → Arm(1) → Drive(0,0)
  NewDetector                                                  之后每圈 Send 槽里的最新 Command
  go CaptureLatest ────────────────► 读到一帧就 Store
  循环：Load 图 → Detect → Update → Store Command ───────────► Load
```

视觉循环只 `Store`，不调用 `Send`。串口的读和写只在 `RunLink` 里。Ctrl+C 取消 `context`，退出时 `sendStop`：驾驶 0,0，急停，解除武装，回到手动。

`cmd/follow` 自己不写控制律，只接三个入口：

| 参数 | 做什么 | 不做什么 |
|------|--------|----------|
| `-image` | 一张照片 → 检测 → 一拍 `Update`，打印框和 `cmd` | 不开串口，不开摄像头 |
| `-bench` | 进 Link 后停、直行、右转、左转各约 1 秒，油门 20 | 不加载模型，不发俯仰 |
| 其余 | `runFollow` | 见上图 |

`-image` 有合格的人时退出码 0，没有时退出码 2 并打印 `no person`。

## 实现

| 文件 | 构建标签 | 职责 |
|------|----------|------|
| `law.go` | 无 | `Box`、`Command`、`Params`、`Tracker` |
| `yolo.go` | 无 | letterbox、解码、NMS、映回原图。测试喂张量，不加载模型 |
| `slot.go` | 无 | 容量为 1 的最新值 |
| `sched.go` | 无 | 驾驶 / 俯仰 / PING 该不该发 |
| `linkframes.go` | 无 | 启动三帧、停止四帧、俯仰帧 |
| `linkrun.go` | 无 | `RunLink`、`RunBench`、读遥测、停机 |
| `infer_ort.go` | `ort` | 加载 `libonnxruntime.so`，调用 `yolo.go` |
| `camera_cv.go` | `ort` | GStreamer 或设备号。BGR 拷成 RGBA，因为下一拍 `Read` 会覆写同一块 Mat |
| `cmd/follow/main.go` | `ort` | 三个命令行入口 |

`Detect` 的顺序：

1. `FillInput`：短边等比放进 320×320，多出来的边填 114/255，排成 NCHW、RGB、0..1。
2. `sess.Run`。线程数 4。输入名缺省 `images`，输出名缺省 `output0`。
3. 输出是 `[1,2100,84]` 时先 `ToChannelsFirst`。只接受 84 通道、2100 个锚点。
4. `DecodeYOLOv8`：前 4 通道 cx,cy,w,h，通道 4 是 COCO person。分数低于 0.45 丢掉。
5. `NMS`：IoU 大于 0.45 的较低分框丢掉。NMS 在 Go 里做，不编进 ONNX。
6. `MapBox`：去掉灰边、除掉缩放，框回到采集分辨率。控制律只用这套坐标，不用模型的 320。

分辨率变了就新建 `Tracker`。它记着上一拍指令和当前俯仰角，目标角不能只从当前这一帧重算，因为每拍最多转 2°。

串口：

- 启动：`Mode(Link)` → `Arm(1)` → `Drive(0,0)`，用 `Request` 等 OK。
- 稳态：`Send`，不等响应。满 100ms，或油门、转向变了，立刻发驾驶帧。只有俯仰变了不刷新这 500ms。PING 每 200ms 一次，也不刷新。
- 俯仰：已有的 `DEV_STEERING` / `CMD_STEERING_ANGLE`，通道 0，0..180。在 `firmware/app/follow` 里这是云台俯仰。`akeman` 里同一条命令仍是前轮，两套固件不能烧错。
- 遥测里 mode 不是 Link、未武装，或 failsafe（flags bit7）时停止发非零油门。没收到遥测不算断开。超声距离只打印。

默认采集管道在 `DefaultCamera`：640×480、15fps、BGR，`appsink drop=true max-buffers=1`。管道打不开时用 `-camera 0`。

## 原理

### 水平误差收成 −1..1

`horizontalErr` 每一帧做一次除法，把像素差收成半幅画面的比例。640 宽时画面中心在 320，半幅也是 320：

```text
误差 = (人框中心 x − 320) / 320
```

人在正中是 0，中心贴在右边缘是 +1，左边缘是 −1。框已经部分出画、中心落在画面外时，夹回 ±1：再偏也没有更多画面可转。

除数用半幅，是为了让 ±1 表示「人还在画面里时能偏到的两头」。`TurnGain` 和 `Deadzone` 因此不用跟着分辨率改。默认 `TurnGain` 70：误差 +1 算出 70，再被 `MaxTurn` 55 截断。绝对值小于 `Deadzone` 0.06（大约半幅的 6%）时转向记 0。右为正，左轮更快。

垂直误差用同一套 −1..1。`PitchGain` 40 表示满幅想转 40°，再被 `PitchStep` 截成每拍最多 2°。

### 油门看框高

框高除以画面高，没有单位：

- ≥ 0.55：人太近，油门 0，不倒车。
- ≤ 0.18：油门封顶 25。
- 介于两者：线性插值。
- 框高不到画面的 8%，或分数低于 0.45：这个框丢掉，不当成很远的人打满油门。

多人时先比面积，再比谁更靠近水平中心，再比分数。

### 俯仰距离

`pitchDistanceMM` 返回镜头正前方的地面距离，单位毫米。它假设云台已经盯住框的中心。

```text
俯角 = (舵机角 − 水平角) × PitchSign
前方距离 = (镜头高 − 躯干中心高) / tan(俯角)
```

`PitchSign` 为 +1 时，舵机读数变大是低头。镜头在 200 mm、框中心在 850 mm、舵机 77°（水平是 90°）时，俯角是 −13°，表示抬头：

```text
前方距离 = (200 − 850) / tan(−13°) = 2815 mm
```

分子、分母都是负的，商是沿地面量到瞄准点正下方的距离，不是视线的斜边。俯角绝对值小于 5° 时返回「不能用」：视线几乎水平，`tan` 接近 0，距离会乱跳。结果 ≤ 0 或不是有限数时同样不能用。

### 框是全身，两个高度要是同一个框

YOLOv8n 的 COCO 第 0 类 `person` 是全身矩形，不是躯干检测器。人完整站在画面里时，框从脚到头，`b.Y + b.H/2` 大约在身高的一半。这时：

```text
TorsoCenterMM = PersonHeightMM / 2
```

`PersonHeightMM` 是框的真实高度，给框高距离用。`TorsoCenterMM` 是这个框的中心离地高度，给俯仰距离用。`DefaultParams` 里身高 1700 mm，框中心是它的一半，850 mm。人被画面裁掉或腿被挡住时，框只包住看得见的一段，中心不再等于人身高的一半，这时两个数要按实际的框改。

框高距离不看云台。垂直视场默认 67°（Camera Module 3 Wide 的初值），画面高 480 时焦距约 363 px：

```text
框高距离 = 身高 × 焦距 / 框高像素
```

### 两种距离不一致就停

`distancesDisagree` 只在两件事同时成立时参与：这一拍转向已经是 0，并且俯仰没有再动。云台还在转时，舵机角是中间读数，不能当距离。

```text
相对差 = |俯仰距离 − 框高距离| / 框高距离
```

相对差大于 0.40 时，这一拍油门收成 0。任一路距离不能用时不否决，油门仍按框高算。同一抬头 13°、俯仰距离 2815 mm 时：框高 219 px 的框高距离也约 2815 mm，油门保留；框高 86 px 时框高距离约 7134 mm，相对差 61%，油门归零。

### 人消失

- 不到 300ms：沿用上一拍油门和转向，跨过单个丢帧。
- 满 300ms：油门和转向归零。边界取等号就停。
- 俯仰再保持 500ms，然后每拍最多 2° 回到前视 90°。
- 水平不搜索。从未见到人时，油门和转向是 0，俯仰停在前视。

## 方法

### 导出模型

本机已经导出过一次。克隆在 `/home/kekys/github/ultralytics`，权重是该目录里的 `yolov8n.pt`。解释器用 conda 环境 `yolo`（Ultralytics 8.3.241，它的包指向这份克隆）。

在仓库根执行：

```bash
/home/kekys/.conda/envs/yolo/bin/python - <<'PY'
from ultralytics import YOLO
print(YOLO("/home/kekys/github/ultralytics/yolov8n.pt").export(
    format="onnx",
    imgsz=320,
    opset=12,
    dynamic=False,
    nms=False,
    half=False,
))
PY
cp /home/kekys/github/ultralytics/yolov8n.onnx vision/follow/models/yolov8n-320.onnx
```

这几个参数各自卡住解码器的假设：

| 参数 | 原因 |
|------|------|
| `imgsz=320` | 锚点是 40×40 + 20×20 + 10×10 = 2100。换尺寸就要改 `infer_ort.go` 里的 `yoloAnc` 和测试 |
| `opset=12` | 与文档和 `onnxruntime_go` v1.21.0 的用法一致 |
| `dynamic=False` | 形状必须是具体数字。某一维是 −1 时 `yoloLayout` 直接拒绝 |
| `nms=False` | NMS 在 `yolo.go`。把 NMS 编进 ONNX 后输出不再是 84×2100 |
| `half=False` | Go 侧张量是 float32 |

导出后核对名字和形状。下面这份就是 2026-11-26 导出的结果：

```text
opset 12
images   [1, 3, 320, 320]
output0  [1, 84, 2100]
```

`[1,2100,84]` 也能用，检测时会转成通道优先。84 的前 4 个通道是框，第 5 个是 person。文件约 13 MB，落在 `vision/follow/models/yolov8n-320.onnx`。

### 测试和静态图

```bash
go test ./vision/follow/ ./firmware/app/follow/ -count=1
```

这条不链接 OpenCV，也不链接 ONNX Runtime。

运行库放在 `lib/onnxruntime/`，版本 1.22.0，和 `onnxruntime_go` v1.21.0 一起用。不传 `-ort` 时按本机架构选：

| 系统 | 文件 |
|------|------|
| Linux x64 | `lib/onnxruntime/libonnxruntime_x64.so.1.22.0` |
| Linux aarch64（树莓派） | `lib/onnxruntime/libonnxruntime_aarch64.so.1.22.0` |
| Windows x64 | `lib/onnxruntime/onnxruntime.dll` |

从仓库根运行。`-tags ort` 会编进 gocv v0.35.0，它对着本机 OpenCV 4.8。树莓派上的 OpenCV 若比 4.8 新，升 gocv，不要为了 DNN 重编 OpenCV。

```bash
go run -tags ort ./vision/follow/cmd/follow -image 照片.jpg \
  -model vision/follow/models/yolov8n-320.onnx
```

有人时先打 `person x=… y=… w=… h=… score=…`，再打 `cmd throttle=… turn=… pitch=…`，并在照片旁边写出 `1.boxes.jpg` 这种带检测框和分数的图。人在画面右半边时 `turn` 必须大于 0。

换别的 `.so` 时用 `-ort` 盖掉默认路径。不要用 Python 自带的 1.26，也不要用 GPU 包。

### 架空和上车

轮子离地、人不要站在车前：

```bash
go run -tags ort ./vision/follow/cmd/follow -bench -port /dev/serial0 -baud 115200
```

方向确认之后才把人放进镜头，仍然先离地：

```bash
go run -tags ort ./vision/follow/cmd/follow -port /dev/serial0 -baud 115200 \
  -model vision/follow/models/yolov8n-320.onnx
```

烧录只烧 `firmware/app/follow`。超声、红外门控和水平锁中不在这个目录里，见 `docs/person-follow.md`。
