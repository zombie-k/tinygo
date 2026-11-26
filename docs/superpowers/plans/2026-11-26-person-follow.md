# 行人跟随 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用树莓派 CSI 摄像头检测人（不识别身份），差速小车慢速跟随。云台有两个自由度，本期只动俯仰，水平锁在中位。

**Architecture:** 树莓派跑检测和控制律，发送现有 `CMD_CHASSIS_DRIVE`，并发送俯仰舵机目标角。STM32 跑新建的差速固件（组装现有电机与舵机驱动，不改 akeman），负责 10ms 环、超声/IR 前进门控和 Link 超时停车。笔记本只做纯 Go 测试、静态图片检测和帧率测量。

## 最终决策

下文若与本节冲突，以本节为准。

- 底盘用差速，新建固件组装现有驱动。`akeman`、`arcade`、`tt` 保持原样。
- 摄像头装在两自由度云台上。水平舵机本期始终发中位脉宽，通道留着。俯仰舵机工作。
- 转向只来自人框中心相对画面中心的水平误差。
- 油门主要由框高决定。俯仰在已经对准、且不在转动时，用 `(摄像头高度 − 躯干高度) / tan(俯仰角)` 辅助距离；与框高差得过大则油门归零。
- 不用舵机角速度开车。
- 检测帧率以树莓派实测为准。公开的 6fps 只是 YOLOv8n ONNX、输入 320、只算推理的基准，不是本机整条链路。测到中位数之前，俯仰每帧只走一个小角度。
- 人丢失约 300ms：油门和转向归零。俯仰保持最后角度一小段时间，再回到标定时的前视角度。水平保持中位，不做搜索。
- ESP32-S3 本期不用。图像不进 STM32。不做 SLAM。

**Tech Stack:** Go module `github.com/zombie-k/tinygo`（`go 1.25.1`），`pkg/protocol` + `host/link`，cgo ONNX Runtime（`github.com/yalue/onnxruntime_go`）加载 YOLOv8n 320。控制律无 cgo。

**Spec:** 无独立规格文件。本计划就是规格。数字和函数名以本文件所引的源码为准。

## Global Constraints

- 图像不进 STM32。树莓派只发已有帧，不新造串口协议。
- 底盘指令是 `DEV_CHASSIS`（`0x01`）+ `CMD_CHASSIS_DRIVE`（`0x01`）。`PAYLOAD[0]` 为 throttle int8，`PAYLOAD[1]` 为 turn int8。线上范围按 `firmware/comm/commander.go` 的注释与 `host/link.DriveFrame` 使用 `-100..100`；`control.Clamp100` 会再夹紧。跟随程序自己先夹到油门 `0..25`、转向 `-55..55`。
- 车必须处于 Link（`MODE_LINK = 3`）且已武装，`CMD_CHASSIS_DRIVE` 才被接受。未武装时固件回 `RESULT_NOT_ARMED`（5），但仍刷新链路计时。
- `firmware/akeman/config.go` 的 `LinkTimeoutMs` 是 **500**。`control.UpdateSafety` 的判断是 `nowMs - max(LastDriveMs, LinkStartMs) > 500` 才失联。等于 500 尚未触发。
- 刷新这条计时的赋值点只有：格式正确的 `CMD_CHASSIS_DRIVE` / `CMD_CHASSIS_WHEEL`（权限拒绝也刷新）、`SetMode(Link)`、`SetReady(1)`。`Stop` 在 Link 中改写 `LinkStartMs`。`CMD_SYSTEM_PING` 在 `commander.system` 里只回 `RESULT_OK`，不写 `lastDriveMs`。`commands.go` 里「心跳用于保持 Link」那句注释不能当实现。
- 多人只跟面积最大的框。框中心相对画面中心的水平误差决定 turn。框高是远近代理：越高越近则减油门，越矮则加油门，油门封顶 25。连续 300ms 没有合格的人则 throttle=0 且 turn=0。
- 单目没有真实距离。超声/IR 的停车门控留在 STM32，不搬到树莓派，也不要切到 `MODE_AUTO` 去借用避障转向。
- 底盘是差速。人走在车头前方。跟随速度慢。
- 控制律、框选择、YOLO 解码、发送节拍都是纯 Go，`go test` 不链接 ONNX Runtime。推理文件带 `//go:build ort`。
- 本期不用 ESP32-S3：不进控制环，不转发串口，不跑检测，不驱动电机。
- 不引入 SLAM、建图、Nav2、micro-ROS、RTAB-Map、人脸识别。
- 实现者按任务提交。撰写本计划时不改业务代码、不提交。

## Review Focus

下面五件事最容易在真车上伤人。每条都有对应测试或架空检查项。

1. 只发 PING、停发 DRIVE 时，操作员会以为 Link 还活着。500ms 后固件解除武装并停车。节拍测试锁定 DRIVE 周期；架空检查要亲眼看到这一点。
2. 画面里又高又瘦的人，和又矮又宽的人同时出现时，跟面积（宽×高）最大的那个，不跟更高的那个。
3. 大约 8fps 时丢一帧（约 125ms）必须沿用上一拍油门；满 300ms 必须变成 0。差 1ms 也要测。
4. 声呐读数正好 350mm 时前进油门保持（`ObstacleDistThresholdMM` 的比较是严格小于，配置注释写明等于阈值仍可通行）。349mm 把正油门打成 0。
5. 人在画面右半边时 turn 必须为正。差速混控 `ArcadeMix` 规定 `turn > 0` 时左轮更快，车向右转。

---

## 1. 目标、架构与技术选型

### 目标

云台上的摄像头看见人。差速车以很低的速度把人保持在画面水平中央，距离保持在「框高」对应的一段范围内。俯仰只帮助判断远近。人停下或走得太近，车停。人离开画面约 0.3s，油门和转向归零。近处障碍由 STM32 把前进油门收掉，树莓派不负责绕开。

### 三块机器各自做什么

树莓派 4B 用已经编译好的 OpenCV 采集 CSI 画面，跑 YOLOv8n，用纯 Go 控制律算出 throttle、turn 和俯仰目标。底盘按 100ms 调用已有的 `link.DriveFrame` 发给 STM32。检测慢的时候，发送循环继续用上一拍指令，不等推理返回。

STM32F103C8T6 跑新建的差速固件，组装现有电机与舵机驱动。它跑 10ms 主循环，把 DRIVE 的 throttle/turn 经 `ArcadeMix` 做成左右轮速，锁存最后一条驾驶命令，并在超过 500ms 没有新的驾驶帧时解除武装、回到 Manual、输出清零。超声和双 IR 仍由这块板采样，前进门控写在这套新固件自己的 Link 路径里。水平舵机固定在中位。俯仰舵机执行树莓派发来的目标角。`akeman`、`arcade`、`tt` 不改、不烧录。

笔记本 Ubuntu 编译并运行 `go test ./vision/follow/`，以及用 `-image` 对一张静态照片打出人框。上车推理只在树莓派上进行。

ESP32-S3 开发板本期不用。

### 硬件怎么买、怎么装

摄像头买下面二者之一，接口必须是树莓派 4 的 15 针 CSI，不要买 22 针（那是 Pi 5 / Zero 的排线）：

- 首选 Camera Module 3 Wide（IMX708，视场更宽，车一转弯人不容易出画）。Module 3 标准视场也可以。
- 预算有限买 Camera Module v2（IMX219，定焦）。大约 1m 以外清楚，贴到镜头前会糊。

不要买 NoIR 版本。跟随用可见光。

摄像头装在两自由度云台上，云台装在车身上，不装在轮子上。水平舵机本期始终在中位，不用它把人拉回画面中央，转向只靠差速。俯仰舵机跟踪躯干，使躯干靠近画面垂直中央。CSI 排线短且硬，俯仰行程保持小。人丢失后俯仰先停在最后角度一小段时间，再回到标定时的前视角度。水平保持中位，不做搜索。

树莓派单独用 5V/3A 电源（USB-C），不要从 STM32 板的小稳压上取摄像头电流。树莓派 GND 与 STM32 GND 接在一起。UART 是 3.3V：STM32 UART1 TX（PA9）接树莓派 RX（GPIO15，物理引脚 10），STM32 RX（PA10）接树莓派 TX（GPIO14，物理引脚 8）。不要把 5V 串口接到 PA10。波特率 115200 8N1，与现有固件以及 `host/pi4b` 的默认值一致。树莓派端口默认 `/dev/serial0`。若板载蓝牙占用了 PL011，改用 USB 转 3.3V TTL，程序用 `-port /dev/ttyUSB0`，线序仍是 TX/RX 交叉加共地。

新固件启动时把超声舵机摆到正前方并保持。跟随期间不发 `CMD_SONAR_SET_SERVO`。正前方这一路才是前进门控要用的。

### 为什么选 ONNX Runtime，以及帧率

推理用 `github.com/yalue/onnxruntime_go`（cgo）加载 Ultralytics YOLOv8n 导出的 ONNX，输入 `1×3×320×320`。官方示例就是这条路径：`ort.SetSharedLibraryPath` → `ort.InitializeEnvironment` → `ort.NewAdvancedSession`，输入名 `images`，输出名 `output0`，输出形状在 640 输入时是 `[1, 84, 8400]`。本计划把输入改成 320，对应锚点数 `40×40 + 20×20 + 10×10 = 2100`，输出形状是 `[1, 84, 2100]`。共享库必须和 `onnxruntime_go` 的 README 里写的 ONNX Runtime 版本号一致：笔记本用 `linux-x64` 包里的 `libonnxruntime.so`，树莓派用 `linux-aarch64` 包。不要用 GPU 包。该绑定的作者确认在 aarch64 Linux 上用过。

推理仍用 ONNX Runtime，不用 OpenCV DNN。树莓派上的 OpenCV 已经编译过，采集和 letterbox 用它，不必再为了躲开编译去走 MJPEG 管道。OpenCV 编好不会让 YOLOv8n 变快，CPU 上的 DNN 模块通常也不比这份 ORT 更快。gocv 只需对着已有的 OpenCV 编一次绑定。

帧率以公开实测为准，不要写成「Pi 4 能跑 8fps」这种保证。2026 年一份树莓派 4B（4GB、有散热）的 YOLOv8n 基准里，ONNX、输入 320、只计推理，是 163ms，约 6.1fps；同表 NCNN 约 7.2fps，但 NCNN 不在本计划允许的绑定里。出处：<https://github.com/Star7-Github/yolov8n-rpi4b-benchmark>。加上 letterbox 和 NMS 还会再慢一点。

因此验收是：树莓派上连续推理的中位数 ≤ 200ms（大约 5fps 或更快）。设计目标靠近 8fps；测出来是 6fps 也继续用这一个模型，不换协议。慢速跟随吃得下 6fps，因为油门封顶只有满量程的 25%，人又走在车头前方。发送循环固定 100ms，跟检测帧率拆开。若中位数明显差于 200ms，先确认线程数是 4、输入确实是 320、进程没有在交换分区里抖，再考虑换一份同结构的更小 ONNX。换模型必须改 `DecodeYOLOv8` 的测试，不能只换文件。

采集用树莓派上已经编好的 OpenCV：CSI → BGR，再 letterbox 到 320。只保留最新一帧。先用 `rpicam-hello --timeout 1000` 确认 CSI 有画面。

### 现有 Link 够不够

底盘指令不用新协议。`host/link` 已有 `Open`、`Send`、`Request`、`Poll`、`DriveFrame`、`ModeFrame`、`ArmFrame`、`PingFrame`、`StopFrame`。`firmware/comm` 的 `chassis` 把两个字节收成 `int8` 再放进 `HostInput.Throttle/Turn`。新固件在 `DriveSet` 时做 `Clamp100`，再用现有 `ArcadeMix` 得到左右轮速。跟随程序不发 `CMD_CHASSIS_WHEEL`。

俯仰不在 DRIVE 里。DRIVE 只有油门和转向。俯仰目标只由新固件执行，不改 `akeman` 里 `CMD_STEERING_*` 对前轮舵机的含义，也不改 `pkg/protocol` 已有命令号。水平中位由新固件自己保持。树莓派不用舵机角速度开车。

Link 里的油门是速度百分比本身，不乘 `st.Level`。手动模式才是 `RY * Level / 100`。跟随不需要先把 PS2 速度档拨上去。`cfg.Speed.Enabled == true` 时，这个百分比是编码器速度环的目标（相对 `MaxPulsesL/R`，默认 370 脉冲/50ms），不是直接的 PWM。油门 25 表示「标定满速的 25%」。

`akeman`、`arcade`、`tt` 共用的 `updateLink` 今天不读 `in.IRLeft`、`in.IRRight`、`in.SonarMM`。前向 IR 限速只写在 `updateManual`（超过 `IRThrottleLimit` 30 就收到 30，倒车不限）。声呐避障转向只写在 `updateAuto`。本期不改 `firmware/control/link.go`。前进门控写在新固件自己的 Link 路径里：跟随油门封顶 25，低于 IR 的 30，因此 IR 钳位在封顶被调高之前通常先不会触发；声呐小于 350mm 时左右轮都输出 0，不用剩余的 turn 原地转向，等于 350 仍可通行。IR 钳位仍然加上，和手动模式同一条规则。倒车不进这道门。跟随程序不发倒车，也不切到 `MODE_AUTO`。

## 2. 文件清单

模块路径 `github.com/zombie-k/tinygo`。跟随程序放在与 `host` 平级的 `vision/follow`，直接 import `pkg/protocol` 和 `host/link`。`host` 只放上位机（`desktop`、`ioctl`、`pi4b`、`gamepad`）。摄像头、检测和控制律不进 `host`。

| 文件 | 职责 |
| --- | --- |
| `vision/follow/law.go` | 纯控制律：`Params`、`Box`、`Command`、`Tracker` |
| `vision/follow/law_test.go` | 控制律表驱动测试 |
| `vision/follow/yolo.go` | letterbox、NCHW 填充、YOLOv8 解码、NMS、框映射回原图。无 cgo |
| `vision/follow/yolo_test.go` | 假张量和假图像素 |
| `vision/follow/slot.go` | 容量为 1 的最新值槽，满了就覆盖 |
| `vision/follow/slot_test.go` | 连续 Store 两次，Load 到的是第二份 |
| `vision/follow/sched.go` | `DrivePeriod`、`PingPeriod`、何时该发 DRIVE / PING |
| `vision/follow/sched_test.go` | 周期必须短于 500ms，指令变化要立刻发 |
| `vision/follow/linkframes.go` | `StartupFrames`、`StopFrames`，只组帧，不打开串口 |
| `vision/follow/linkframes_test.go` | 字节级核对 DEV/CMD/PAYLOAD |
| `vision/follow/linkrun.go` | 打开后的进 Link、武装、100ms 发送、Poll 排空。使用真实 `*link.Conn` |
| `vision/follow/infer_ort.go` | `//go:build ort`。ORT 会话与 `Detect` |
| `vision/follow/main.go` | `//go:build ort`。`-image` 或摄像头 + 串口 |
| `vision/follow/models/.gitignore` | 内容为 `*.onnx`。权重不进 git |

固件本期新建差速入口，组装现有驱动。不改 `pkg/protocol`、`firmware/comm`、`firmware/control/link.go`，也不改 `akeman`、`arcade`、`tt`。

控制律、相机、串口的边界：`Tracker.Update` 的入参只有时刻和框，不知道相机和串口。`Detect` 只返回 `[]Box`（原图像素）。`RunLink` 只读 `Slot[Command]`，不读图像。`main` 负责把三者接上。

### 接口（后面的任务都用这些名字）

```go
type Box struct {
    X, Y, W, H float64 // 原图像素，左上角 + 宽高
    Score      float64
}

type Command struct {
    Throttle int8
    Turn     int8
    Seen     bool // 这一拍有合格的人
}

type Params struct {
    FrameW, FrameH float64
    MaxThrottle    int8          // 25
    MaxTurn        int8          // 55
    TurnGain       float64       // 70
    Deadzone       float64       // 0.06
    NearHeight     float64       // 0.55
    FarHeight      float64       // 0.18
    MinHeight      float64       // 0.08
    MinScore       float64       // 0.45
    LostAfter      time.Duration // 300ms
}

func DefaultParams(frameW, frameH float64) Params
func NewTracker(p Params) *Tracker
func (tr *Tracker) Update(now time.Time, boxes []Box) Command

// Slot 保存一份最新值，后写入的覆盖先写入的。零值可用。
type Slot[T any] struct {
    // 互斥锁、值、是否写过。字段不导出。
}

func (s *Slot[T]) Store(v T)
func (s *Slot[T]) Load() (T, bool)

func LetterboxParams(srcW, srcH, dst int) (scale, padX, padY float64)
func FillInput(img image.Image, dst []float32, dstSize int) (scale, padX, padY float64)
func DecodeYOLOv8(data []float32, anchors int, minScore float64) []Box
func NMS(boxes []Box, iouThresh float64) []Box
func MapBox(b Box, scale, padX, padY float64) Box

func ShouldSendDrive(prev, next Command, sinceDrive time.Duration) bool
func ShouldSendPing(sincePing time.Duration) bool

func StartupFrames(nextSeq func() uint8) []protocol.Frame
func StopFrames(nextSeq func() uint8) []protocol.Frame

func NewDetector(modelPath, sharedLib string) (*Detector, error)
func (d *Detector) Detect(img image.Image) ([]Box, error)
func (d *Detector) Close() error

func RunLink(ctx context.Context, conn *link.Conn, latest *Slot[Command]) error
func RunBench(ctx context.Context, conn *link.Conn) error
```

`DecodeYOLOv8` 吃的是 320 空间里的中心点框，返回的 `Box` 也在 320 空间（左上角宽高）。`MapBox` 再变回原图。`Tracker` 只看原图坐标。

## 3. 控制律

`DefaultParams` 的数固定为上一节结构体注释里的值。`FrameW/FrameH` 用采集分辨率 640×480，不是模型的 320。框必须先 `MapBox`。

选框，按这个顺序：

1. 丢掉 `Score < MinScore`（0.45）的框。
2. 丢掉 `H/FrameH < MinHeight`（0.08）的框。太小的框若当成「很远」会把油门打满。
3. 在剩下的里面取 `W*H` 最大。面积相等时，取水平中心离画面中心更近的。仍相等时，取 `Score` 更高的。再相等时，取切片里更靠前的。
4. 一个都不剩，这一拍没有人。

水平误差，右为正：

```text
cx  = X + W/2
err = (cx - FrameW/2) / (FrameW/2)
err 夹到 [-1, 1]
|err| < Deadzone（0.06）时，err = 0
turn = clamp(round(err * TurnGain), -MaxTurn, MaxTurn)
```

`round` 用 `math.Round`（一半远离 0）。`TurnGain` 70 在 `|err| = 1` 时得到 70，再被 `MaxTurn` 55 截断。`|err| = 0.2` 时 turn = 14。不要把 `TurnGain` 改成负数。

框高比 `h = H / FrameH`：

```text
h >= NearHeight（0.55）           → throttle = 0
h <= FarHeight（0.18）            → throttle = MaxThrottle（25）
否则 throttle = round(MaxThrottle * (NearHeight - h) / (NearHeight - FarHeight))
```

结果再夹到 `[0, MaxThrottle]`。跟随永不发出负油门。人太近就停，不倒车。

丢失：

- 这一拍有人：记下 `now` 和这一拍的 `Command`，`Seen = true`。
- 这一拍没人，且距离上次有人不足 `LostAfter`（300ms）：原样返回上一拍的 throttle/turn，`Seen = false`。用来跨过单个丢帧。
- 从未见过，或 `now.Sub(last) >= 300ms`：返回 `{0, 0, false}`。边界取等号就停。

`FrameW` 或 `FrameH` 为 0 时返回全零，避免除零。

建议初值就是 `DefaultParams`。上地之前不要改 `MaxThrottle`。架空看方向时用 `-bench` 发油门 20（仍 ≤ 25），见 Task 3。

饱和之后的轮速由新固件的 `ArcadeMix` 计算，跟随侧不要重算：

- `turn > 0` 时 `left = throttle + turn`，`right = throttle - turn`，车向右转。
- 油门 25、turn 14：左 39、右 11，两侧向前。
- 油门 25、turn 55：左 80、右 −30，内侧轮反转。
- 油门 0 且 turn 为 0 时左右轮都是 0。油门 0 且 turn 非 0 时左右轮反向，车会原地转向。

## 4. 串口时序

帧格式沿用 `pkg/protocol`：`AA 55`、版本 `0x01`、`TYPE_REQ = 0x01`、CRC-8（多项式 `0x07`、初值 0，覆盖 VER 到 PAYLOAD）、尾 `0xED`。编码只用 `protocol.Encode`，组帧只用 `link` 包里现成的函数。`link.Conn` 的读（`Request` / `Poll`）只允许一个 goroutine；`Send` 可以和读并行。跟随程序让 `RunLink` 独占这一条连接的读和写。

进 Link 的顺序与 `host/desktop/app.py` 的 `toggle_uart_drive` 相同，用 Go 帧代替 Python：

| 顺序 | 帧 | 期望响应 `PAYLOAD[0]` |
| --- | --- | --- |
| 1 | `link.ModeFrame(seq, link.MODE_LINK)`，载荷字节 `3` | `RESULT_OK`（0） |
| 2 | `link.ArmFrame(seq, true)`，载荷字节 `1` | `RESULT_OK`。当前不是 Link 时固件回 `RESULT_NOT_ARMED` |
| 3 | `link.DriveFrame(seq, 0, 0)` | `RESULT_OK` |

这三帧用 `Request`，超时 500ms。任一帧不是 OK，不要进入循环，走停机序列。`SetReady(1)` 会清 Failsafe 并重新武装；`SetMode(Link)` 本身保持解除武装，所以顺序不能颠倒。

第 3 帧之后立刻进入 100ms 循环，再去加载模型和打开摄像头。模型加载和打开摄像头都可能超过 500ms。若先加载再发 DRIVE，车会在加载过程中因超时退出 Link。

稳态每 100ms `Send` 一帧当前 `Command` 的 `DriveFrame`，不要用 `Request` 等响应。`Request` 的等待会把周期拖过 500ms。响应和遥测用 `Poll` 排空，避免 STM32 每 100ms 一帧遥测把接收缓冲撑满。`Poll` 解出 `CMD_EVT_TELEMETRY` 时用 `protocol.DecodeTelemetry`：`Mode != 3`，或 `Flags` 的 bit0（armed）为 0，或 bit7（failsafe）为 1，就走停机序列并返回错误。遥测里的 `DistanceMM` 只打印。`0xFFFF` 表示无效。控制律不读它。

`ShouldSendDrive`：距离上次 DRIVE 已满 100ms，或者 throttle/turn 相对上一帧有变化（人刚丢失，要马上把 0 发出去，不等下一个 100ms）。`ShouldSendPing`：距离上次 PING 已满 200ms，发 `link.PingFrame`。两个周期都小于 500ms。真正续命的只有 DRIVE。PING 用来确认线还通（响应是 OK），停掉 DRIVE 只留 PING 时，车仍会在最后一帧 DRIVE 之后超过 500ms 解除武装。

100ms 一发时，连续丢 4 个周期（400ms）仍小于 500ms；第 5 次必须在 `now - last > 500` 之前写出去。不要把周期改成桌面程序的 150ms 再指望同样的丢帧余量（4 × 150 = 600 > 500）。

退出（Ctrl-C、检测进程崩溃前的 defer、遥测异常）按这个顺序 `Send`，不等待全部响应：

1. `DriveFrame(seq, 0, 0)`，把锁存油门写成 0
2. `link.StopFrame`，即 `CMD_SYSTEM_STOP`。永远接受，解除武装，清锁存，Link 模式先保持
3. `ArmFrame(seq, false)`
4. `ModeFrame(seq, link.MODE_MANUAL)`，载荷 `0`

写失败就依赖固件超时。不要在退出路径上再发非零油门。

人工急停是手柄 SELECT：固件退出 Link 并解除武装。跟随程序看到遥测离开 Link 后必须停发非零 DRIVE。

## 5. 分步骤

顺序就是下面的任务顺序：先在桌上从图片里得到人框，再测控制律，再架空看舵机和油门方向，最后才上地。每一步的命令都在模块根目录 `/home/kekys/github/tinygo.bak` 执行。

### Task 1: 桌上用静态图片得到人框

**Files:**

- Create: `vision/follow/yolo.go`、`vision/follow/yolo_test.go`、`vision/follow/slot.go`、`vision/follow/slot_test.go`、`vision/follow/infer_ort.go`、`vision/follow/main.go`、`vision/follow/models/.gitignore`
- Test: 上列 `*_test.go`（不含 ORT）

**Interfaces:**

- Consumes: 无
- Produces: `FillInput`、`DecodeYOLOv8`、`NMS`、`MapBox`、`Slot`、`Detector.Detect`。`main -image` 打印框。此任务的 `main` 不打开串口。

- [ ] **Step 1: 写会失败的纯 Go 测试**

`TestLetterbox640x480`：`LetterboxParams(640, 480, 320)` 得到 `scale=0.5`、`padX=0`、`padY=40`。

`TestFillInputPadsWith114`：640×480 全红图，`dst` 长度 `3*320*320`。目标图 y=0 的 R 通道等于 `114/255`（误差 `1e-5`）。目标图 y=40、x=0 的 R 通道接近 1，G 和 B 接近 0。布局是 NCHW：`index = c*320*320 + y*320 + x`。

`TestDecodeOnePerson`：`anchors=2100`，`data` 长度 `84*2100`，其余为 0。锚点 `i=0` 写 `cx=100, cy=80, w=40, h=60`，person 分数 `0.9` 写在通道 4（`data[(4)*anchors + i]`，前 4 个通道是 cx,cy,w,h）。`DecodeYOLOv8(..., 0.45)` 得到一个框：`X=80, Y=50, W=40, H=60, Score=0.9`。类别 1 的高分不能产生框。

`TestNMSKeepsHigherScore`：两个 IoU 大于 0.45 的 person 框，`NMS(..., 0.45)` 只留下分数高的。两个水平相距很远的框都留下。

`TestMapBox`：`MapBox(Box{X:10, Y:50, W:20, H:40}, 0.5, 0, 40)` 得到 `X=20, Y=20, W=40, H=80`。

`TestSlotKeepsNewest`：`Store` 两次，`Load` 得到第二份。

- [ ] **Step 2: 跑测试，确认失败**

Run: `go test ./vision/follow/ -count=1`

Expected: FAIL，函数未定义。此命令不能因为缺少 `libonnxruntime.so` 而失败。`infer_ort.go` 和 `main.go` 必须有 `//go:build ort`。

- [ ] **Step 3: 实现 `yolo.go`、`slot.go`，让上述测试通过**

`FillInput` 先把目标张量填成 `114/255`，再把原图按 `scale` 双线性或最近邻画进去掉 padding 的区域，RGB 顺序除以 255。解码只认 person（COCO 类 0，通道下标 4）。框从中心点宽高换成左上角宽高。`NMS` 用标准贪心，IoU 阈值由参数传入。

- [ ] **Step 4: 再跑纯 Go 测试**

Run: `go test ./vision/follow/ -count=1`

Expected: PASS

- [ ] **Step 5: 导出 320 的 ONNX，并在笔记本上对一张真人照片打出框**

在笔记本上安装 Ultralytics 后执行：

```bash
yolo export model=yolov8n.pt format=onnx imgsz=320 opset=12
```

把产物放到 `vision/follow/models/yolov8n-320.onnx`（已被 gitignore）。用 `onnx` 或 Netron 确认输入是 `[1,3,320,320]`、输出是 `[1,84,2100]`、名字是 `images` 和 `output0`。若输出第一维不是 84 而是 2100，在 `Detect` 里转置成通道优先再交给 `DecodeYOLOv8`，测试仍喂通道优先的切片。

打开 `github.com/yalue/onnxruntime_go` 当前 README 标明的 ONNX Runtime 版本，下载对应的 `onnxruntime-linux-x64` 压缩包，取出 `libonnxruntime.so`。`Detect` 的会话用 `ort.NewShape(1, 3, 320, 320)` 和 `ort.NewShape(1, 84, 2100)`，`SetIntraOpNumThreads(4)`，输入输出名用上面核对过的名字。`Detect` 内部顺序：`FillInput` → `Run` → `DecodeYOLOv8` → `NMS(0.45)` → `MapBox`。

准备一张全身站立的人的 JPEG，短边至少 320 像素，不要只裁一张脸。

Run: `go run -tags ort ./vision/follow -image <那张照片> -model vision/follow/models/yolov8n-320.onnx -ort <libonnxruntime.so 的路径>`

Expected: 退出码 0，至少一行 `person x=<int> y=<int> w=<int> h=<int> score=<三位小数>`，且 score ≥ 0.45。没有人时退出码 2，打印 `no person`。分数不够不要为了这一张照片把 0.45 改掉；换一张光线正常的全身照。两张清晰照片都失败，才允许把 `MinScore` 降到不低于 0.35，并同时改测试里的阈值。

- [ ] **Step 6: 提交**

```bash
git add vision/follow/yolo.go vision/follow/yolo_test.go vision/follow/slot.go vision/follow/slot_test.go vision/follow/infer_ort.go vision/follow/main.go vision/follow/models/.gitignore go.mod go.sum
git commit -m "feat: detect a person box from a still image"
```

不要加入 `*.onnx` 和 `libonnxruntime.so`。

### Task 2: 控制律单元测试

**Files:**

- Create: `vision/follow/law.go`、`vision/follow/law_test.go`
- Modify: `vision/follow/main.go`（`-image` 多打印一行控制律结果）
- Test: `vision/follow/law_test.go`

**Interfaces:**

- Consumes: `Box`
- Produces: `DefaultParams`、`Tracker.Update`、`Command`

- [ ] **Step 1: 写 `law_test.go`，使用 640×480 的 `DefaultParams`**

下表每一行是 `Tracker.Update` 的一次断言。新建一个 tracker 的行不要复用上一行的丢失计时；丢失两行共用同一个 tracker。

| 场景 | 输入 | 期望 |
| --- | --- | --- |
| 正中、远 | 一个框，中心 x=320，`H=0.18*480`，分数 0.9 | throttle 25，turn 0，Seen true |
| 正中、近 | `H=0.55*480` | throttle 0，turn 0，Seen true |
| 正中、中间高度 | `H=0.365*480` | throttle 13，turn 0。`(0.55-0.365)/0.37 = 0.5`，`math.Round(12.5) = 13` |
| 偏右 | 中心 x=384（err=0.2），`H` 为远 | throttle 25，turn 14 |
| 偏左 | 中心 x=256 | turn -14 |
| 贴右边缘 | err=1 | turn 55 |
| 死区 | 中心 x=336（err=0.05） | turn 0 |
| 面积赢过高度 | A: 100×200（面积 20000，更高）；B: 200×150（面积 30000） | 跟 B |
| 面积相同 | 两个面积相等，一个中心更靠近 320 | 跟更靠近中心的 |
| 低分 | 分数 0.44 | 全零，Seen false |
| 太矮 | `H/FrameH=0.07`，其余合格 | 全零 |
| 负油门不会出现 | 任意合格框 | throttle ≥ 0 且 ≤ 25，turn 在 -55..55 |
| 丢失边界 | t=0 见到远距正中的人；t=299ms 空切片 | 仍是 throttle 25、turn 0 |
| 丢失触发 | 同一 tracker，t=300ms 空切片 | throttle 0，turn 0，Seen false |
| 从未见过 | 空切片 | 全零 |
| 尺寸为 0 | `FrameW=0` | 全零 |

- [ ] **Step 2: 跑测试，确认失败**

Run: `go test ./vision/follow/ -count=1 -run TestTracker`

Expected: FAIL

- [ ] **Step 3: 按第 3 节的公式实现 `law.go`**

选择和饱和都放在 `Update` 里。持有上一拍指令的字段不要导出。

- [ ] **Step 4: 测试通过，并用同一张照片看左右**

Run: `go test ./vision/follow/ -count=1 -run TestTracker`

Expected: PASS

再跑一次 Task 1 的 `-image`。stdout 在 `person` 行之后再打一行 `cmd throttle=<int> turn=<int>`。把人裁到画面右半边再跑一次，`turn` 必须大于 0；人在正中时 `turn` 为 0。这一步仍不接串口。

- [ ] **Step 5: 提交**

```bash
git add vision/follow/law.go vision/follow/law_test.go vision/follow/main.go
git commit -m "feat: add a testable person-follow control law"
```

### Task 3: 接串口，车架空，只看舵机和油门方向

**Files:**

- Create: `vision/follow/sched.go`、`vision/follow/sched_test.go`、`vision/follow/linkframes.go`、`vision/follow/linkframes_test.go`、`vision/follow/linkrun.go`
- Modify: `vision/follow/main.go`（无 `-image` 时才 `link.Open` + `RunLink`）
- Test: `sched_test.go`、`linkframes_test.go`

**Interfaces:**

- Consumes: `Command`、`link.DriveFrame` / `ModeFrame` / `ArmFrame` / `PingFrame` / `StopFrame`
- Produces: `ShouldSendDrive`、`ShouldSendPing`、`StartupFrames`、`StopFrames`、`RunLink`、`RunBench`

- [ ] **Step 1: 写节拍和组帧测试**

`TestDrivePeriodLeavesFourMisses`：`4 * DrivePeriod < 500ms`，且 `DrivePeriod < 500ms`，`PingPeriod < 500ms`。`DrivePeriod` 必须是 100ms，`PingPeriod` 必须是 200ms。

`TestShouldSendDrive`：同一条指令、经过 99ms → false；经过 100ms → true。指令从 `{25, 0}` 变成 `{0, 0}`、只过了 1ms → true。

`TestShouldSendPing`：199ms → false；200ms → true。这个 true 不表示链路被续命。

`TestStartupFrames`：三帧依次为 `DEV_SYSTEM/CMD_SYSTEM_SET_MODE` 载荷 `3`，`DEV_SYSTEM/CMD_SYSTEM_SET_READY` 载荷 `1`，`DEV_CHASSIS/CMD_CHASSIS_DRIVE` 载荷 `0,0`。序号由传入的 `nextSeq` 产生。

`TestStopFrames`：依次为 DRIVE `0,0`，`DEV_SYSTEM/CMD_SYSTEM_STOP` 空载荷，`SET_READY` 载荷 `0`，`SET_MODE` 载荷 `0`。

`TestDrivePayloadIsInt8`：`link.DriveFrame(1, 25, -14)` 的 `Payload[0]`、`Payload[1]` 用 `int8` 读回是 25 和 -14，`Dev` 是 `DEV_CHASSIS`，`Cmd` 是 `CMD_CHASSIS_DRIVE`，`Len` 是 2。

- [ ] **Step 2: 跑测试，确认失败**

Run: `go test ./vision/follow/ -count=1 -run 'TestDrivePeriod|TestShouldSend|TestStartup|TestStop|TestDrivePayload'`

Expected: FAIL

- [ ] **Step 3: 实现 `sched.go`、`linkframes.go`、`linkrun.go`**

`RunLink` 先按 `StartupFrames` 逐帧 `Request` 并检查 `Payload[0] == protocol.RESULT_OK`，然后立刻按 `ShouldSendDrive` 发送，即使 `Slot` 里还是零值。每圈 `Poll` 排空。见到遥测 `Mode != 3` 或未武装或 failsafe，发送 `StopFrames` 并返回错误。`ctx` 取消时发送 `StopFrames`。稳态 DRIVE 用 `Send`。视觉 goroutine 只 `Store` 新的 `Command`，不调用 `Send`。

`main` 在 `link.Open(port, 115200, 500ms)` 成功后先启动 `RunLink`，再加载 ORT 和摄像头。`-image` 路径保持不打开串口。

`-bench` 不打开相机、不加载 ORT 会话。进 Link 并武装之后，按 100ms 连续发送下面四段，每段约 1 秒，然后走 `StopFrames` 退出：`DRIVE 0,0`，`DRIVE 20,0`，`DRIVE 20,40`，`DRIVE 20,-40`。油门 20 低于封顶 25。这段逻辑放在 `linkrun.go` 的 `RunBench`，由 `main -bench` 调用。

- [ ] **Step 4: 纯 Go 测试通过**

Run: `go test ./vision/follow/ -count=1`

Expected: PASS

- [ ] **Step 5: 车架空或轮子离地，确认方向**

轮子离地，车身固定，人不要站在车前方。树莓派上安装与 README 一致版本的 `linux-aarch64` 版 `libonnxruntime.so` 和 Go 1.25.1，`CGO_ENABLED=1`。先 `rpicam-hello --timeout 1000` 看到画面。

先跑架空方向脚本（不加载模型）：

Run：`go run -tags ort ./vision/follow -bench -port /dev/serial0 -baud 115200`

Expected，轮子始终离地：

- 第 1 秒：油门 0、转向 0，轮子不转。水平舵机在中位。遥测 `mode=link` 且 armed=1。
- 第 2 秒：`drive 20 0`，两侧轮子同向慢转。记录哪一边是车头方向，反了就停，按 `docs/motor-calibration.md` 处理，不要改 `ArcadeMix` 的符号。
- 第 3 秒：`drive 20 40`，左轮快于右轮，车体朝右转。不要把 `TurnGain` 改成负数。
- 第 4 秒：`drive 20 -40`，右轮快于左轮。
- 进程退出后车解除武装。拔掉 UART 再试一次超时：车必须在大约 500ms 内自己停并退出 Link。

方向确认之后，再把真人放进镜头（轮子仍离地）：

Run：`go run -tags ort ./vision/follow -port /dev/serial0 -baud 115200 -model vision/follow/models/yolov8n-320.onnx -ort <aarch64 的 so>`

- 人在画面右侧时，左轮快于右轮。人在左侧时相反。遥测 throttle 为 0..25，turn 为 -55..55，没有负油门。
- 人离开画面后约 0.3s，油门回到 0，转向回到 0，轮子停。水平舵机仍在中位。Link 可以保持，因为程序还在发 DRIVE `0,0`。
- 只停 DRIVE、继续 PING 超过 1 秒（临时让发送循环跳过 DRIVE、保留 PING，测完立刻删掉这段）：车解除武装并回到 manual。这是 Review Focus 第 1 条的实物检查。

方向反了就停。`turn > 0` 必须是车体右转。轮子转向反了按 `docs/motor-calibration.md` 处理，不要改 `ArcadeMix` 的符号，也不要把 `TurnGain` 改成负数。

油门 20 轮子仍不转时，用已有的 `host/pi4b` 发一次 `closedloop 0` 再看是不是速度环标定问题。不要把跟随油门调到 60 以上：`StallPWM` 是 60，堵转约 1 秒会锁存并解除武装。

- [ ] **Step 6: 提交**

```bash
git add vision/follow/sched.go vision/follow/sched_test.go vision/follow/linkframes.go vision/follow/linkframes_test.go vision/follow/linkrun.go vision/follow/main.go
git commit -m "feat: keep the car in Link while following"
```

### Task 4: 新差速固件的前进门控，仍然架空验收

**Files:**

- Create: 新建的差速固件入口。路径动手时再定，不放进 `akeman`、`arcade`、`tt`。
- 不改 `firmware/control/link.go`。门控若做成纯函数，测试放在新固件旁边，不要改三套旧固件共用的 `Update`。

**Interfaces:**

- Consumes: `ArcadeMix`、`IRThrottleLimit`、`ObstacleDistThresholdMM`
- Produces: Link 且 `DriveSet` 时，正油门会被 IR 和声呐收紧。声呐触发时左右轮为 0。

- [ ] **Step 1: 为新固件的 Link 路径写门控测试**

底盘是差速。`IRThrottleLimit = 30`，`ObstacleDistThresholdMM = 350`。轮速按 `ArcadeMix`：`left = throttle + turn`，`right = throttle - turn`。

| 输入 | 期望 |
| --- | --- |
| Drive 50/10，无 IR，声呐无效 | 左轮 60，右轮 40 |
| Drive 80/10，`IRLeft` | 油门先收到 30，左轮 40，右轮 20，`FLAG_OBSTACLE` |
| Drive 40/10，`SonarValid`，`SonarMM=349` | 左右轮 0，`FLAG_OBSTACLE`。不要把 turn 10 混成原地转 |
| Drive 40/10，`SonarValid`，`SonarMM=350` | 左轮 50，右轮 30，无 `FLAG_OBSTACLE` |
| Drive 40/0，声呐 100 但 `SonarValid=false` | 左右轮 40 |
| Drive 80/0，IR 且声呐 200 | 左右轮 0（声呐晚于 IR 钳位） |
| Drive -20/0，IR 且声呐 100 | 左右轮保持 -20。门控不处理非正油门 |

- [ ] **Step 2: 跑测试，确认新用例失败**

Expected: FAIL

- [ ] **Step 3: 只在新固件的 Link 路径里做门控**

若油门大于 `IRThrottleLimit` 且（左 IR 或右 IR），把油门收到 30 并置 `FLAG_OBSTACLE`，再 `ArcadeMix`。然后若油门仍大于 0，且声呐有效、距离大于等于 0 且小于 350mm，左右轮改为 0 并置 `FLAG_OBSTACLE`。等于 350 不触发。倒车不进这道门。不改 `firmware/control/link.go`。

- [ ] **Step 4: 测试通过**

- [ ] **Step 5: 烧录新固件后，轮子仍然离地，验收门控**

烧录新建的差速固件，不要烧录 `akeman`。再跑 Task 3 的跟随程序，油门指令保持在封顶以内。在声呐正前方约 20cm 处放一块板（不要用身体）。主机仍在发正油门时，两侧轮子都应停转。板拿开到 40cm 以外且画面里有人时，轮子恢复慢转。空旷场地若声呐已经报出小于 350mm（多半是打到地面或俯仰压得太低），轮子会一直不转。此时把俯仰回到前视角度，并确认超声舵机朝前。不要在树莓派里关掉这道门，也不要靠加大油门去顶。

- [ ] **Step 6: 提交**

只提交新固件及其测试。不要把 `firmware/control/link.go` 的改动放进这次提交；本期不应有这份改动。

### Task 5: 上地跟随，油门保持封顶

**Files:** 无新文件。若上地时发现 `FarHeight` / `NearHeight` 不合适，只改 `DefaultParams` 里这两个高度比，并改 `law_test.go` 里对应的期望值。`MaxThrottle` 保持 25。

- [ ] **Step 1: 场地**

平坦、有余量的空地。操作员拿着已连接的 PS2，SELECT 能退出 Link。树莓派电源是独立 5V/3A。车和人之间先留出两米以上。

- [ ] **Step 2: 慢速跟一次**

一个人走在车头前方，速度步行偏慢。车应慢慢跟上，人在画面中部。人停下并让框变高，车应停住，而不是顶到人身上。另一人从旁边插入并形成更大的框时，车改跟更大的框，这是既定行为，操作员用 SELECT 准备接管。

- [ ] **Step 3: 三条停车都要做一遍**

人走出画面：约 0.3s 内车停，Link 可以仍保持（因为还在发 DRIVE 0,0）。拔掉树莓派 USB 电源或拔掉 UART：500ms 量级内车解除武装并停车。用手挡住声呐到 20cm：车停住前进，即使人还在画面里。

- [ ] **Step 4: 封顶**

全程遥测 throttle 的正值不超过 25。若觉得太慢，本次不要改。把观察写在实验笔记里，下一轮再单独改 `MaxThrottle` 并重跑 `TestTracker`。超过 25 的上地结果视为这一步失败。

## 6. 风险

**多人。** 只跟 `W*H` 最大的框。第二个人走进画面并变成最大框时，车会改跟他。系统不会同时跟踪两个目标，也不会锁定身份。操作员看到跟错人，按 SELECT：固件退出 Link、解除武装、输出清零。跟随程序读到遥测离开 Link 后发送停机序列。

**丢失目标。** 合格框消失后，300ms 内沿用上一拍，用来跨过丢帧；满 300ms，`Tracker` 给出 throttle 0、turn 0，发送侧因指令变化立刻发 DRIVE `0,0`，之后每 100ms 再发，车保持 Link 但轮子停。水平舵机仍在中位。若进程卡死或串口断了，不再有驾驶帧，`UpdateSafety` 在超过 500ms 后解除武装、锁存 LinkLost、回到 Manual，`ApplySafety` 把油门、转向和轮速清零。

**逆光或强背光。** 分数掉到 0.45 以下，或框高比不到 0.08，与丢失同一条路径，油门归零。逆光时不加油门，也不降低阈值去「尽量跟上」。

**差速转弯。** `ArcadeMix` 在油门 25、turn 55 时内侧轮会反转；油门 0 且 turn 非 0 时会原地转向。人仍应走在车头前方。人拐急弯出画，按丢失把油门和转向都归零，不切换到 Auto 的坦克转向。

**树莓派掉电。** 树莓派使用单独的 5V/3A，掉电或 USB 线松脱不会复位 STM32。STM32 以最后一帧驾驶命令为起点，超过 500ms 即停车并退出 Link。进程崩溃、ORT 库加载失败退出、摄像头打不开，都走同一条超时。退出路径若还来得及写串口，会先发 DRIVE 0 和 `CMD_SYSTEM_STOP`。

**声呐打到地面。** 前进门控把小于 350mm 的有效回波当成障碍，左右轮输出 0。车会停在原地，而不是加速冲过去。处理办法是把俯仰回到前视角度、确认超声朝前，而不是在树莓派上忽略超声。

**速度环标定偏差。** `MaxPulses` 若比真实满速大很多，速度环可能把 PWM 顶高去追一个达不到的目标，触发堵转锁存（约 1 秒）并解除武装。现象是跑着跑着自己停，且需要重新 `SetReady(1)`。此时停下来标定，不要加大 `MaxThrottle`。

**UART 接反或接到 5V。** 跟随程序连不上就停在启动 `Request` 的失败上，不会进入带油门的循环。先用已有的 `host/pi4b` 发 `ping` 确认链路，再跑跟随。

## 7. 不做的事

- 不做 SLAM，不建图，不上 Nav2，不上 micro-ROS，不上 RTAB-Map。
- 不做人脸识别，不区分是哪一个人。类别只使用 COCO person。
- 不用 ESP32-S3 控制电机，也不把它放进这条控制环。
- 不把图像或检测框传给 STM32。STM32 只收现有协议里的驾驶、模式、武装、心跳和急停。
- 不把超声/IR 避障搬到树莓派，不在树莓派上重写一套绕障。Auto 模式的扫描和坦克转向不参与跟随。
- 不新造帧格式，不改 `pkg/protocol` 的命令号。
- 不用纯 Go 的神经网络在树莓派 4B 上跑 YOLO。
- 不在第一轮上地时把油门封顶调过 25，不发倒车油门，不发 `CMD_CHASSIS_WHEEL`。
