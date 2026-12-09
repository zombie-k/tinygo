# 行人跟随

- 日期：2026-12-09（已同步零拷贝 BGR 管线、二维云台串级、统一 `control/link.go` Offboard 门控、`edge/agent` 车端中枢、`cmd/preview`、`cmd/simstep` 与 3D 仿真）
- 状态：桌上的纯 Go 测试与 `-race` 已通过，差速固件能编过 Blue Pill（`targets/bluepill-4k.json`）；**还没有架空，也没有上地**
- 库：`vision/follow`（`package follow`。控制律、`UpdateDebug`、三层防抖滤波、串口节拍。笔记本 `go test` 测这里）
- 树莓派生产中枢：`edge/agent`（`package main`，`-tags ort` 挂载 OpenCV 采集 + ONNX Runtime + 控制权仲裁 + Fail-Closed 遥测看门狗）
- PC 可视化调试：`vision/follow/cmd/preview`（`package main`。支持无串口摄像头/视频流实时叠加、`-port` 直连、`-udp` 远程预览与 `-ws :8765` 实时桥接）
- 纯 Go 仿真步进器：`vision/follow/cmd/simstep`（NDJSON 单一真相源步进 CLI）
- 3D 闭环仿真：`vision/sim/{sim3d.py,sim3d.html}`（详见 [`vision-preview-and-sim.md`](vision-preview-and-sim.md)）
- 固件：`firmware/app/follow`（STM32 的 TinyGo 入口，与其余三车共用 `apprun.RunLoop` 与 `targets/bluepill-4k.json`）
- 过程稿：`docs/superpowers/plans/2026-11-26-person-follow.md`。和本文或代码不一致时，以代码和本文为准；过程稿文首「最终决策」仍然约束实现，后文与它冲突的地方已经按文首改过

树莓派看见人，差速车慢速把人保持在画面水平中央。云台有两个自由度，本期只动俯仰，水平锁在中位。系统不认识是哪一个人，只认 COCO 的 person。

## 三块机器

树莓派 4B 用已经编好的 OpenCV 从 CSI 取 BGR（`FrameSlot` 严格置换三缓冲，零每帧 RGBA 堆拷贝且杜绝采集覆盖推理内存的撕裂/竞态），经双线性 letterbox（`FillInputBGR`）送入 ONNX Runtime 跑 YOLOv8n/YOLO11n（自动按模型张量适配 `256/320/640` 分辨率，3 线程留出 1 核给采集与串口）。控制律是纯 Go，采用连续时间 PD 转向（`TurnKd`）、角速度限速云台（`PitchMaxDegPerSec`）与恒速预测 IoU 目标锁。底盘每 100ms 发一帧已有的 `CMD_CHASSIS_DRIVE`。检测慢的时候，发送循环继续用槽里的最新指令，不等推理返回；若采集帧序号超过 **300ms** 未刷新（相机卡死/断线），按 100ms 节拍向跟踪器喂空框，立即归零油门转向并平滑收回云台。

STM32F103 跑 `firmware/app/follow`。它通过共享运行时 `firmware/internal/apprun`（`apprun.RunLoop`）把 TB6612、编码器、超声（带 3 样本中值滤波 `SonarFilter` 与 `SonarServo`）、红外、PS2、PCA9685（经 `i2cbus.EnterControl` 抢占与 `SWRST` 自愈）与 **2.5s** IWDG 硬件看门狗装进一条 10ms 循环。驾驶帧经 `ArcadeMix` 变成左右轮速。超声和红外的前向防撞门控已统一收口至 `firmware/control/link.go`（`cfg.OffboardObstacleGate = true`，统一对 `DriveSet`/`WheelSet` 净前进施加 30mm 滞回与 `FLAG_BRAKE` 短路制动）。

笔记本/Ubuntu PC 可跑 `go test`、用 `vision/follow/cmd/preview` 实时可视化查看视频流决策（`-ws :8765` 桥接 3D 仿真），或用 `vision/follow/cmd/simstep` 与 `vision/sim/{sim3d.py,sim3d.html}` 做 3D 闭环仿真。上车推理只在树莓派上做。

ESP32-S3 本期不参与。图像不进 STM32。不做 SLAM，不做身份识别。

## 控制律

画面用采集分辨率（管道默认 640×480），不是模型的 320。框经 `MapBox` 与 `ClipBox` 映回并裁切到原图范围，跟踪器才看。

选框的顺序：

1. 丢掉分数低于 0.45 的框。
2. 丢掉高度不到画面 8% 的框。太小的框若当成“很远”，会把油门打满。
3. **目标连续性锁（IoU ≥ 0.20）**：若上一拍已有跟踪目标，优先保留与上一拍选中框 IoU 最高且 $\ge 0.20$ 的候选框，避免多人交错时目标来回跳变。
4. 若未命中连续性锁，剩下的里面跟面积最大的。面积相同，跟水平中心更靠近画面中心的。再相同，跟分数更高的。还相同，留切片里更靠前的。

转向只来自人框中心相对画面中心的水平误差，右为正。死区 0.06。误差乘 70 再夹到 −55..55。`turn > 0` 时 `ArcadeMix` 让左轮更快，车向右转。不要把增益改成负数。

油门主要由框高决定，并且永远不为负：

- 框高达到画面的 55%：人太近，油门 0，不倒车。
- 框高只有 18% 或更矮：油门封顶 25。
- 中间线性插值。满量程的 25% 是上地前的上限，不要为了跟得上再加大。

俯仰是辅助，不是第二套方向盘。人在画面上方就抬头，在下方就低头，但测到树莓派检测帧率的中位数之前，每帧最多走 2°。云台还在动的时候，不用这个角度开车，也不用舵机角速度开车。

只有两件事同时成立，且目标**未被画面底边截断**时，才用俯仰核对距离：人已经在水平死区里（这一拍转向是 0），并且这一拍俯仰没有再动。若框底边 $\ge 0.96 \times \text{FrameH}$（近距半身入画，脚被画面裁掉，躯干中心不再是身高一半），自动跳过俯仰距离否决，避免近距离误停车。正常全身入画时：

```text
距离 = (摄像头高度 − 躯干中心高度) / tan(俯角)
```

俯角 = (舵机角 − 90°) × 符号。符号 +1 表示角度变大是低头。摄像头比躯干低的时候要抬头，俯角为负，分子也是负的，商才是前方的正距离。

框高距离用针孔模型：焦距由垂直视场角和画面高度算出，距离 = 身高 × 焦距 / 框高像素。两个距离的相对误差超过 40%，油门归零。贴着水平（俯角不到 5°）时 tan 不可靠，这一拍不核对，油门仍由框高决定。

YOLOv8n 的 person 框是全身。人完整入画、脚在地面上时，框中心离地是身高的一半：默认身高 1700 mm，`TorsoCenterMM` 是 850 mm。当前 `DefaultParams` 中 `VFOVDeg = 33.1°`（按实测 A4 纸标定后的默认值，镜头高 200 mm）；更换镜头后请按 [`vision-2d-gimbal-cascade.md`](vision-2d-gimbal-cascade.md) §5.3 重测 `VFOVDeg` 并重跑 `TestPitchDistanceVeto`。

人消失之后：

- 不到 300ms：沿用上一拍油门和转向，用来跨过单个丢帧。
- 满 300ms：油门和转向归零。边界取等号就停。
- 俯仰再保持 500ms，然后每拍 2° 回到前视 90°。
- 水平保持中位，不做搜索。

从未见到人时，油门和转向是 0，俯仰发前视角。画面宽或高为 0 时整条命令是零，避免除零。调试时可调用 `Tracker.UpdateDebug(now, boxes)` 获取完整 `Decision` 快照（状态、IoU 锁、两路测距、裁切/否决标志）。

## 串口

帧仍然是 `AA 55 … CRC ED`。不新造命令号。

进 Link 的顺序不能颠倒：模式 3，武装 1，然后驾驶 0,0。这三帧用 `Request`，超时 500ms。任一帧不是 OK 就走停机序列，不进入循环。模型和摄像头可能超过 500ms 才就绪，所以串口循环先跑起来，再去加载。

稳态每 100ms `Send` 一帧驾驶，不等响应。油门或转向一变就立刻发，人刚丢失时的 0 不用等下一个周期。俯仰用已有的 `DEV_STEERING` / `CMD_STEERING_ANGLE`（0..180 度）。在这套新固件里，这条命令写云台俯仰，不写前轮。`akeman` 里它仍然是前轮舵机，两套固件不能烧错。

PING 每 200ms 一次，只说明线还通。它不刷新驾驶计时。只留 PING、停掉 DRIVE，车仍会在最后一帧驾驶之后超过 500ms 解除武装。

退出顺序：驾驶 0,0，急停，解除武装，回到手动。写失败就靠固件超时。

遥测里 mode 不是 Link、未武装，或 failsafe（flags 的 bit7）置位，跟随程序停止发送非零油门。超声距离只打印，控制律不读它。`0xFFFF` 表示无效。

## 固件

`firmware/app/follow` 是差速。`turn > 0` 时左轮更快。10ms 一拍，Offboard 超时 500ms，IWDG 硬件看门狗 **2.5s**，统一使用 `targets/bluepill-4k.json` 和 `apprun.RunLoop`。PS2 的 SELECT 仍然退出 Offboard 并解除武装。

前向防撞门控统一在 `firmware/control/link.go`（`cfg.OffboardObstacleGate = true`）的统一轮速域中生效，`CMD_CHASSIS_DRIVE` 与 `CMD_CHASSIS_WHEEL` 语义严格一致：

- 倒车（`Left + Right < 0`）与纯原地旋转（`Left + Right == 0`）均放行脱困；
- 净前进（`Left + Right > 0`）且左或右红外触发：`IRThrottleLimit <= 0`（`follow` 默认 `0`）时直接归零并置 `FLAG_OBSTACLE | FLAG_BRAKE`；
- 净前进且超声有效 `< 350mm`：左右轮与转向全归零并置 `FLAG_OBSTACLE | FLAG_BRAKE`（短路制动），且带 **30mm 滞回**（退回 `≥ 380mm` 才解除锁存，防止阈值抖动蹿车）。

云台与声呐舵机接在 PCA9685 上（以 `firmware/app/follow/config.go` 为准）：

| 通道 | 作用 | 当前行为 |
|------|------|----------|
| 15 | 俯仰（Pitch） | 执行树莓派/上位机 `CMD_STEERING_ANGLE` / `CMD_STEERING_GIMBAL`，限位 `[15°, 175°]`，未收到时停在 90° |
| 14 | 水平（Yaw） | 执行二维云台 `CMD_STEERING_GIMBAL`，限位 `[10°, 170°]`，`YAW_INVERT=true`，退出 Offboard 回中 90° |
| 1 | 超声舵机 | RC 模式由 PS2 右摇杆 RY 驱动，Offboard/未武装支持 `CMD_SONAR_SET_SERVO` |

OLED 是 0x3C 的 8 行状态：模式、武装、声呐、红外、油门、转向、俯仰/水平、障碍、编码器、PS2、故障原因。刷屏和舵机共用 I2C1，显示让路给舵机（带 100ms DMA 超时 abort 回退）。电机、编码器和速度环标定沿用 Arcade 那一组初值（满速 370 脉冲/50ms，默认 `Kp=150, Ki=50, Kd=0`）。没标定之前，轮子不转先用 `host/ioctl` 或 `host/desktop/dashboard_qt.py` 发 `closedloop 0`，不要把跟随油门调到 60 以上。`StallPWM` 是 60，堵转约 1 秒会锁存并解除武装。

## 在笔记本 / Ubuntu PC 上

```bash
go test ./vision/follow/ ./firmware/app/follow/ -count=1
```

这两条都不链接 OpenCV，也不链接 ONNX Runtime。带 `//go:build ort` 的采集、推理和 `main` 不参与这条测试。

静态照片打框用仓库里的 `lib/onnxruntime/`（1.22.0，不传 `-ort` 时按架构自选）和本机已经编好的 OpenCV。`-tags ort` 会把 gocv v0.35.0 编进来，它对着 OpenCV 4.8。树莓派上的 OpenCV 若比 4.8 新，把 gocv 升到对应版本，不要为了 DNN 重编 OpenCV。

```bash
# Ubuntu PC 实时视频流可视化跟踪调试（支持无串口预览、-port 直连或 -udp 连接树莓派）
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx

# 树莓派生产车端中枢（模式 C 独立运行 / 模式 B 中继 + 视觉插件）
go run -tags ort ./edge/agent -port /dev/ttyUSB0 -vision -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx -track-mode gimbal

# 纯 Go NDJSON 单一真相源步进器（供外部仿真/回归验证）
go build -o /tmp/simstep ./vision/follow/cmd/simstep

# 浏览器 3D 闭环仿真
xdg-open vision/sim/sim3d.html
```

`-image` 有人时退出码 0，先打 `person x=… y=… w=… h=… score=…`，再打 `cmd throttle=… turn=… pitch=…`。没有人时退出码 2，打印 `no person`。人在画面右半边时 `turn` 必须大于 0。权重不进 git。

导出模型的命令、每个参数的原因，以及本机已经导出的那份文件，写在 [`../vision/README.md`](../vision/README.md) 的「导出模型」。输入应是 `[1,3,320,320]`，名字 `images`。输出是 `[1,84,2100]` 或 `[1,2100,84]`，名字 `output0`。后者会在检测里转成通道优先再解码。换一个锚点数量必须改测试，不能只换文件。

## 在树莓派上

先 `rpicam-hello --timeout 1000` 确认 CSI 有画面。OpenCV 用现成的，不要为了 DNN 再编一遍。推理库用仓库里的 `lib/onnxruntime/libonnxruntime_aarch64.so.1.22.0`，`CGO_ENABLED=1`，Go 1.25.1。从仓库根启动时不用再传 `-ort`。

默认 `-camera 0`（V4L2）。若 OpenCV 带 GStreamer，可用 libcamerasrc 管道，见 `vision/follow/camera_cv.go` 注释。

架空、轮子离地。笔记本蓝牙用 `/dev/rfcomm0`：打开节点后还要几秒才连上，程序会先等到小车的字节再发命令。

```bash
go run -tags ort ./vision/follow/cmd/follow -bench -port /dev/rfcomm0 -baud 115200
```

树莓派串口：

```bash
go run -tags ort ./vision/follow/cmd/follow -bench -port /dev/serial0 -baud 115200
```

四段各约一秒：停、油门 20、油门 20 转向 40、油门 20 转向 −40。水平舵机应在中位。转向为正时左轮快于右轮。方向反了按 `docs/motor-calibration.md` 改接线或标定，不要改 `ArcadeMix` 的符号。

确认方向之后才把人放进镜头，仍然先离地：

```bash
go run -tags ort ./vision/follow/cmd/follow -port /dev/serial0 -baud 115200 \
  -model vision/models/yolo/yolov8n-320.onnx
```

烧录只烧新固件：

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/follow
```

声呐正前方约 20cm 放一块板时，两侧轮子都应停。拿到 40cm 以外再转。空地上若超声已经小于 350mm，多半是打到地面或俯仰压得太低：把俯仰回到前视，并确认超声舵机朝前。不要在树莓派里关掉这道门。

## 接线

树莓派单独 5V/3A，不要从 STM32 的小稳压上取摄像头电流。两边共地。UART 3.3V：STM32 TX（PA9）接树莓派 RX（GPIO15，物理引脚 10），STM32 RX（PA10）接树莓派 TX（GPIO14，物理引脚 8）。不要把 5V 串口接到 PA10。波特率 115200 8N1。端口默认 `/dev/serial0`；板载蓝牙占用 PL011 时用 USB 转 3.3V TTL，`-port /dev/ttyUSB0`。

摄像头用 15 针 CSI（树莓派 4）。优先 Camera Module 3 Wide。不要买 NoIR。云台装在车身上，不装在轮子上。CSI 排线短，俯仰行程保持小。

## 还没做的实车检查

- 树莓派上连续推理的中位数。公开的约 6fps 只计推理，不是整条链路。测到之前俯仰保持每帧 2°。
- 轮子离地时的四段方向，以及人在画面左侧和右侧时哪一侧更快。
- 人离开画面约 0.3s 后轮子停、俯仰先停住再回前视、水平不动。
- 只停 DRIVE、继续 PING 超过 1 秒，车应解除武装。这条不要留在程序里。
- 超声 20cm 停车、40cm 恢复。
- 上地时遥测油门不超过 25。太慢也先记下来，下一轮再单独改封顶。

## 明确不做

不改 `pkg/protocol` 的命令号，不改 `akeman`、`arcade`、`tt`，不把图像或框发给 STM32，不在树莓派上绕障，不切到 Auto，不发倒车，不发 `CMD_CHASSIS_WHEEL`，不用 ESP32-S3，不做 SLAM 和人脸识别。
