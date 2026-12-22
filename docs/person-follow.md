# 视觉跟随：整车部署、模型获取、PC 调试、3D 仿真、标定与量化指南

- **定位**：行人 / 人脸视觉跟随的**唯一实操部署文档**（架构、五种可插拔检测器、关键点估距与举手暂停、三层滤波与二维云台串级原理见 [`vision-design.md`](vision-design.md)）。
- **状态**：纯 Go 单测与 `-race` 已通过，差速固件编过 `targets/bluepill-4k.json`；**实车整车验证（架空/上地）待回填**。
- **核心入口**：
  - 树莓派生产车端中枢：`edge/agent`（`-tags ort -vision-mode stream|detect|track`，旧参数 `-vision` 等价于 `track`；支持无模型纯图传、仅检测不控车、模式 C 独跑 / 模式 B UDP 中继与三态热切、有序退权及 Fail-Closed 遥测看门狗，详见 [`host-architecture.md`](host-architecture.md)）
  - STM32 固件：**直接刷入 `firmware/app/arcade` 或 `firmware/app/akeman` 即可运行视觉跟随**（两套固件均默认启用 `CAP_GIMBAL` 与 `MODE_OFFBOARD` 防撞门控，共用 `apprun.App.Run`、2.5s IWDG、`targets/bluepill-4k.json`，不再维护独立 `firmware/app/follow`）
  - PC 纯本地离线调试：[`vision/follow/cmd/preview`](../vision/follow/cmd/preview/README.md)（本地摄像头/录像预览 / `-ws :8765` 3D 桥接 / 5 点与 17 点骨架叠加；实车闭环控车与远程拉流统一走 `edge/agent` + Qt 地面站 `host/desktop`）
  - 纯 Go 步进器 & 3D 仿真：`vision/follow/cmd/simstep`、`vision/sim/{sim3d.py,sim3d.html}`

---

## 1. 三块机器与安全边界

- **树莓派 4B（标准 Go linux/arm64 + GoCV + ONNX Runtime 1.22.0）**：`vision/capture` 三缓冲 `FrameSlot` 取 BGR → `vision/detect`（支持 `yolo` / `ultraface` / `yunet` / `scrfd` / `yolo26pose` 五种模型，3 线程）→ `vision/follow` 纯 Go 控制律（含 5 点瞳距估距、17 点双肩估距与举手 0.5s 暂停/恢复手势）→ 每 100ms 发 `CMD_CHASSIS_DRIVE` + 按需发 `CMD_STEERING_GIMBAL`（`edge/agent` 统一走双轴云台帧，单轴模式保持 Yaw=90° 居中，绝不误触 `akeman` ch0 前轮转向）；采图序号超 **300ms** 未刷新按 100ms 喂空框停机回中。
- **STM32F103（TinyGo `firmware/app/arcade` 或 `firmware/app/akeman`）**：10ms 主循环，Offboard 超时 500ms，前向防撞门控统一收口在 `firmware/control/link.go`（`OffboardObstacleGate=true`）：
  - 倒车（`Left+Right<0`）与纯原地旋转（`Left+Right==0`）放行脱困；
  - 净前进且前向 IR 触发（钳位 `IRThrottleLimit=30`）或超声 `<350mm`（含 **30mm 滞回**，需 `≥380mm` 解除）：超声触发归零并置 `FLAG_OBSTACLE | FLAG_BRAKE`。
  - PCA9685 通道分配（单一真相源 `board.PCB`）：**ch0 前轮转向**（仅 `akeman`）、**ch1 超声扫描舵机**（RC 由 `RX` 水平扫角控，Offboard/未武装支持 `CMD_SONAR_SET_SERVO` / `CMD_SONAR_SET_PULSE`）、**ch2 云台水平 Yaw** `[10°, 170°]`（`YAW_INVERT=true`）、**ch3 云台俯仰 Pitch** `[15°, 175°]`。
  - 速度环默认开启（`Enabled=true`）；无编码器底盘或未标定前可先发 `CMD_CHASSIS_SET_CLOSED_LOOP(0)` 切开环斜坡，避免触发 `StallPWM=60`（1s 堵转锁存）。
- **笔记本 / Ubuntu PC**：跑 `go test`、`cmd/preview`、3D 仿真与 `host/desktop/main.py` 远程控制/调参。图像不进 STM32；不做 SLAM / 身份识别。

### 串口会话协议约定

- 进 Offboard 顺序：`SetMode(Offboard)` → `SetReady(1)` → `Drive(0,0)`（均 `Request` 等 `OK`，超时 500ms）；仅 `vision_mode=track` 时启动握手，`stream` / `detect` 保持 `OwnerPC` 对 STM32 零发包。
- 稳态 `Send`：每 100ms 或油门/转向变化立刻发驾驶帧；`PING` 每 200ms 一次（不刷新 500ms 驾驶看门狗）；从 `track` 主动切回 `stream` / `detect` 时发有序退权三帧 `Drive(0,0)` → `Arm(false)` → `Mode(RC)`（不锁存 `FAILSAFE`，PS2 云台立即可用）；进程退出仅在 `OwnerVision` 时发 `OffboardStopFrames`（`Drive(0,0)` → `Stop` → `Disarm` → `Mode(RC)`）。
- 遥测 `mode != Offboard`、未武装或 `FAILSAFE`（bit7）置位时，树莓派立即降级到 `detect` 并释放控制权（被动打断严禁下发 `Mode(RC)` 以免覆盖 PS2 切入的避障/循迹模式）。

---

## 2. 模型选型、权重下载与导出（`vision/models/`）

所有 `*.onnx` 权重统一存放于 `vision/models/`（已在 `.gitignore` 排除，不进 Git），`-detector auto` 按输出张量签名自动识别全部 5 种模型：

| 模型路径                                                | 插件         |    体积 | 特点与关键点能力                                             |
| ------------------------------------------------------- | ------------ | ------: | ------------------------------------------------------------ |
| `vision/models/yunet/face_detection_yunet_2026may.onnx` | `yunet`      | ~230 KB | **超轻量追脸首选**：比 UltraFace 小 4 倍 + 5 点人脸瞳距估距  |
| `vision/models/scrfd/det_500m.onnx`                     | `scrfd`      | ~2.5 MB | **复杂光线/大侧脸追脸首选**：强抗逆光偏转 + 5 点人脸瞳距估距 |
| `vision/models/ultraface/version-RFB-320.onnx`          | `ultraface`  | ~1.2 MB | 经典轻量人脸框检测（无关键点）                               |
| `vision/models/yolo26/yolo26n-pose-320.onnx`            | `yolo26pose` | ~9.5 MB | **全身跟随首选**：原生免 NMS + 17 点双肩估距（抗半身裁切）+ **举手 0.5s 暂停/恢复** |
| `vision/models/yolo/yolov8n-320.onnx`                   | `yolo`       |  ~13 MB | 经典 YOLOv8n / YOLO11n 全身行人检测（支持 INT8 量化）        |

```bash
mkdir -p vision/models/{yunet,scrfd,yolo26,yolo,ultraface}

# 1) YuNet 2026may（~230 KB，Apache-2.0）
curl -L -o vision/models/yunet/face_detection_yunet_2026may.onnx \
  "https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2026may.onnx"

# 2) SCRFD-500M（从 InsightFace buffalo_sc 解压 det_500m.onnx）
curl -L -o /tmp/buffalo_sc.zip \
  "https://github.com/deepinsight/insightface/releases/download/v0.7/buffalo_sc.zip"
unzip -j /tmp/buffalo_sc.zip "det_500m.onnx" -d vision/models/scrfd/

# 3) YOLO26n-pose（320px 原生免 NMS [1, 300, 57]）
python3 -c 'from ultralytics import YOLO; YOLO("yolo26n-pose.pt").export(format="onnx", imgsz=320, opset=12, dynamic=False, nms=False, half=False)'
mv yolo26n-pose.onnx vision/models/yolo26/yolo26n-pose-320.onnx
```

---

## 3. PC 调试、实时桥接与 3D 闭环仿真

### 3.1 `UpdateDebug` 桥接协议与 `cmd/preview`

`vision/follow/bridge/server.go`（纯 Go 零依赖，上限 32 订阅者）随 `cmd/preview -ws :8765` 提供 `/ws`（WebSocket，供 `sim3d.html`）、`/events`（2s 保活 SSE，供 `sim3d.py`）与 `/state`（JSON 快照），同步广播 `cmd`（`throttle`/`turn`/`pitch`/`yaw`）、`decision`（`IDLE`/`TRACK`/`PAUSED`/`VETO`/`HOLD`/`RETURN`/`SCAN`、IoU 锁、双路估距、上下沿裁切标志）与 `boxes`/`params`，慢消费者自动丢旧帧不阻塞推理。`overlay.go` 会自动绘制 5 点人脸关键点、COCO-17 骨架连线及举手暂停后的 `[PAUSED]` 状态高亮。

> `cmd/preview` 的全量启动参数、本地摄像头/录像预览、3D 桥接、快捷键、HUD 颜色/状态图例与排障速查统一维护在 [`vision/follow/cmd/preview/README.md`](../vision/follow/cmd/preview/README.md)（实车控车与远程拉流统一由 `edge/agent` + Qt 地面站 `host/desktop` 承担），此处仅列常用命令速览。

```bash
# 1) 无 CGo 纯 Go 单测（覆盖全部 5 插件 + 关键点估距 + 举手暂停单测）
go test -race ./vision/detect/... ./vision/follow/... ./firmware/control ./firmware/comm -count=1

# 2) Ubuntu PC 摄像头/录像实时叠加预览（-detector auto 自动识别 5 种模型）
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx -track-mode gimbal

go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/scrfd/det_500m.onnx -track-mode gimbal

go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo26/yolo26n-pose-320.onnx -track-mode cascade

# 3) 启动实时桥接并联动 Python / 浏览器 3D 闭环仿真
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo26/yolo26n-pose-320.onnx -track-mode cascade -ws :8765
python3 vision/sim/sim3d.py --bridge http://127.0.0.1:8765   # Python 3D 仿真
xdg-open http://127.0.0.1:8765/                              # 浏览器 3D 仿真（或离线打开 vision/sim/sim3d.html）

# 4) 纯 Go NDJSON 单一真相源步进 CLI
go build -o /tmp/simstep ./vision/follow/cmd/simstep
```

双端 3D 仿真器（默认对齐 `VFOV=33.1°`、`Pitch=[15°,175°]`、`PitchMaxDegPerSec=60°/s`、`PitchGain=50`）内置 6 种模式：`circle`（绕圈）、`zigzag`（折线）、`approach`（逼近 + `BottomClipped` + 350mm 声呐门控）、`cross`（双人交叉 IoU 锁）、`manual`（WASD 手控）、`live`（实景反投影桥接）。

---

## 4. 树莓派上车运行与接线

### 4.1 固件烧录与树莓派 `edge/agent` 启动

推理库在仓库 `lib/onnxruntime/libonnxruntime_aarch64.so.1.22.0`（从仓库根启动无需传 `-ort`），`CGO_ENABLED=1`；默认 `-camera-backend gocv -camera 0`（兼容 USB 免驱摄像头 / V4L2 / GStreamer），树莓派 CSI 摄像头（如 IMX219-120 / OV5647）可直接切 `-camera-backend rpicam`（无需 `libcamerify`），详见下文 §5。

```bash
# 1) 烧录 arcade 或 akeman 固件（两车均默认包含 CAP_GIMBAL 与 MODE_OFFBOARD）
./scripts/build.sh
./scripts/flash.sh ./firmware/app/arcade   # 或 ./scripts/flash.sh ./firmware/app/akeman

# 2) 纯图传 / 仅检测观察（不抢占 Offboard，可随时在 PC Qt 视觉页热切到 TRACK）
#    -vision-mode stream 下未传 -model 且默认模型不存在时自动降级为纯图传（has_detector=false）
go run -tags ort ./edge/agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode detect -camera 0 -track-mode gimbal \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx

# 3) 架空车轮，先用纯二维云台（-vision-mode track -track-mode gimbal）标定 YawSign
#    目标右移时镜头应右追；若反向则加 -yaw-sign -1（实车固件默认 YAW_INVERT=true）
go run -tags ort ./edge/agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode track -camera 0 -track-mode gimbal \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx

# 4) 开启二维云台 + 底盘串级跟随（模式 B 带 UDP 中继；模式 C 独立运行加 -listen ""）
#    使用 yolo26n-pose 时支持“单手举过头顶保持 0.5s”切换底盘暂停/恢复（暂停时云台仍追踪操作员）
go run -tags ort ./edge/agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode track -camera 0 -track-mode cascade \
  -model vision/models/yolo26/yolo26n-pose-320.onnx
```

### 4.2 接线要点

- 树莓派独立 5V/3A 供电，与 STM32 **共地**；禁止从 STM32 稳压取电。
- UART 3.3V（115200 8N1）：STM32 TX (`PA9`) → Pi RX (`GPIO15`, Pin 10)，STM32 RX (`PA10`) → Pi TX (`GPIO14`, Pin 8)，严禁 5V 接 `PA10`。蓝牙占 PL011 时改 USB-TTL `-port /dev/ttyUSB0`。

---

## 5. 摄像头选型与 `VFOVDeg` 30 秒标定

| 对比维度         | USB 免驱摄像头（UVC）                                       | CSI 摄像头（IMX219-120 / OV5647）                            |
| ---------------- | ----------------------------------------------------------- | ------------------------------------------------------------ |
| **树莓派接入**   | 默认 `-camera-backend gocv -camera 0`（`/dev/video0`），与 PC 完全一致 | **推荐原生 `-camera-backend rpicam`**（直连 `rpicam-vid`/`libcamera-vid` 原始 YUV420 管道，免 `libcamerify`，支持直接透传硬件 ISP 参数） |
| **二维云台走线** | 软圆线耐俯仰+水平反复弯折（优选轻量裸板模组防 9g 舵机过重） | 扁平排线偏硬易拉扯，须严格收紧软硬限位                       |

树莓派 CSI 摄像头新增原生 `rpicam` 采图参数（`ort` 与 `!ort` 均已声明；默认仍为 `gocv`，不影响 USB 摄像头与 PC 调试）：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `-camera-backend` | `gocv` | `gocv`（默认，OpenCV/V4L2/GStreamer）或 `rpicam`（原生 `rpicam-vid`，自动回退 `libcamera-vid`） |
| `-rpicam-width` | `640` | `rpicam` 原始 YUV420 宽度（正偶数，Pi 4B ISP 建议 64 的倍数，如 `640`/`320`/`1280`） |
| `-rpicam-height` | `480` | `rpicam` 原始 YUV420 高度（正偶数） |
| `-rpicam-fps` | `30` | `rpicam` 采集帧率 |
| `-rpicam-args` | `""` | 透传给 `rpicam-vid` 的硬件 ISP 参数（如 `"--ev 0.8 --metering spot --awb auto"`；禁止覆盖 `--codec`/`-o`/`-t`/`--width`/`--height`/`--framerate`/`--camera` 等管道核心参数） |

```bash
# 推荐：原生 rpicam-vid YUV420 管道驱动 IMX219-120 / OV5647（免 libcamerify，逆光场景透传曝光补偿与点测光）
go run -tags ort ./edge/agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode track -track-mode gimbal \
  -camera-backend rpicam -camera 0 -rotate 180 \
  -rpicam-width 640 -rpicam-height 480 -rpicam-fps 30 \
  -rpicam-args "--ev 0.8 --metering spot" \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx

# 备选（旧方式）：libcamerify 包装或 GStreamer libcamerasrc 管道（走默认 gocv 后端）
libcamerify go run -tags ort ./edge/agent -port /dev/serial0 -vision-mode track -camera 0 -model vision/models/yunet/face_detection_yunet_2026may.onnx
```

### A4 纸 30 秒 `VFOVDeg` 标定法

`vision/follow/params.go` 当前默认 `VFOVDeg = 33.1`（按实测镜头标定；Pi Camera v3 Wide 约 `67°`）。**纯二维云台（`gimbal`）不依赖 `VFOVDeg`**；需底盘前进双估距互验（VETO）或关键点精准米制测距时更换镜头按此法标定（误差 `±3°` 内即可）：

1. 打开 `cmd/preview -camera 0`，将标准 **A4 纸竖放**（高 $H = 29.7\text{ cm}$）前后移动至上下边刚好贴满画幅；

2. 量出镜头到纸面距离 $D$（cm），计算 $\text{VFOVDeg} = 2\arctan\!\big(\frac{29.7}{2D}\big)\cdot\frac{180}{\pi}$（例：`22cm→68°`、`30cm→53°`、`35cm→46°`、`40cm→41°`、`45cm→37°`）：

   ```bash
   python3 -c "import math; D=32.0; print(f'VFOVDeg = {2*math.degrees(math.atan(29.7/(2*D))):.1f}')"
   ```

3. 将结果回填 [`vision/follow/params.go`](../vision/follow/params.go) 的 `VFOVDeg`。

---

## 6. 树莓派 YOLO 模型加速（静态 INT8 量化）

> `vision/detect/` 已实现动态输入分辨率自适配（`256/320/640` 无需改 Go 代码）与 `detect.Detector` 插件接口。树莓派 4B（Cortex-A72 无原生 FP16 指令）不推荐 FP16 或动态 INT8，首选 **静态 QDQ INT8**（模型 ~13MB → ~3.3MB，预期提速 **1.5×–2.2×**，对外输入输出仍为 `float32`，零改 Go 代码；脚本自动排除尾部检测头防框漂移）。

```bash
# 从实拍小车视角视频抽 120 帧校准并量化 + FP32/INT8 对比评测（亦支持 --calib-dir）
python3 scripts/quantize-yolo-int8.py \
  --model vision/models/yolo/yolov8n-320.onnx \
  --output vision/models/yolo/yolov8n-320-int8.onnx \
  --calib-video walk_test.mp4 --num-calib 120 --benchmark
```

**上车验收门槛**（同一段 30s 行人视频用 `cmd/preview -headless` 对比）：① Pi 4B 推理 `< 90 ms/帧`（`≥ 11 fps`）；② 校准集 Top-1 `person` 框与 FP32 平均 IoU `≥ 0.85` 且无频繁 `<300ms` 闪断；③ 油门/转向/俯仰曲线重合、无异常 `VETO`。

---

## 7. 待完成实车检查清单

- [ ] 实测树莓派 4B 整链路推理帧率中位数（对比 `yunet` / `scrfd` / `yolo26n-pose`）。
- [ ] 轮子离地确认前/左/右方向及 `YawSign`（人右移 → 云台右追、左轮快于右轮）。
- [ ] 验证 `yolo26n-pose` 单手举过头顶 0.5s 立刻停车（`PAUSED`、云台继续追踪），放下手后再举手 0.5s 恢复跟随。
- [ ] 验证 `yolo26n-pose` 近距半身入画（`BottomClipped`）时由双肩宽估距触发停车。
- [ ] 人离画后 ~0.3s 停轮、再保持 0.5s 后双轴平滑回中 90°。
- [ ] 停发 DRIVE、保留 PING 超 500ms 确认 STM32 自动 disarm。
- [ ] 声呐正前 20cm 放板立刻停车，移出 ≥38cm 恢复。
- [ ] 上地确认遥测油门不超过 `MaxThrottle = 25`。