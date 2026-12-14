# 视觉跟随：整车部署、PC 调试、3D 仿真、标定与量化指南

- **定位**：行人 / 人脸视觉跟随的**唯一实操部署文档**（架构、可插拔检测器、三层滤波与二维云台串级原理见 [`vision-design.md`](vision-design.md)）。
- **状态**：纯 Go 单测与 `-race` 已通过，差速固件编过 `targets/bluepill-4k.json`；**实车整车验证（架空/上地）待回填**。
- **核心入口**：
  - 树莓派生产车端中枢：`edge/agent`（`-tags ort -vision`，模式 C 独跑 / 模式 B UDP 中继 + 控制权仲裁 + Fail-Closed 遥测看门狗，详见 [`host-architecture.md`](host-architecture.md)）
  - STM32 固件：`firmware/app/follow`（共享 `apprun.App.Run`、2.5s IWDG、`targets/bluepill-4k.json`）
  - PC 可视化调试：`vision/follow/cmd/preview`（无串口预览 / `-port` 直连 / `-udp` 远程 / `-ws :8765` 3D 桥接）
  - 纯 Go 步进器 & 3D 仿真：`vision/follow/cmd/simstep`、`vision/sim/{sim3d.py,sim3d.html}`

---

## 1. 三块机器与安全边界

- **树莓派 4B（标准 Go linux/arm64 + GoCV + ONNX Runtime 1.22.0）**：`vision/capture` 三缓冲 `FrameSlot` 取 BGR → `vision/detect`（YOLOv8n/YOLO11n 动态 `256/320/640` 或 UltraFace 1MB，3 线程）→ `vision/follow` 纯 Go 控制律 → 每 100ms 发 `CMD_CHASSIS_DRIVE` + 按需发 `CMD_STEERING_ANGLE` / `CMD_STEERING_GIMBAL`；采图序号超 **300ms** 未刷新按 100ms 喂空框停机回中。
- **STM32F103（TinyGo `firmware/app/follow`）**：10ms 主循环，`ArcadeMix` 差速，Offboard 超时 500ms，前向防撞门控统一收口在 `firmware/control/link.go`（`OffboardObstacleGate=true`）：
  - 倒车（`Left+Right<0`）与纯原地旋转（`Left+Right==0`）放行脱困；
  - 净前进且前向 IR 触发（`IRThrottleLimit=0`）或超声 `<350mm`（含 **30mm 滞回**，需 `≥380mm` 解除）：归零并置 `FLAG_OBSTACLE | FLAG_BRAKE`。
  - PCA9685 通道分配（`firmware/app/follow/config.go`）：**ch15 俯仰** `[15°, 175°]`、**ch14 水平** `[10°, 170°]`（`YAW_INVERT=true`）、**ch1 超声舵机**（RC 由 `RY` 控，Offboard/未武装支持 `CMD_SONAR_SET_SERVO`）。
  - 速度环默认沿用 Arcade 初值（`Kp=150, Ki=50, Kd=0`，`MaxPulses 370/370`）；未标定前可先 `closedloop 0`，避免触发 `StallPWM=60`（1s 堵转锁存）。
- **笔记本 / Ubuntu PC**：跑 `go test`、`cmd/preview`、3D 仿真与 `host/desktop/main.py` 远程控制/调参。图像不进 STM32；不做 SLAM / 身份识别。

### 串口会话协议约定
- 进 Offboard 顺序：`SetMode(Offboard)` → `SetReady(1)` → `Drive(0,0)`（均 `Request` 等 `OK`，超时 500ms）；先启串口循环再加载模型/相机。
- 稳态 `Send`：每 100ms 或油门/转向变化立刻发驾驶帧；`PING` 每 200ms 一次（不刷新 500ms 驾驶看门狗）；退出依次发 `Drive(0,0)` → `Stop` → `Disarm` → `Mode(RC)`。
- 遥测 `mode != Offboard`、未武装或 `FAILSAFE`（bit7）置位时，树莓派停止下发非零油门。

---

## 2. PC 调试、实时桥接与 3D 闭环仿真

### 2.1 `UpdateDebug` 桥接协议与 `cmd/preview`
`vision/follow/bridge/server.go`（纯 Go 零依赖，上限 32 订阅者）随 `cmd/preview -ws :8765` 提供 `/ws`（WebSocket，供 `sim3d.html`）、`/events`（2s 保活 SSE，供 `sim3d.py`）与 `/state`（JSON 快照），同步广播 `cmd`（`throttle`/`turn`/`pitch`/`yaw`）、`decision`（`IDLE`/`TRACK`/`VETO`/`HOLD`/`RETURN`、IoU 锁、双路估距、上下沿裁切标志）与 `boxes`/`params`，慢消费者自动丢旧帧不阻塞推理。

```bash
# 1) 无 CGo 纯 Go 单测
go test ./vision/detect/... ./vision/follow/... ./firmware/app/follow/ -count=1

# 2) Ubuntu PC 摄像头/录像实时叠加预览（-detector auto 自动识别 YOLO/UltraFace）
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/ultraface/version-RFB-320.onnx -track-mode gimbal

# 3) 启动实时桥接并联动 Python / 浏览器 3D 闭环仿真
go run -tags ort ./vision/follow/cmd/preview -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx -track-mode cascade -ws :8765
python3 vision/sim/sim3d.py --bridge http://127.0.0.1:8765   # Python 3D 仿真
xdg-open http://127.0.0.1:8765/                              # 浏览器 3D 仿真（或离线打开 vision/sim/sim3d.html）

# 4) 纯 Go NDJSON 单一真相源步进 CLI
go build -o /tmp/simstep ./vision/follow/cmd/simstep
```

双端 3D 仿真器（默认对齐 `VFOV=33.1°`、`Pitch=[15°,175°]`、`PitchMaxDegPerSec=60°/s`、`PitchGain=50`）内置 6 种模式：`circle`（绕圈）、`zigzag`（折线）、`approach`（逼近 + `BottomClipped` + 350mm 声呐门控）、`cross`（双人交叉 IoU 锁）、`manual`（WASD 手控）、`live`（实景反投影桥接）。

---

## 3. 树莓派上车运行与接线

### 3.1 固件烧录与树莓派 `edge/agent` 启动

推理库在仓库 `lib/onnxruntime/libonnxruntime_aarch64.so.1.22.0`（从仓库根启动无需传 `-ort`），`CGO_ENABLED=1`；默认 `-camera 0`（V4L2），GStreamer 管道参考 [`vision/capture/camera_cv.go`](../vision/capture/camera_cv.go)。

```bash
# 1) 烧录 follow 固件
./scripts/build.sh
./scripts/flash.sh ./firmware/app/follow

# 2) 架空车轮，先用纯二维云台（-track-mode gimbal）标定 YawSign
#    目标右移时镜头应右追；若反向则加 -yaw-sign -1（实车固件默认 YAW_INVERT=true）
go run -tags ort ./edge/agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision -camera 0 -track-mode gimbal \
  -model vision/models/ultraface/version-RFB-320.onnx

# 3) 开启二维云台 + 底盘串级跟随（模式 B 带 UDP 中继；模式 C 独立运行加 -listen ""）
go run -tags ort ./edge/agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision -camera 0 -track-mode cascade \
  -model vision/models/yolo/yolov8n-320.onnx
```

### 3.2 接线要点
- 树莓派独立 5V/3A 供电，与 STM32 **共地**；禁止从 STM32 稳压取电。
- UART 3.3V（115200 8N1）：STM32 TX (`PA9`) → Pi RX (`GPIO15`, Pin 10)，STM32 RX (`PA10`) → Pi TX (`GPIO14`, Pin 8)，严禁 5V 接 `PA10`。蓝牙占 PL011 时改 USB-TTL `-port /dev/ttyUSB0`。

---

## 4. 摄像头选型与 `VFOVDeg` 30 秒标定

| 对比维度 | USB 免驱摄像头（UVC，推荐） | OV5647 CSI（500 万 / 65°） |
|---|---|---|
| **树莓派接入** | 即插即用 `/dev/video0`（`-camera 0`），与 PC 完全一致 | Bookworm 下 OpenCV 直读常无图，需 `libcamerify` 或 GStreamer `libcamerasrc` |
| **二维云台走线** | 软圆线耐俯仰+水平反复弯折（优选轻量裸板模组防 9g 舵机过重） | 扁平排线偏硬易拉扯，须严格收紧软硬限位 |

OV5647 在 Bookworm 下无需改 Go 代码，用以下任一方式启动 `edge/agent`：
```bash
# 方式 1：libcamera 兼容包装
libcamerify go run -tags ort ./edge/agent -port /dev/serial0 -vision -camera 0 -model vision/models/yolo/yolov8n-320.onnx
# 方式 2：GStreamer libcamerasrc 管道（需 OpenCV 带 GStreamer）
go run -tags ort ./edge/agent -port /dev/serial0 -vision \
  -camera "libcamerasrc ! video/x-raw,width=640,height=480,framerate=15/1 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1" \
  -model vision/models/yolo/yolov8n-320.onnx
```

### A4 纸 30 秒 `VFOVDeg` 标定法
`vision/follow/params.go` 当前默认 `VFOVDeg = 33.1`（按实测镜头标定；Pi Camera v3 Wide 约 `67°`）。**纯二维云台（`gimbal`）不依赖 `VFOVDeg`**；需底盘前进双估距互验（VETO）时更换镜头按此法标定（误差 `±3°` 内即可）：
1. 打开 `cmd/preview -camera 0`，将标准 **A4 纸竖放**（高 $H = 29.7\text{ cm}$）前后移动至上下边刚好贴满画幅；
2. 量出镜头到纸面距离 $D$（cm），计算 $\text{VFOVDeg} = 2\arctan\!\big(\frac{29.7}{2D}\big)\cdot\frac{180}{\pi}$（例：`22cm→68°`、`30cm→53°`、`35cm→46°`、`40cm→41°`、`45cm→37°`）：
   ```bash
   python3 -c "import math; D=32.0; print(f'VFOVDeg = {2*math.degrees(math.atan(29.7/(2*D))):.1f}')"
   ```
3. 将结果回填 [`vision/follow/params.go`](../vision/follow/params.go) 的 `VFOVDeg`。

---

## 5. 树莓派 YOLO 模型加速（静态 INT8 量化）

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

## 6. 待完成实车检查清单

- [ ] 实测树莓派 4B 整链路推理帧率中位数（公开约 6fps 仅含推理）。
- [ ] 轮子离地确认前/左/右方向及 `YawSign`（人右移 → 云台右追、左轮快于右轮）。
- [ ] 人离画后 ~0.3s 停轮、再保持 0.5s 后双轴平滑回中 90°。
- [ ] 停发 DRIVE、保留 PING 超 500ms 确认 STM32 自动 disarm。
- [ ] 声呐正前 20cm 放板立刻停车，移出 ≥38cm 恢复。
- [ ] 上地确认遥测油门不超过 `MaxThrottle = 25`。
