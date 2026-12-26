# `edge/agent/` — `car-agent` 车端控制权中枢与中继代理

## 1. 职责边界

- **负责**：将 STM32 串口透传至 UDP 订阅者、管理 `OwnerPC` / `OwnerVision` 与四态视觉（`off`/`stream`/`detect`/`track`）的原子转换、维护 `ownerGen` 代际令牌栅栏、执行主动/被动退权逻辑，并在 `-tags ort` 构建下以 100 Hz 驱动视觉跟踪与图传广播。
- **不负责**：检测器推理与跟踪控制律细节（委托 [vision/detect](../../vision/detect/README.md) 与 [vision/follow](../../vision/follow/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `main.go` | CLI 参数解析、rpicam 选项构造与共享 `runCtx` 生命周期编排 `runSession`（防串口断连死锁） |
| `authority.go` | `Hub` 核心状态、`(Owner, VisionMode, ownerGen)` 原子状态机、主动有序三帧退权与被动降级 |
| `serial_bridge.go` | `stm32Port` 接口、唯一受控写栅栏 `sendControlledFrame`（`carMu -> ownerMu.RLock`）、TX 错误统计与遥测缓存 |
| `udp_relay.go` | UDP 订阅者表（3.5s TTL）、`ChanProtoTx`/`ChanAgentCmd` 分发、`req_id` 精确应答与紧凑媒体帧广播 |
| `vision_driver.go` | `Hub.Run` 主运行循环、100 Hz 视觉驱动循环（与 `follow.LinkSched` 协同）及异步退权协程 |
| `vision_ort.go` | `//go:build ort` 视觉插件实现：阻塞唤醒 `FrameSlot.WaitAcquire`、采图前捕获 `ownerGen`、零 `Clone` JPEG 编码 |
| `vision_stub.go` | `//go:build !ort` 无 OpenCV/ORT 时的零依赖编译桩 |
| `hub_test.go` | 控制权并发竞态、串口断连无死锁退出、`req_id` 应答、退权序与 TX 错误计数单测（6 组 `Test*`） |

## 3. 核心锁序与代际令牌不变量

| 锁 / 令牌 | 级别 / 语义 | 严格不变量 |
| :--- | :--- | :--- |
| `carMu -> ownerMu.RLock` | 唯一合法嵌套锁序 | 严禁在持有 `ownerMu` 时再去获取 `carMu`，杜绝 AB-BA 死锁 |
| `ownerGen uint64` | 单调递增代际号 | 视觉采图前捕获 `gen`，写入指令槽与串口落盘双重校验 `owner==Vision && ownerGen==gen` |
| `stm32Mu` | 遥测快照读写锁 | 仅保护 `stm32Tel` 值拷贝（1.5s 过期），不与 I/O 锁嵌套 |
| `subMu` / `udpMu` | 订阅表与 UDP 写锁 | 广播先在 `subMu.RLock` 下拷贝快照再发包 |

## 4. 控制权与退权状态流

```mermaid
flowchart LR
  Track["OwnerVision + VisionTrack"] -->|"PC 主动切 PC / Detect / Stream"| Active["pendingRelease → 异步有序三帧: Drive(0,0) → Arm(false) → Mode(RC)"]
  Track -->|"PC 急停 / PS2 抢占 / 串口异常"| Passive["dropVisionToPC (被动降级, 不发 Mode(RC), 防覆写 PS2)"]
  PC["OwnerPC + Off/Stream/Detect"] -->|"PC 请求 VisionTrack"| Enter["ownerGen++ → ClearVisionCommand → ResetTracker"]
  Enter --> Track
```

## 5. 对外接口与关键不变量

- **不变量 `VisionTrack <=> OwnerVision`**：切换至 `track` 必伴随 `OwnerVision` 并清空旧指令槽/复位跟踪器；切换至 `detect`/`stream`/`off` 必退回 `OwnerPC`。
- **急停最高优先**：PC 发来 `System.Stop` / `Chassis.Stop` 时无论当前 Owner 为何均经 `sendCarFrame` 立即直通 STM32 并触发被动降级。
- **零 300B JSON 遥测膨胀**：媒体帧将缓存的 `protocol.Telemetry` 编码为 24B 原生二进制附于 `[meta_json]` 与 `[jpeg]` 之间。

## 6. 相机采集（`rpicam` / `camera` / `rotate`）CLI 参数与透传用法

以下命令参数定义于 `edge/agent/main.go`（`ort` 与 `!ort` 均声明，启用非 `off` 视觉形态时生效），底层校验与参数拼装由 [`vision/capture`](../../vision/capture/README.md) 执行：

### 6.1 CLI 参数一览

| 参数 | 默认值 | 作用与约束 |
| :--- | :--- | :--- |
| `-camera` | `"0"` | 摄像头输入源：`gocv` 后端支持整数设备号（如 `0`，自动请求 MJPG `640×480@30fps`、`BufferSize=1`）或 GStreamer 管道/设备路径字符串；`rpicam` 后端须为非负整数 CSI 索引（`""` 或 `"0"` 均表示 0 号相机，仅 `>0` 时追加 `--camera <N>`，传 `/dev/video0` 会报错） |
| `-camera-backend` | `gocv` | 采图后端（忽略大小写，空值等价 `gocv`）：`gocv`（OpenCV/V4L2/GStreamer，适合 USB 摄像头与 PC 调试）或 `rpicam`（树莓派原生 `rpicam-vid` YUV420 管道，自动回退 `libcamera-vid`，无需 `libcamerify`） |
| `-rpicam-width` | `640` | `rpicam` 原始 YUV420 输出宽度（像素），**强制为 `64` 的正整数倍**（树莓派 4B ISP 64B stride 对齐，常用 `320` / `640` / `1280`，非 64 倍数直接拒绝启动）；对应 `--width` |
| `-rpicam-height` | `480` | `rpicam` 原始 YUV420 输出高度（像素），**须为正偶数**；对应 `--height` |
| `-rpicam-fps` | `30` | `rpicam` 采集帧率（`float64`，须为有限正数）；对应 `--framerate` |
| `-rpicam-args` | `""` | 透传给 `rpicam-vid` / `libcamera-vid` 的额外硬件 ISP 参数字符串（支持空白分隔、单/双引号及双引号内反斜杠转义，原样追加至子进程命令末尾） |
| `-rotate` | `0`（`rpicam` 未显式指定时生效 `180`） | 画面顺时针旋转角度，须为 `90` 的整数倍并归一化到 `0 / 90 / 180 / 270`（支持负角度，如 `-90` → `270`）。<br>• `gocv` 后端：默认 `0`（零拷贝），其余角度走 `RotateMat`。<br>• `rpicam` 后端：未显式传入 `-rotate` 时默认启用硬件 ISP `--rotation 180`（适配倒装 CSI 模组，零 CPU 旋转开销）；**正装 CSI 模组需 `0°` 时必须显式传 `-rotate 0`**；`90` / `270` 由 `YUV420ToBGR` 单趟软件旋转完成（输出宽高互换） |

> **禁止经 `-rpicam-args` 覆盖的保留参数**（包含 `--flag` 与 `--flag=value` 形式，违者启动报错）：`--codec`、`-o` / `--output`、`-t` / `--timeout`、`--width`、`--height`、`--framerate`、`--rotation`、`-n` / `--nopreview`、`--flush`、`--camera`。请改用上方对应 CLI 参数（如 `-rpicam-width`、`-rotate`、`-camera`）。

### 6.2 IMX219 常用 ISP 透传参数（`-rpicam-args`）

树莓派 Camera Module v2（IMX219 / IMX219-120）在 `rpicam` 模式下可通过 `-rpicam-args` 直接控制硬件 ISP：

| `rpicam-vid` 参数 | 常用取值 | 说明与典型场景 |
| :--- | :--- | :--- |
| `--mode` | `1640:1232:10:P`（或 `1640:1232`） | **推荐**：IMX219 2×2 binning 全画幅 4:3 readout 模式，与 `640×480` 同比例、不裁切视野且可跑满 30fps（避免默认自动选到 640×480 中心裁切模式导致视野骤缩）；可用 `rpicam-vid --list-cameras` 查看本机传感器模式列表 |
| `--ev` | `-1.0` ~ `+2.0`（默认 `0`） | 曝光补偿（EV 档）：室内逆光/背窗拍人常用 `--ev 0.5` ~ `--ev 1.0`（如 `--ev 0.8`），强光过曝可设负值（如 `--ev -0.5`） |
| `--metering` | `centre` / `spot` / `average` / `custom` | 测光模式：默认 `centre`（中央加权）；逆光主体发黑时改 `spot`（点测光）配合 `--ev 0.8` 提亮中心目标；光照均匀场景可用 `average` |

### 6.3 透传运行示例

```bash
# 1) 树莓派倒装 IMX219 CSI 相机（省略 -rotate 自动启用硬件 ISP --rotation 180）
#    透传全画幅 4:3 传感器模式 + 逆光曝光补偿与点测光
./car-agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode track -track-mode gimbal \
  -camera-backend rpicam -camera 0 \
  -rpicam-width 640 -rpicam-height 480 -rpicam-fps 30 \
  -rpicam-args "--mode 1640:1232:10:P --ev 0.8 --metering spot" \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx

# 2) 正装 CSI 相机需要 0° 不翻转（必须显式传 -rotate 0，关闭默认硬件 180°）
./car-agent -port /dev/serial0 -baud 115200 -listen :9000 \
  -vision-mode detect \
  -camera-backend rpicam -camera 0 -rotate 0 \
  -rpicam-args "--mode 1640:1232:10:P --ev 0.5 --metering centre" \
  -model vision/models/yolo/yolov8n-320.onnx

# 3) USB 摄像头或 GStreamer 管道（默认 -camera-backend gocv，-rotate 默认 0）
./car-agent -port /dev/ttyUSB0 -baud 115200 -listen :9000 \
  -vision-mode stream -model "" -camera 0 -rotate 180
```

## 7. 构建、运行与关联文档

```bash
# 无视觉纯中继构建与竞态测试
go test -race -count=1 ./edge/agent
go build -o /tmp/car-agent ./edge/agent

# 树莓派完整视觉版（需 opencv4 + onnxruntime）
go build -tags ort -o /tmp/car-agent ./edge/agent
./car-agent -port /dev/serial0 -baud 115200 -listen :9000 -vision-mode detect -camera-backend rpicam -model vision/models/yolo/yolov8n-320.onnx
```

- 相机采集与 `rpicam` 管道实现：[vision/capture/README.md](../../vision/capture/README.md)
- Relay v2 信道与 `req_id` 协议：[docs/protocol.md](../../docs/protocol.md)
- 全栈架构与锁序设计：[docs/architecture.md](../../docs/architecture.md)
