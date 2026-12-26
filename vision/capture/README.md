# `vision/capture/` — 相机采集与无撕裂三缓冲帧槽

## 1. 职责边界

- **负责**：屏蔽 GoCV（USB/GStreamer）与树莓派原生 `rpicam-vid`（CSI 硬件 ISP）采图差异，通过三缓冲 `FrameSlot` 与泛化最新值槽 `Slot[T]` 向推理线程提供零撕裂、低拷贝、阻塞唤醒的视频帧。
- **不负责**：图像神经网络预处理与目标检测（归 [vision/detect](../detect/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `slot.go` | 泛型最新值槽 `Slot[T]` 与 SPSC 三缓冲 `FrameSlot`（含 1-buffered 通知通道 `WaitAcquire`，消除忙轮询） |
| `camera_rpicam.go` | `rpicam-vid` YUV420/BGR 管道采集：强制 `Width % 64 == 0` 硬件 stride 对齐、默认 ISP `--rotation 180` 与进程组回收 |
| `rpicam_proc_linux.go` / `rpicam_proc_other.go` | Linux 专用 `Setpgid + Pdeathsig(SIGTERM) + LockOSThread` 防孤儿相机进程，以及跨平台回退实现 |
| `camera_cv.go` | `//go:build ort` GoCV 采图后端与零 `Mat.Clone()` 的 `EncodeRawFrameJPEG` |
| `rotate.go` | 旋转角校验与软件旋转兜底辅助 |
| `capture_test.go` | `FrameSlot` 并发唤醒、参数校验、64B 对齐检查与顽固子进程组强杀单元测试（8 组 `Test*`） |

## 3. 核心数据结构与并发约定

| 类型 | 并发模型 | 关键约束 |
| :--- | :--- | :--- |
| `FrameSlot` | 单生产者 / 单消费者三缓冲 | `Publish` 覆盖闲置缓冲并异步发通知；`WaitAcquire(ctx)` 阻塞唤醒并在 `Release` 前锁定读槽零拷贝 |
| `Slot[T]` | 互斥保护最新值槽 | 用于 `edge/agent` 传递 `stampedVisionCmd` 与 `relay.MediaFrame` |
| `RpicamOptions` | 值配置 | `Width` 须为 64 的倍数、`Height` 须为正偶数，未显式指定旋转时默认硬件 ISP `--rotation 180` |

## 4. 零拷贝采图流

```mermaid
flowchart LR
  Cam["rpicam-vid (ISP 180° + 64B 对齐) / GoCV"] -->|Publish 写空闲槽| Slot["FrameSlot (3 缓冲 + 1-buf notify)"]
  Slot -->|"WaitAcquire(ctx) 零忙等唤醒"| Infer["vision/detect 推理线程"]
  Infer -->|Release 归还读槽| Slot
```

## 5. 对外接口与关键不变量

- **杜绝孤儿相机进程**：Linux 下子进程独立成进程组并设置 `Pdeathsig`，退出时先发 `SIGTERM` 到 `-pgid`，超时后升级 `SIGKILL` 强制清理。
- **硬件卸载优先**：树莓派倒装摄像头默认由 `rpicam-vid --rotation 180` 在 ISP 硬件完成翻转，避免每帧 CPU 拷贝旋转。

## 6. `rpicam` / `camera` / `rotate` 配置与参数约束

### 6.1 `RpicamOptions` 与 `car-agent` CLI 参数映射

`BuildRpicamArgs` 固定生成的子进程基础命令为：

```text
rpicam-vid --codec yuv420 --width <W> --height <H> --framerate <FPS> --nopreview --flush -t 0 -o - [--rotation 180] [--camera <N>] [ExtraArgs...]
```

（若 `PATH` 中无 `rpicam-vid`，`ResolveRpicamBin` 自动回退至 `libcamera-vid`。）

| `RpicamOptions` 字段 | 对应 `car-agent` CLI 参数 | 默认值 | 校验与生效规则 |
| :--- | :--- | :--- | :--- |
| `CameraIndex` | `-camera`（经 `ParseRpicamCameraIndex`） | `0` | 须为非负整数（空串按 `0`）；仅 `>0` 时追加 `--camera <N>` |
| `Width` | `-rpicam-width` | `640`（`DefaultRpicamWidth`） | **必须为 `64` 的正整数倍**（`RpicamStrideAlign = 64`，强制满足树莓派 4B ISP YUV420 行对齐） |
| `Height` | `-rpicam-height` | `480`（`DefaultRpicamHeight`） | 必须为正偶数 |
| `FPS` | `-rpicam-fps` | `30.0`（`DefaultRpicamFPS`） | 必须为有限正数 |
| `RotateDeg` / `KeepZeroRot` | `-rotate`（结合是否显式传参） | `180`（`DefaultRpicamRotateDeg`） | 经 `NormalizeRotateDeg` 归一化到 `{0, 90, 180, 270}`（支持负 90° 倍数）。`RotateDeg == 0 && !KeepZeroRot` 时默认走硬件 `--rotation 180`；显式要 `0°` 须置 `KeepZeroRot = true`（CLI 显式传 `-rotate 0`）；`180°` 自动卸载给硬件 ISP `--rotation 180`（`swRot = 0`）；`90°` / `270°` 交由 `YUV420ToBGR` 单趟定点软件旋转（输出宽高互换） |
| `ExtraArgs` | `-rpicam-args`（经 `SplitArgs`） | `nil`（`""`） | 按空白及单/双引号拆分为 argv 追加至命令末尾；支持校验并拒绝保留参数 |
| `StopGrace` | 内部配置 | `500ms` | 退出时向子进程组发送 `SIGTERM` 的等待宽限期，超时升级 `SIGKILL` |

- **`gocv` 后端（`CaptureLatestWithRotate`）**：`-camera` 为整数字符串时按设备索引打开并请求 `MJPG` `640×480@30fps`、`BufferSize=1`，否则作为设备路径或 GStreamer 管道字符串打开；`-rotate` 默认 `0`（零拷贝），`90/180/270` 由 `RotateMat` 旋转。

### 6.2 禁止通过 `ExtraArgs`（`-rpicam-args`）覆盖的保留参数

`reservedRpicamFlags` 拒绝以下参数（含 `--flag=val` 形式），防止破坏固定长度的 YUV420 原始帧流或与独立配置冲突：

- 内部管道固定：`--codec`、`-o` / `--output`、`-t` / `--timeout`、`-n` / `--nopreview`、`--flush`
- 须走独立参数：`--width`（用 `-rpicam-width`）、`--height`（用 `-rpicam-height`）、`--framerate`（用 `-rpicam-fps`）、`--rotation`（用 `-rotate`）、`--camera`（用 `-camera`）

### 6.3 IMX219 常用 ISP 透传参数示例

- **`--mode 1640:1232:10:P`**（2×2 binning 全画幅 4:3）：搭配 `640×480@30fps` 保持完整视野，避免自动落到中心裁切模式（可用 `rpicam-vid --list-cameras` 查看实际模式）。
- **`--ev <val>`**（曝光补偿，默认 `0`）：逆光/暗光常用 `--ev 0.5` ~ `--ev 1.0`（如 `--ev 0.8`），过曝可设为负值。
- **`--metering <centre|spot|average|custom>`**：默认 `centre`；逆光拍人/人脸建议 `--metering spot` 配合 `--ev 0.8`。

```bash
# 经 car-agent 透传 IMX219 全画幅 + 逆光测光（未传 -rotate 默认硬件 --rotation 180）
./car-agent -port /dev/serial0 -vision-mode detect \
  -camera-backend rpicam -camera 0 -rpicam-width 640 -rpicam-height 480 -rpicam-fps 30 \
  -rpicam-args "--mode 1640:1232:10:P --ev 0.8 --metering spot" \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx
```

## 7. 构建、测试与关联文档

```bash
go test -race -count=1 ./vision/capture
```

- 视觉推理下游：[vision/detect/README.md](../detect/README.md)
- 车端视觉集成与完整 CLI 示例：[edge/agent/README.md](../../edge/agent/README.md)
