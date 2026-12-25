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

## 6. 构建、测试与关联文档

```bash
go test -race -count=1 ./vision/capture
```

- 视觉推理下游：[vision/detect/README.md](../detect/README.md)
- 车端视觉集成：[edge/agent/README.md](../../edge/agent/README.md)
