# YOLOv8n 模型瘦身与树莓派 4B 加速方案

- 目标硬件：Raspberry Pi 4B（ARM Cortex-A72，4 核，无独立 GPU/NPU）
- 当前基线：`vision/follow/models/yolov8n-320.onnx`（FP32，约 13 MB，输入 `[1,3,320,320]`，输出 `[1,84,2100]`，ONNX Runtime 1.22.0 CPU，3 线程）
- 配套脚本：[`scripts/quantize-yolo-int8.py`](../scripts/quantize-yolo-int8.py)（支持视频自动抽帧校准、静态 INT8 量化及 FP32/INT8 精度与速度自动对比）

本文档给出 4 级渐进式优化路线、原理取舍、具体涉及的代码改动清单，以及上线前的 A/B 基准验收方法，供按需评估启用。

---

## 1. 路线总览与选型建议

| 优先级 | 优化方案 | 模型体积 | Pi 4B 预期提速 | 精度影响 | 是否需改 Go 代码 |
|---:|---|---:|---:|---|---|
| **P0（首选）** | **静态 INT8 量化（QDQ，320×320）** | ~13 MB → **~3.3 MB** | **1.5× ~ 2.2×** | 极小（person AP 降 <1.5%） | **否（零改动）** |
| **P1（高性价比）** | **降输入分辨率 `320 → 256` + INT8** | ~3.3 MB | 再降 **36% 计算量**（综合 **2.5× ~ 3.2×**） | 远距小目标略降，近中距跟踪几乎无感 | **是**（改 2 处常量 + 单测） |
| **P2（进阶）** | **换装 YOLO11n（256/320 + INT8）** | ~2.6 MB | 比 v8n 再快 ~15% | 同分辨率更高 | 极少（同样 84 通道 `[1,84,N]`） |
| **P3（极限）** | **切换 NCNN ARM 推理后端** | ~2.5 MB | 比 ORT CPU 快 **2× ~ 3×** | 极小 | **大**（替换 `infer_ort.go`） |

### 为什么不推荐动态 INT8 和 FP16？

- **动态 INT8（Dynamic Quantization）**：只量化权重、不校准激活值，对全连接层有效，但 YOLO 95% 以上算力在 `Conv2d` 卷积层，ARM 上收益微弱甚至倒退。
- **FP16**：虽然模型体积减半（~6.5 MB），但树莓派 4B 的 Cortex-A72 **没有 ARMv8.2 FP16 原生指令加速**，ONNX Runtime CPU 执行 FP16 会反复在 FP16/FP32 间转换，实测往往比 FP32 更慢。

---

## 2. 方案一：静态 INT8 量化（零改 Go 代码）

### 2.1 原理与接口兼容性

静态量化使用 **QDQ（QuantizeLinear / DequantizeLinear）** 格式，结合 100~200 张小车真实视角图像（校准集）统计每层激活值的 min/max 范围：

- 模型对外输入仍是 `images: float32[1, 3, 320, 320]`，输出仍是 `output0: float32[1, 84, 2100]`；
- 量化/反量化节点封装在 ONNX 图内部，因此 **`vision/follow` 的 Go 代码无需任何修改**，直接把 `-model` 指向新文件即可。
- 关键细节：脚本中刻意排除最后的检测头（`/model.22/dfl`、`Concat`、`Reshape`、`Sigmoid` 等对量化噪声敏感的尾部节点），只量化主干和颈部的 `Conv` 层，保证检测框坐标不漂移。

### 2.2 使用方法

```bash
# 方式 A：直接从你录制的一段小车视角视频中均匀抽取 120 帧做校准并量化 + 对比评测
python3 scripts/quantize-yolo-int8.py \
  --model vision/follow/models/yolov8n-320.onnx \
  --output vision/follow/models/yolov8n-320-int8.onnx \
  --calib-video walk_test.mp4 \
  --num-calib 120 \
  --benchmark

# 方式 B：使用已有的图片目录做校准
python3 scripts/quantize-yolo-int8.py \
  --model vision/follow/models/yolov8n-320.onnx \
  --output vision/follow/models/yolov8n-320-int8.onnx \
  --calib-dir ./calib_images \
  --benchmark
```

验证与上线（零代码改动）：

```bash
# PC 端用同一段录像对比 FP32 与 INT8 的 INF ms 与检测框稳定性
go run -tags ort ./vision/follow/cmd/follow-preview -video walk_test.mp4 \
  -model vision/follow/models/yolov8n-320-int8.onnx
```

---

## 3. 方案二：输入分辨率 `320 → 256`（需要改动的代码清单）

YOLOv8 三尺度特征图步长为 `8 / 16 / 32`：
- `320×320` 对应锚点数：$40^2 + 20^2 + 10^2 = 1600 + 400 + 100 = 2100$
- `256×256` 对应锚点数：$32^2 + 16^2 + 8^2 = 1024 + 256 + 64 = 1344$（计算量直降 **36%**）

### 3.1 重新导出 256 模型并量化

```bash
python3 - <<'PY'
from ultralytics import YOLO
YOLO("yolov8n.pt").export(format="onnx", imgsz=256, opset=12, dynamic=False, nms=False, half=False)
PY
cp yolov8n.onnx vision/follow/models/yolov8n-256.onnx

python3 scripts/quantize-yolo-int8.py \
  --model vision/follow/models/yolov8n-256.onnx \
  --output vision/follow/models/yolov8n-256-int8.onnx \
  --imgsz 256 --calib-video walk_test.mp4 --benchmark
```

### 3.2 需要修改的 Go 代码位置（共 3 处）

1. **`vision/follow/infer_ort.go`**（建议改为从模型输入张量动态读取，或直接更新常量）：

```go
// 当前（320 固定）：
const (
    yoloInputSize = 320
    yoloAnc       = 2100 // 40*40 + 20*20 + 10*10
)

// 改为支持 256（或按 inputShape[2] 动态计算 anchors = (S/8)^2 + (S/16)^2 + (S/32)^2）：
const (
    yoloInputSize = 256
    yoloAnc       = 1344 // 32*32 + 16*16 + 8*8
)
```

> 更推荐的工程改法：在 `NewDetector` 中通过 ONNX Runtime 查询 `inputInfo[0].Dimensions` 自动读取 `imgSize = int(dims[2])`，并按 `anc = (imgSize/8)*(imgSize/8) + (imgSize/16)*(imgSize/16) + (imgSize/32)*(imgSize/32)` 计算锚点数，这样同一份编译产物就能自由切换 320 和 256 模型而无需重新编译。

2. **`vision/follow/yolo.go`**：`FillInput` / `FillInputBGR`、`DecodeYOLOv8`、`MapBox` 已全部参数化接收 `dstSize` 和 `anchors`，**无需修改逻辑**，只需确保调用方传入对应 `imgSize` 和 `anc`。
3. **`vision/follow/yolo_test.go`**：补充一个 `256×256`（`anchors = 1344`）的解码与 `MapBox` 映射测试用例，保持 320 和 256 双覆盖。

---

## 4. 方案三与方案四（后续评估）

- **YOLO11n 替换**：Ultralytics 导出参数完全相同（`imgsz=320/256, opset=12, dynamic=False, nms=False, half=False`），输出张量同样为 `[1, 84, N]`，前 4 通道 `cx,cy,w,h`、第 5 通道 COCO `person`，可直接复用上述量化脚本与 `vision/follow` 解码器。
- **NCNN 后端**：若未来需要在树莓派 4B 上跑满 20+ fps，可抽象 `type PersonDetector interface { DetectBGR(RawFrame) ([]Box, error); Close() error }`，新增 `infer_ncnn.go`（`//go:build ncnn`）替换 ORT 会话，控制律 `law.go` 与串口 `linkrun.go` 完全不受影响。

---

## 5. 验收指标（决定是否上车的量化门槛）

在树莓派 4B 上对同一段 30 秒实拍行人视频运行 `follow-preview -headless` 对比 FP32 与 INT8：

1. **推理延迟 `INF ms`**：INT8 相对 FP32 明显下降（目标 Pi 4B 上 `< 90 ms/帧`，即 `≥ 11 fps`）。
2. **框稳定性**：校准集上 Top-1 `person` 框与 FP32 的平均 IoU **≥ 0.85**，且无频繁误检/漏检闪断（`< 300ms`）。
3. **控制一致**：油门/转向/俯仰输出趋势与 FP32 基本重合，不触发异常 `VETO`。
