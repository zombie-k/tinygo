# 视觉检测可插拔架构（`vision/detect`）与 UltraFace 移植详解

本文档面向开发者，系统说明 `vision/` 的**三柱分离架构**（`detect` 感知 / `models` 权重 / `follow` 控制与车端通信 / `sim` 仿真）、Go 驱动自注册可插拔插件机制、从旧仓库 `/home/kekys/github/goface` 移植并重构 **UltraFace（Ultra-Light-Fast-Generic-Face-Detector-1MB）** 的全部算法原理、控制律几何适配公式，以及如何零改动核心代码接入新模型。

> 相关文档：
> - 视觉跟随总体设计、控制律与模型导出：[`../vision/README.md`](../vision/README.md)
> - 树莓派上车与底盘安全门控：[`person-follow.md`](person-follow.md)
> - PC 实时调试与 3D 仿真联动：[`vision-preview-and-sim.md`](vision-preview-and-sim.md)

---

## 1. 架构布局：三柱分离 + Go 驱动自注册

将**视觉检测引擎**与**小车跟随控制律**彻底拆包，形成严格单向依赖（DAG）：

```text
vision/
├── detect/                          # 【独立感知层】零 follow 依赖、零 OpenCV 依赖、可跨项目复用
│   ├── detect.go                    # 核心契约：Box / RawFrame / TargetProfile / Kind / Detector 接口 / TensorIO
│   ├── box.go                       # 共享纯 Go 框运算：IoU / NMS / ClipBox
│   ├── registry.go                  # 纯 Go 驱动注册表：RegisterMatcher / NormalizeKind / InferKind
│   ├── ort.go                       # //go:build ort：ORT 公共初始化、SessionOptions、RegisterFactory、Open()
│   ├── detect_test.go               # 核心框运算与自动路由纯 Go 单测
│   ├── ort_test.go                  # //go:build ort：多模型端到端 ORT 集成测试
│   ├── yolo/                        # 【插件 1】YOLOv8n / YOLO11n 行人检测（完全自包含）
│   │   ├── yolo.go                  # 纯 Go：Letterbox 双线性、Decode、MapBox、ParseLayout + init() 注册 Matcher
│   │   ├── ort.go                   # //go:build ort：ORT 单输出会话 + init() 注册 Factory
│   │   └── yolo_test.go             # 纯 Go 单测
│   └── ultraface/                   # 【插件 2】UltraFace 1MB 人脸检测（完全自包含）
│       ├── ultraface.go             # 纯 Go：直接拉伸双线性、Decode、NMS、ParseLayout + init() 注册 Matcher
│       ├── ort.go                   # //go:build ort：ORT 双输出会话 + init() 注册 Factory
│       └── ultraface_test.go        # 纯 Go 单测
│
├── models/                          # 【统一权重目录】*.onnx 不进 git（vision/models/.gitignore）
│   ├── yolo/
│   │   └── yolov8n-320.onnx
│   └── ultraface/
│       ├── version-RFB-320.onnx
│       ├── version-slim-320.onnx
│       └── version-RFB-640.onnx
│
├── follow/                          # 【瘦身后的跟随控制与车端通信层】不含任何具体模型实现
│   ├── types.go                     # 类型别名：Box / RawFrame / TargetProfile 指向 vision/detect
│   ├── law.go                       # 控制律 + DefaultParams / DefaultFaceParams / DefaultParamsForTarget
│   ├── slot.go / camera_cv.go / rotate.go / sched.go / linkframes.go / linkrun.go / bridge.go
│   └── cmd/
│       ├── follow/                  # 树莓派组合根：按需 blank-import 启用的模型插件
│       └── preview/                 # PC 调试组合根：按需 blank-import 启用的模型插件
│       └── simstep/                 # 纯 Go NDJSON 步进器（单一真相源）
│
└── sim/                             # 【仿真层】3D 闭环仿真器
```

```mermaid
flowchart LR
    subgraph DetectCore["vision/detect（纯视觉核心，无 follow 依赖）"]
        IF["detect.go / box.go<br/>Box / RawFrame / Detector<br/>IoU / NMS / ClipBox"]
        REG["registry.go + ort.go<br/>RegisterMatcher / RegisterFactory<br/>InferKind / Open()"]
    end

    subgraph Plugins["独立模型插件子包（init 自注册，彼此隔离）"]
        PYOLO["vision/detect/yolo<br/>Letterbox + Decode + ORT"]
        PUF["vision/detect/ultraface<br/>Stretch + Dual-Out + ORT"]
        PRET["vision/detect/retinaface<br/>（未来扩展示例）"]
    end

    subgraph Follow["vision/follow（控制律 + 采图 + 串口）"]
        LAW["law.go<br/>DefaultParamsForTarget(TargetProfile)<br/>Tracker.Update / UpdateDebug"]
        LINK["camera_cv.go / slot.go<br/>linkrun.go / bridge.go"]
    end

    subgraph CLI["组合根（edge/agent & cmd/preview）"]
        APP["blank import 启用插件<br/>detect.Open() → follow.Tracker"]
    end

    PYOLO -->|"init() 注册"| REG
    PUF -->|"init() 注册"| REG
    PRET -. "init() 注册" .-> REG
    PYOLO --> IF
    PUF --> IF
    LAW -->|"仅依赖 Box / TargetProfile"| IF
    APP -->|"_ import"| PYOLO
    APP -->|"_ import"| PUF
    APP -->|"detect.Open()"| REG
    APP -->|"[]Box + TargetProfile"| LAW
    APP --> LINK
```

### 为什么这样拆分？

1. **彻底解除概念耦合**：`detect.Detector` 接口不再掺杂小车油门/转向/云台参数（`follow.Params`），只声明纯视觉目标语义 `Target() TargetProfile`（`TargetPerson` / `TargetFace`）。`vision/detect` 成为可独立复用于任何 Go 视觉项目的检测库；`vision/follow` 则通过 `DefaultParamsForTarget(det.Target(), w, h)` 自行映射控制律参数。
2. **严格满足开闭原则（OCP）**：`vision/detect` 核心包**完全不知道 YOLO 或 UltraFace 的存在**。每个模型子包在纯 Go `init()` 中自注册布局匹配器 `MatcherSpec` 与 CLI 别名，在 `//go:build ort` 的 `init()` 中自注册 ORT 工厂 `Factory`。新增第 3、第 4 个模型（如 RetinaFace、SCRFD、YOLOX）时，**只需新建 `vision/detect/<model>/` 并在 `cmd` 增加一行 `_ import`**，`vision/detect` 与 `vision/follow` 零修改。
3. **无 CGo 快速单测**：`vision/detect`、`vision/detect/yolo`、`vision/detect/ultraface`、`vision/follow` 的核心算法和自动路由均可在无 OpenCV / 无 ONNX Runtime 环境下用 `go test ./vision/detect/... ./vision/follow` 毫秒级跑完。

---

## 2. Go 驱动自注册与自动识别机制

### 2.1 应用入口如何按需挂载插件

参照 Go 标准库 `database/sql` / `image/png` 模式，业务入口通过 blank import 决定编进哪些模型插件：

```go
import (
    "github.com/zombie-k/tinygo/vision/detect"
    _ "github.com/zombie-k/tinygo/vision/detect/ultraface" // 启用 UltraFace 人脸插件
    _ "github.com/zombie-k/tinygo/vision/detect/yolo"      // 启用 YOLO 行人插件
    "github.com/zombie-k/tinygo/vision/follow"
)

kind, err := detect.NormalizeKind(*detectorFlag) // 支持 auto / yolo / yolov8 / ultraface / face
det, err := detect.Open(kind, *modelPath, *ortLib)
params := follow.DefaultParamsForTarget(det.Target(), frameW, frameH)
```

### 2.2 `detect.Open` 执行流与 `KindAuto` 路由规则

1. `detect.EnsureORT(sharedLib)`：全局 `sync.Once` 加载 `libonnxruntime`，并设置 `ort.WithLogLevelError()`，屏蔽旧版 UltraFace ONNX 权重（将 initializer 放在 graph inputs 中）启动时的数百行无害警告。
2. `detect.InspectModelIO(modelPath)`：单次读取 ONNX 输入/输出张量名称与静态维度。
3. 若 `kind == detect.KindAuto`，调用纯 Go 的 `detect.InferKind(inputs, outputs)`，遍历所有已注册插件的 `Match` 函数自动匹配：

| 插件子包 | 注册标识 & 别名 | 输入张量签名 | 输出张量签名 | 典型权重（`vision/models/`） |
|---|---|---|---|---|
| [`vision/detect/yolo`](../vision/detect/yolo/yolo.go) | `yolo`（`yolov8`, `yolov8n`, `yolo11`, `yolo11n`） | 1 个 `[1, 3, S, S]`（`S%32==0`） | 1 个 `[1, C, N]` 或 `[1, N, C]`，`C>=5` 且 `N=(S/8)²+(S/16)²+(S/32)²` | `yolo/yolov8n-320.onnx` (`S=320, N=2100`) |
| [`vision/detect/ultraface`](../vision/detect/ultraface/ultraface.go) | `ultraface`（`ultra`, `face`） | 1 个 `[1, 3, H, W]`（`H>0, W>0`） | 2 个：`[1, N, 2]`（`scores`）与 `[1, N, 4]`（`boxes`），`N` 一致且 `>0` | `ultraface/version-RFB-320.onnx` (`320×240, N=4420`)、`version-slim-320.onnx`、`version-RFB-640.onnx` (`640×480, N=17640`) |

4. 从工厂注册表取出匹配插件的 `Factory`，把已探测的 `inputs`/`outputs` 直接透传进去构建会话（避免重复加载模型头）。

> **为什么不用 Go 原生 `plugin`（`.so` 动态插件）？**
> Go 原生 `plugin` 在 ARM64 交叉编译与 CGo（OpenCV + ORT）环境下对工具链和依赖哈希极其敏感，极易运行期 panic；编译期接口 + `init()` 自注册 + 运行期 `Open(kind, model)` 在保持零脆性的同时实现了完全等价的可插拔体验。

---

## 3. UltraFace 核心原理与 YOLO 深度对比

| 维度 | `vision/detect/yolo` | `vision/detect/ultraface` |
|---|---|---|
| **目标类型** | `detect.TargetPerson`（COCO class 0 全身） | `detect.TargetFace`（正脸 / 微侧脸） |
| **权重体积** | ~13 MB（FP32） | ~1.2–1.6 MB（FP32，轻量近 10 倍） |
| **输入形状 (NCHW)** | 正方形 `[1, 3, 320, 320]`（或 256 / 640） | 4:3 矩形 `[1, 3, 240, 320]` 或 `[1, 3, 480, 640]` |
| **缩放策略** | **Letterbox 等比缩放** + 114/255 灰边 | **直接双线性拉伸**，无灰边 |
| **像素归一化** | `RGB / 255.0` → `[0, 1]` | `(RGB - 127.0) / 128.0` → `[-0.992, +1.000]` |
| **输出布局** | 单张量 `[1, 84, 2100]`（像素空间 `cx,cy,w,h` + 80 类分） | 双张量 `scores [1, N, 2]`（Softmax 后背景/人脸概率）+ `boxes [1, N, 4]`（归一化 `x1,y1,x2,y2`） |
| **先验框解码** | Anchor-free 直接输出 | SSD PriorBox 解码与 Softmax **已融进 ONNX 计算图**，直接输出 `[0, 1]` 角点 |
| **映回原图** | `MapBox`: `(v - pad) / scale` + `ClipBox` | 直接 `x * frameW`、`y * frameH` + `ClipBox` |
| **NMS 策略** | `detect.NMS`（默认 IoU = `0.45`） | 候选截断 `CandidateSize=200` + `detect.NMS`（默认 IoU = `0.30`） |

### 3.1 单趟融合双线性预处理原理

[`ultraface.FillInputBGR`](../vision/detect/ultraface/ultraface.go#L196-L275) 将 **Resize + BGR→RGB 交换 + 标准化 + HWC→CHW 重排** 融合在一趟循环里，直接原地写入 ORT 预分配输入张量，零堆分配：

1. **像素中心对齐映射**（与 OpenCV `INTER_LINEAR` 一致，避免半像素左上偏移）：
   $$s_x = (x + 0.5)\cdot\frac{W_{\text{src}}}{W_{\text{dst}}} - 0.5, \qquad s_y = (y + 0.5)\cdot\frac{H_{\text{src}}}{H_{\text{dst}}} - 0.5$$
2. **四邻域双线性插值**（$w_{00}=(1-w_y)(1-w_x),\, w_{01}=(1-w_y)w_x,\, w_{10}=w_y(1-w_x),\, w_{11}=w_y w_x$）并交换 B/R 通道写入 NCHW：
   $$\text{dst}[0\cdot N + \text{idx}] = (R - 127)\cdot\frac{1}{128},\quad \text{dst}[1\cdot N + \text{idx}] = (G - 127)\cdot\frac{1}{128},\quad \text{dst}[2\cdot N + \text{idx}] = (B - 127)\cdot\frac{1}{128}$$

### 3.2 为什么直接拉伸的坐标还原只需要乘 `frameW` / `frameH`？

设原图尺寸为 $(W, H)$、模型输入尺寸为 $(W_m, H_m)$，拉伸无灰边偏移，网络输出的归一化坐标满足：
$$x_{\text{norm}} = \frac{x_{\text{orig}} \cdot (W_m / W)}{W_m} = \frac{x_{\text{orig}}}{W}$$
因此 $x_{\text{orig}} = x_{\text{norm}}\cdot W$、$y_{\text{orig}} = y_{\text{norm}}\cdot H$ 就是精确逆映射（即便 16:9 摄像头喂进 4:3 模型也能准确还原像素坐标）。

---

## 4. 从 `/home/kekys/github/goface` 移植时的逐项工程改进

| 编号 | 原 `goface` 实现的问题 | 本仓库新实现 | 对应代码 |
|---|---|---|---|
| 1 | 每帧 `gocv.NewMat()` + `make([]float32, 3*W*H)` + `copy` 进 ORT 张量（3 次拷贝/分配） | `ultraface.FillInputBGR` 直接从 `RawFrame` 双线性原地写入 `input.GetData()`，**零每帧堆分配** | [`vision/detect/ultraface/ultraface.go`](../vision/detect/ultraface/ultraface.go#L196-L275) |
| 2 | `TopK == 0` 时 NMS 首轮即 `break`（永远最多返回 1 张脸）；`filterByIOU` 每轮分配新切片 | `ultraface.NMS` 明确约定 `topK <= 0` 不截断，并复用共享 `detect.NMS` | [`vision/detect/ultraface/ultraface.go`](../vision/detect/ultraface/ultraface.go#L328-L345) |
| 3 | `common.Detector` 强绑 `gocv.Mat`，无法脱离 OpenCV 跑单测 | `vision/detect/...` 零 OpenCV 依赖，纯 Go 单测毫秒级全覆盖 | [`vision/detect/ultraface/ultraface_test.go`](../vision/detect/ultraface/ultraface_test.go) |
| 4 | 硬编码 `outputs[0]` 为 scores、`outputs[1]` 为 boxes | `ParseLayout` 按末维 `2` vs `4` 动态识别，并按张量名绑定 ORT 输出 | [`vision/detect/ultraface/ultraface.go`](../vision/detect/ultraface/ultraface.go#L64-L115)、[`ort.go`](../vision/detect/ultraface/ort.go#L97-L102) |
| 5 | `decode.go` 硬编码过滤 `< 20px` 人脸框 | 移出检测器，由下游控制律 `Params.MinHeight` 按画幅比例统一过滤 | [`vision/detect/ultraface/ultraface.go`](../vision/detect/ultraface/ultraface.go#L280-L324) |
| 6 | 未设线程数留核、未屏蔽旧版 ONNX initializer 警告刷屏 | `detect.NewDefaultSessionOptions()` 统一 3 线程 + `LoggingLevelError`；`EnsureORT` 设 `WithLogLevelError()` | [`vision/detect/ort.go`](../vision/detect/ort.go#L49-L83) |
| 7 | `Close()` 未置 `nil`，重复调用有二次释放 C 句柄风险 | 全部 `Destroy()` 后立即置 `nil`，保证幂等安全 | [`vision/detect/ultraface/ort.go`](../vision/detect/ultraface/ort.go#L168-L194) |

---

## 5. 控制律几何参数适配（`DefaultParams` vs `DefaultFaceParams`）

`vision/follow/law.go` 同时用两套单目距离做安全互验：
$$d_{\text{box}} = \frac{H_{\text{real}} \cdot f}{h_{\text{box}}}, \qquad d_{\text{pitch}} = \frac{H_{\text{cam}} - H_{\text{targetCenter}}}{\tan(\theta_{\text{dep}})}$$
相对误差超过 40% 时触发 **VETO** 锁死油门。如果把人脸框（真实高约 `220mm`）直接喂给全身行人参数（`PersonHeightMM = 1700`），1.5m 外的人脸会被算成 **11.6m 外**，瞬间触发 VETO 锁死油门。

因此应用入口统一通过 `follow.DefaultParamsForTarget(det.Target(), frameW, frameH)` 自动选配：

| 参数 | `TargetPerson` (`DefaultParams`) | `TargetFace` (`DefaultFaceParams`) | 人脸标定依据（VFOV = 67°） |
|---|---:|---:|---|
| `PersonHeightMM` | `1700` | `220` | 成年人额头到下巴的典型脸高（mm） |
| `TorsoCenterMM` | `850` | `1550` | 站立成年人脸部中心离地高度（mm） |
| `NearHeight` | `0.55` | `0.28` | ~0.60m 处脸高占画幅 28%，油门归零刹停 |
| `FarHeight` | `0.18` | `0.08` | ~2.00m 处脸高占画幅 8%，封顶 `MaxThrottle` |
| `MinHeight` | `0.08` | `0.04` | ~4.00m 处脸高占画幅 4%，过滤远处噪点 |
| `MinScore` | `0.45` | `0.65` | UltraFace Softmax 分数较高，`0.65` 稳压误检（解码预筛 `0.45` 保留调试灰框） |

> **场景边界提醒**：UltraFace 只识别正脸/微侧脸，人转身背对小车时会丢目标并安全停车（适合云台追脸、室内正面互动或高速轻量模式）；背后追人仍推荐切回 YOLO。另地面小车镜头离地 `200mm`、最大仰角 `35°`（`MinPitch=55`），近距站立测试若仰角触顶可切坐姿或拉远至 ~2m，桌面调试可按实际高度微调 `CamHeightMM` / `TorsoCenterMM`。

---

## 6. 如何零改动核心接入第 3 个模型插件？（如 RetinaFace）

1. 新建目录 `vision/detect/retinaface/`：
   - `retinaface.go`（纯 Go）：写 `ParseLayout`、前处理、先验框生成与解码，并在 `init()` 调用 `detect.RegisterMatcher(...)`；
   - `ort.go`（`//go:build ort`）：实现 `detect.Detector`，并在 `init()` 调用 `detect.RegisterFactory(Kind, ...)`；
   - `retinaface_test.go`：写纯 Go 单元测试。
2. 将权重放到 `vision/models/retinaface/*.onnx`。
3. 在需要启用该插件的 `edge/agent/vision_ort.go` 或 `vision/follow/cmd/preview/main.go` 顶部增加一行：
   ```go
   _ "github.com/zombie-k/tinygo/vision/detect/retinaface"
   ```
4. **`vision/detect` 和 `vision/follow` 零代码修改**，直接通过 `-model vision/models/retinaface/xxx.onnx` 运行即可。

---

## 7. 常用命令速查

```bash
# 1. 纯 Go 测试（无需 OpenCV / ONNX Runtime）
go test -v ./vision/detect/... ./vision/follow/ -count=1

# 2. ORT 真实模型端到端集成测试（自动验证 yolo + 3 个 ultraface 权重）
go test -v -tags ort ./vision/detect/... -count=1

# 3. PC 实时预览：UltraFace 人脸跟踪（默认 -detector auto 自动识别 + 自动用 DefaultFaceParams）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/ultraface/version-RFB-320.onnx

# 4. PC 实时预览：极速版 slim-320 + 3D 仿真桥接
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/ultraface/version-slim-320.onnx \
  -ws :8765

# 5. PC 实时预览：切回 YOLOv8n 全身行人（只换 -model）
go run -tags ort ./vision/follow/cmd/preview \
  -camera 0 \
  -model vision/models/yolo/yolov8n-320.onnx

# 6. 树莓派生产进程 / 静态图测试
go run -tags ort ./vision/follow/cmd/follow \
  -image test.jpg \
  -model vision/models/ultraface/version-RFB-320.onnx

go run -tags ort ./vision/follow/cmd/follow \
  -port /dev/serial0 -baud 115200 \
  -model vision/models/ultraface/version-RFB-320.onnx
```
