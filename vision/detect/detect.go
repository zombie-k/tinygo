// Package detect 提供与具体业务（如小车跟随、串口通信）完全解耦的可插拔视觉检测框架。
//
// 架构分层：
//
//	vision/detect             核心契约（Box、Keypoint、RawFrame、TargetProfile、Detector 接口）、
//	                          通用几何运算（IoU、NMS、ClipBox）、共享预处理、插件注册表与 ORT 公共底座。
//	vision/detect/yolo        YOLOv8n / YOLO11n 行人检测插件（自包含，通过 init 自注册）。
//	vision/detect/ultraface   UltraFace 1MB 人脸检测插件（自包含，通过 init 自注册）。
//	vision/detect/yunet       OpenCV Zoo YuNet (~230KB) 人脸+5点插件（自包含，通过 init 自注册）。
//	vision/detect/scrfd       InsightFace SCRFD-500M 人脸+5点插件（自包含，通过 init 自注册）。
//	vision/detect/yolo26pose  Ultralytics YOLO26n-pose 免NMS行人+17点插件（自包含，通过 init 自注册）。
//
// 构建标签约定：
//   - 无 build tag 文件：纯 Go 实现（接口、几何、注册表、自动判别、各模型前后处理），
//     笔记本 `go test ./vision/detect/...` 无需安装 OpenCV 和 ONNX Runtime。
//   - //go:build ort 文件：仅在链接 libonnxruntime.so 时编译。
package detect

import (
	"image"
	"runtime"
)

// Kind 标识一个视觉检测器插件类型（如 "yolo"、"ultraface"、"yunet"、"scrfd"、"yolo26pose"）。
type Kind string

// KindAuto 表示根据 ONNX 模型的输入/输出张量签名自动匹配已注册插件。
const KindAuto Kind = "auto"

// TargetProfile 标识检测器输出框对应的物理目标语义。
//
// detect 层只声明“检出了什么目标”（人、脸、手、球等），不持有任何与具体业务绑定的
// 控制律参数；下游业务（如 vision/follow）再根据 TargetProfile 决定对应的几何参数。
type TargetProfile string

const (
	// TargetPerson 表示全身行人框（例如 COCO class 0 person / YOLO26n-pose）。
	TargetPerson TargetProfile = "person"

	// TargetFace 表示人脸框（例如 UltraFace / YuNet / SCRFD 输出）。
	TargetFace TargetProfile = "face"
)

// Keypoint 表示检测目标的单个 2D 关键点（原图像素坐标）。
//   - 人脸 5 点（YuNet / SCRFD）：[0]=右眼(画面左侧), [1]=左眼(画面右侧), [2]=鼻尖, [3]=右嘴角, [4]=左嘴角
//   - 人体 17 点（YOLO26n-pose）：标准 COCO-17 顺序（鼻/眼/耳/肩/肘/腕/髋/膝/踝）
type Keypoint struct {
	X, Y float64
	Conf float64 // 单点置信度；无独立单点分数的模型（YuNet/SCRFD）填所属框 Score
}

// Box 是原图像素坐标系下的矩形检测框（左上角 + 宽高 + 置信度 + 可选关键点）。
// 所有检测插件在返回前都必须完成坐标反变换与画幅裁切，确保下游拿到的始终是原图像素坐标。
type Box struct {
	X, Y, W, H float64
	Score      float64
	Keypoints  []Keypoint `json:",omitempty"` // 可选：nil 表示无关键点（旧插件零额外开销）
}

// RawFrame 是连续内存的原始 BGR/BGRA 图像帧（通常直接来自 OpenCV Mat），
// 供各模型插件的 DetectBGR 实现零分配、无接口派发的双线性预处理。
type RawFrame struct {
	W, H   int
	Stride int
	Ch     int // 3 (BGR) 或 4 (BGRA)
	Pix    []byte
}

// TensorIO 描述单个 ONNX 输入或输出张量的名称与静态维度，
// 用纯 Go 结构体表达，便于在无 ORT 依赖的单元测试中验证各插件的布局解析与自动路由。
type TensorIO struct {
	Name  string
	Shape []int64
}

// Detector 是所有可插拔视觉检测后端必须实现的统一接口。
//
// 并发与生命周期约定：
//   - 由 detect.Open(kind, modelPath, sharedLib) 创建；
//   - 单实例内部复用预分配的 ORT 输入/输出张量以实现零每帧堆分配，
//     面向单推理线程，不支持多 goroutine 并发调用 Detect/DetectBGR；
//   - Close() 必须保证幂等安全（重复调用不会二次释放底层 C 句柄）。
type Detector interface {
	// Name 返回包含输入规格的可读名称（如 "yolo(320x320)"、"yunet(320x256)"），
	// 用于启动日志与可视化调试 HUD 显示。
	Name() string

	// Kind 返回当前实例的插件标识（不会返回 KindAuto）。
	Kind() Kind

	// Target 返回当前检测器输出的物理目标语义（如 TargetPerson / TargetFace）。
	Target() TargetProfile

	// Detect 对标准库 image.Image 执行推理（适合静态图片与离线测试）。
	Detect(img image.Image) ([]Box, error)

	// DetectBGR 直接对连续内存 BGR/BGRA 帧执行零分配预处理与推理（实时视频主路径）。
	DetectBGR(frame RawFrame) ([]Box, error)

	// SetMinScore 设置解码阶段的置信度预筛下限，范围 (0, 1)。
	SetMinScore(score float64)

	// Close 幂等释放推理会话与底层张量资源。
	Close() error
}

// DefaultORTLib 返回当前宿主机平台对应的仓库内置 ONNX Runtime 动态库相对路径；
// 未知平台返回空字符串。
func DefaultORTLib() string {
	switch runtime.GOOS {
	case "windows":
		return "lib/onnxruntime/onnxruntime.dll"
	case "linux":
		switch runtime.GOARCH {
		case "amd64":
			return "lib/onnxruntime/libonnxruntime_x64.so.1.22.0"
		case "arm64":
			return "lib/onnxruntime/libonnxruntime_aarch64.so.1.22.0"
		}
	}
	return ""
}
