// Package detect 提供与具体业务完全解耦的可插拔视觉检测框架与全栈唯一规范 Box 契约。
//
// 依赖边界：本包处于视觉 DAG 最底层，零内部项目依赖（不依赖 follow / relay / transport）。
// 构建标签：
//   - 无 build tag：纯 Go 接口、几何框、双线性预处理、有上限 NMS、插件注册表与 5 个插件后处理；
//   - //go:build ort：通用 ORTDetector 执行底座与惰性 EnsureORT（仅在加载模型时初始化）。
package detect

import (
	"image"
	"runtime"
)

// Kind 标识一个视觉检测器插件类型（如 "yolo"、"ultraface"、"yunet"、"scrfd"、"yolo26pose"）。
type Kind string

// KindAuto 表示根据 ONNX 输入/输出张量签名自动匹配已注册插件。
const KindAuto Kind = "auto"

// TargetProfile 标识检测器输出框对应的物理目标语义（person / face）。
type TargetProfile string

const (
	TargetPerson TargetProfile = "person"
	TargetFace   TargetProfile = "face"
)

// Keypoint 表示检测目标的单个 2D 关键点（原图像素坐标 + 置信度 [0, 1]）。
//   - 人脸 5 点（YuNet / SCRFD）：[0]=右眼(画面左), [1]=左眼(画面右), [2]=鼻尖, [3]=右嘴角, [4]=左嘴角
//   - 人体 17 点（YOLO26n-pose）：标准 COCO-17 顺序（鼻/眼/耳/肩/肘/腕/髋/膝/踝）
type Keypoint struct {
	X    float64 `json:"x"`
	Y    float64 `json:"y"`
	Conf float64 `json:"conf"`
}

// Box 是全栈唯一规范的矩形检测框（原图像素坐标，左上角 + 宽高 + 置信度 + 可选关键点）。
// 直接被 vision/follow、pkg/relay、vision/follow/bridge 与 edge/agent 复用，消除跨层镜像结构体。
type Box struct {
	X         float64    `json:"x"`
	Y         float64    `json:"y"`
	W         float64    `json:"w"`
	H         float64    `json:"h"`
	Score     float64    `json:"score"`
	Keypoints []Keypoint `json:"keypoints,omitempty"`
}

// RawFrame 是连续内存的原始 BGR/BGRA 图像帧，供 DetectBGR 与零拷贝 JPEG 编码复用。
type RawFrame struct {
	W, H   int
	Stride int // 行步长（字节），须 >= W*Ch；<=0 时视作紧凑布局 W*Ch
	Ch     int // 3 (BGR) 或 4 (BGRA)
	Pix    []byte
}

// TensorIO 描述单个 ONNX 输入或输出张量的名称与维度（纯 Go 表达，便于无 ORT 单测布局解析）。
type TensorIO struct {
	Name  string
	Shape []int64
}

// Detector 是所有可插拔视觉检测后端必须实现的统一接口。
// 单实例内部复用预分配输入/输出张量，内部持互斥锁保证并发安全，Close 必须幂等。
type Detector interface {
	Name() string
	Kind() Kind
	Target() TargetProfile
	Detect(img image.Image) ([]Box, error)
	DetectBGR(frame RawFrame) ([]Box, error)
	SetMinScore(score float64)
	Close() error
}

// DefaultORTLib 返回当前平台对应的 ONNX Runtime 动态库默认相对路径；未知平台返回空字符串。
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
