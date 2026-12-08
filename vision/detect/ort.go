//go:build ort

package detect

import (
	"fmt"
	"sync"

	ort "github.com/yalue/onnxruntime_go"
)

// ============================================================================
// ONNX Runtime 公共初始化、统一会话选项与插件工厂注册表（仅在 -tags ort 编译）
// ============================================================================
//
// 各模型子包（vision/detect/yolo、vision/detect/ultraface 等）在 //go:build ort
// 文件的 init() 中调用 RegisterFactory 注册各自的 ORT 构造函数，并直接复用本文件
// 导出的 EnsureORT / NewDefaultSessionOptions / InspectModelIO，避免重复造轮子。

const (
	// DefaultIntraOpThreads 设为 3：树莓派 4B 共 4 核，预留 1 核给摄像头采集线程、
	// Go GC 与串口 10ms 保活协程，降低线程争抢引起的尾延迟抖动。
	DefaultIntraOpThreads = 3
)

// Factory 是 ORT 检测器插件的工厂函数签名。
// Open() 已完成 ORT 环境初始化和一次 ONNX 元数据探测，并将 inputs/outputs 直接传入。
type Factory func(modelPath string, inputs, outputs []ort.InputOutputInfo) (Detector, error)

var (
	ortInitOnce sync.Once
	ortInitErr  error

	factoryMu sync.RWMutex
	factories = map[Kind]Factory{}
)

// RegisterFactory 注册一个检测器插件的 ONNX Runtime 工厂函数。
// 通常在模型子包的 ort.go 的 init() 中调用。
func RegisterFactory(kind Kind, factory Factory) {
	if kind == "" || kind == KindAuto || factory == nil {
		panic(fmt.Sprintf("detect: invalid factory registration kind=%q", kind))
	}
	factoryMu.Lock()
	defer factoryMu.Unlock()
	factories[kind] = factory
}

// EnsureORT 幂等初始化全局 ONNX Runtime 运行时环境。
// sharedLib 必须与 onnxruntime_go v1.21.0 兼容（本仓库默认提供 1.22.0 CPU 版）。
func EnsureORT(sharedLib string) error {
	if sharedLib == "" {
		return fmt.Errorf("missing libonnxruntime.so path")
	}
	ortInitOnce.Do(func() {
		ort.SetSharedLibraryPath(sharedLib)
		// 将 ORT 环境日志级别设为 Error：屏蔽旧版 ONNX（如 UltraFace 权重将 initializer
		// 放进 graph inputs）启动时的海量 Warning 刷屏，同时保留真正的错误输出。
		ortInitErr = ort.InitializeEnvironment(ort.WithLogLevelError())
	})
	return ortInitErr
}

// NewDefaultSessionOptions 创建本仓库统一的 ORT 会话选项：
//   - IntraOpNumThreads = 3（适配树莓派 4B 四核留核策略）
//   - LogSeverityLevel  = Error（静默无害图优化警告）
func NewDefaultSessionOptions() (*ort.SessionOptions, error) {
	opts, err := ort.NewSessionOptions()
	if err != nil {
		return nil, err
	}
	if err := opts.SetIntraOpNumThreads(DefaultIntraOpThreads); err != nil {
		_ = opts.Destroy()
		return nil, err
	}
	if err := opts.SetLogSeverityLevel(ort.LoggingLevelError); err != nil {
		_ = opts.Destroy()
		return nil, err
	}
	return opts, nil
}

// InspectModelIO 使用安静的会话选项读取 ONNX 模型的输入/输出元信息。
func InspectModelIO(modelPath string) ([]ort.InputOutputInfo, []ort.InputOutputInfo, error) {
	probeOpts, err := NewDefaultSessionOptions()
	if err != nil {
		return nil, nil, err
	}
	defer probeOpts.Destroy()
	return ort.GetInputOutputInfoWithOptions(modelPath, probeOpts)
}

// ToTensorIOs 将 ORT 的 InputOutputInfo 切片转为纯 Go 的 []TensorIO，
// 供各模型插件的纯 Go ParseLayout 与核心包 InferKind 复用。
func ToTensorIOs(infos []ort.InputOutputInfo) []TensorIO {
	out := make([]TensorIO, len(infos))
	for i, info := range infos {
		dims := make([]int64, len(info.Dimensions))
		copy(dims, info.Dimensions)
		out[i] = TensorIO{Name: info.Name, Shape: dims}
	}
	return out
}

// Open 是所有可插拔视觉检测器的统一加载入口。
//
// 执行流程：
//  1. 空 kind 视为 KindAuto；
//  2. 全局一次性初始化 libonnxruntime（EnsureORT）；
//  3. 探测 ONNX 输入/输出元信息（仅读取一次）；
//  4. 若 kind == KindAuto，调用纯 Go 的 InferKind 遍历已注册插件的 Matcher 自动选型；
//  5. 从工厂表取出对应插件构造并返回 Detector。
func Open(kind Kind, modelPath, sharedLib string) (Detector, error) {
	if modelPath == "" {
		return nil, fmt.Errorf("missing ONNX model path")
	}
	resolved, err := NormalizeKind(string(kind))
	if err != nil {
		return nil, err
	}
	if err := EnsureORT(sharedLib); err != nil {
		return nil, err
	}
	inputs, outputs, err := InspectModelIO(modelPath)
	if err != nil {
		return nil, fmt.Errorf("inspect model %s: %w", modelPath, err)
	}

	if resolved == KindAuto {
		resolved, err = InferKind(ToTensorIOs(inputs), ToTensorIOs(outputs))
		if err != nil {
			return nil, fmt.Errorf("model %s: %w", modelPath, err)
		}
	}

	factoryMu.RLock()
	factory, ok := factories[resolved]
	factoryMu.RUnlock()
	if !ok {
		return nil, fmt.Errorf("detector %q is not registered (registered: %v)", resolved, RegisteredKinds())
	}
	return factory(modelPath, inputs, outputs)
}
