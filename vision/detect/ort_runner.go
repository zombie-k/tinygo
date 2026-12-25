//go:build ort

package detect

import (
	"errors"
	"fmt"
	"image"
	"sync"

	ort "github.com/yalue/onnxruntime_go"
)

// DefaultIntraOpThreads 设为 3：树莓派 4B 四核中预留 1 核给相机采集、Go GC 与串口 10ms 保活协程。
const DefaultIntraOpThreads = 3

// Factory 是 ORT 检测器插件的工厂函数签名。
type Factory func(modelPath string, inputs, outputs []ort.InputOutputInfo) (Detector, error)

var (
	ortInitOnce sync.Once
	ortInitErr  error

	factoryMu sync.RWMutex
	factories = map[Kind]Factory{}
)

// RegisterFactory 注册检测器插件的 ORT 工厂函数。
func RegisterFactory(kind Kind, factory Factory) {
	if kind == "" || kind == KindAuto || factory == nil {
		panic(fmt.Sprintf("detect: invalid factory registration kind=%q", kind))
	}
	factoryMu.Lock()
	defer factoryMu.Unlock()
	factories[kind] = factory
}

// EnsureORT 惰性且幂等地初始化全局 ONNX Runtime 环境（仅在真正加载模型时调用，无 -model 纯 STREAM 零 ORT 开销）。
func EnsureORT(sharedLib string) error {
	if sharedLib == "" {
		return errors.New("detect: missing libonnxruntime.so path")
	}
	ortInitOnce.Do(func() {
		ort.SetSharedLibraryPath(sharedLib)
		ortInitErr = ort.InitializeEnvironment(ort.WithLogLevelError())
	})
	return ortInitErr
}

// NewDefaultSessionOptions 创建仓库统一的 ORT 会话选项（3 线程 + Error 日志级别）。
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

// InspectModelIO 读取 ONNX 模型的输入/输出元信息。
func InspectModelIO(modelPath string) ([]ort.InputOutputInfo, []ort.InputOutputInfo, error) {
	probeOpts, err := NewDefaultSessionOptions()
	if err != nil {
		return nil, nil, err
	}
	defer probeOpts.Destroy()
	return ort.GetInputOutputInfoWithOptions(modelPath, probeOpts)
}

// ToTensorIOs 将 ORT InputOutputInfo 转换为纯 Go 的 []TensorIO。
func ToTensorIOs(infos []ort.InputOutputInfo) []TensorIO {
	out := make([]TensorIO, len(infos))
	for i, info := range infos {
		dims := make([]int64, len(info.Dimensions))
		copy(dims, info.Dimensions)
		out[i] = TensorIO{Name: info.Name, Shape: dims}
	}
	return out
}

// Open 是所有可插拔视觉检测器的统一加载入口（惰性 EnsureORT -> 探测 IO -> 可选自动判型 -> 构造插件）。
func Open(kind Kind, modelPath, sharedLib string) (Detector, error) {
	if modelPath == "" {
		return nil, errors.New("detect: missing ONNX model path")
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

// DecodeContext 携带推理完成后交给薄插件 Decode 钩子的画幅、几何映射与阈值上下文。
type DecodeContext struct {
	FrameW   float64
	FrameH   float64
	LB       Letterbox
	MinScore float64
}

// ORTDetectorConfig 描述一个薄插件向通用 ORTDetector 声明的会话规格与解码钩子。
//   - 若 OutputShapes 非空且长度等于 OutputNames，则使用静态预分配输出张量的 AdvancedSession（零每帧张量分配）；
//   - 若 OutputShapes 为空，则使用 DynamicAdvancedSession（兼容动态输出维度模型，如 SCRFD）。
type ORTDetectorConfig struct {
	Kind            Kind
	Name            string
	Target          TargetProfile
	ModelPath       string
	InputName       string
	InputW          int
	InputH          int
	OutputNames     []string
	OutputShapes    []ort.Shape
	Preprocess      PreprocessSpec
	DefaultMinScore float64
	Decode          func(outputs [][]float32, ctx DecodeContext) ([]Box, error)
}

// ORTDetector 是 5 个视觉插件共用的通用 ONNX Runtime 执行底座，统一承担互斥串行化、
// 静态/动态会话管理、融合双线性预处理与幂等资源释放，消除各插件 ~75% 样板代码。
type ORTDetector struct {
	mu          sync.Mutex
	kind        Kind
	name        string
	target      TargetProfile
	inputW      int
	inputH      int
	preproc     PreprocessSpec
	minScore    float64
	decode      func(outputs [][]float32, ctx DecodeContext) ([]Box, error)
	opts        *ort.SessionOptions
	input       *ort.Tensor[float32]
	staticSess  *ort.AdvancedSession
	dynamicSess *ort.DynamicAdvancedSession
	staticOuts  []*ort.Tensor[float32]
	outCount    int
	outSlices   [][]float32
}

var _ Detector = (*ORTDetector)(nil)

// NewORTDetector 根据 cfg 创建通用 ORTDetector（自动区分静态预分配输出或动态输出会话）。
func NewORTDetector(cfg ORTDetectorConfig) (*ORTDetector, error) {
	if cfg.Decode == nil {
		return nil, fmt.Errorf("%s: nil Decode hook", cfg.Kind)
	}
	if cfg.InputW <= 0 || cfg.InputH <= 0 || len(cfg.OutputNames) == 0 {
		return nil, fmt.Errorf("%s: invalid input/output config", cfg.Kind)
	}
	dynamic := len(cfg.OutputShapes) == 0
	if !dynamic && len(cfg.OutputShapes) != len(cfg.OutputNames) {
		return nil, fmt.Errorf("%s: output shapes count %d != names count %d", cfg.Kind, len(cfg.OutputShapes), len(cfg.OutputNames))
	}

	d := &ORTDetector{
		kind:      cfg.Kind,
		name:      cfg.Name,
		target:    cfg.Target,
		inputW:    cfg.InputW,
		inputH:    cfg.InputH,
		preproc:   cfg.Preprocess,
		minScore:  cfg.DefaultMinScore,
		decode:    cfg.Decode,
		outCount:  len(cfg.OutputNames),
		outSlices: make([][]float32, len(cfg.OutputNames)),
	}
	if d.name == "" {
		d.name = fmt.Sprintf("%s(%dx%d)", cfg.Kind, cfg.InputW, cfg.InputH)
	}

	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, int64(cfg.InputH), int64(cfg.InputW)))
	if err != nil {
		return nil, fmt.Errorf("%s: create input tensor: %w", cfg.Kind, err)
	}
	d.input = inTensor

	opts, err := NewDefaultSessionOptions()
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("%s: create session options: %w", cfg.Kind, err)
	}
	d.opts = opts

	if dynamic {
		sess, err := ort.NewDynamicAdvancedSession(cfg.ModelPath, []string{cfg.InputName}, cfg.OutputNames, opts)
		if err != nil {
			_ = d.Close()
			return nil, fmt.Errorf("%s: create dynamic session: %w", cfg.Kind, err)
		}
		d.dynamicSess = sess
		return d, nil
	}

	outVals := make([]ort.Value, len(cfg.OutputShapes))
	d.staticOuts = make([]*ort.Tensor[float32], len(cfg.OutputShapes))
	for i, sh := range cfg.OutputShapes {
		t, err := ort.NewEmptyTensor[float32](sh)
		if err != nil {
			_ = d.Close()
			return nil, fmt.Errorf("%s: create output tensor %q: %w", cfg.Kind, cfg.OutputNames[i], err)
		}
		d.staticOuts[i] = t
		outVals[i] = t
	}
	sess, err := ort.NewAdvancedSession(cfg.ModelPath,
		[]string{cfg.InputName}, cfg.OutputNames,
		[]ort.Value{inTensor}, outVals, opts)
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("%s: create session: %w", cfg.Kind, err)
	}
	d.staticSess = sess
	return d, nil
}

func (d *ORTDetector) Name() string          { return d.name }
func (d *ORTDetector) Kind() Kind            { return d.kind }
func (d *ORTDetector) Target() TargetProfile { return d.target }

func (d *ORTDetector) SetMinScore(score float64) {
	if d == nil {
		return
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if score > 0 && score < 1 {
		d.minScore = score
	}
}

func (d *ORTDetector) Detect(img image.Image) ([]Box, error) {
	if d == nil {
		return nil, errors.New("detect: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.input == nil || (d.staticSess == nil && d.dynamicSess == nil) {
		return nil, fmt.Errorf("%s: detector is closed", d.kind)
	}
	if img == nil {
		return nil, nil
	}
	b := img.Bounds()
	lb, ok := FillTensorImage(img, d.input.GetData(), d.inputW, d.inputH, d.preproc)
	if !ok {
		return nil, nil
	}
	return d.runLocked(lb, float64(b.Dx()), float64(b.Dy()))
}

func (d *ORTDetector) DetectBGR(frame RawFrame) ([]Box, error) {
	if d == nil {
		return nil, errors.New("detect: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.input == nil || (d.staticSess == nil && d.dynamicSess == nil) {
		return nil, fmt.Errorf("%s: detector is closed", d.kind)
	}
	lb, ok := FillTensorBGR(frame, d.input.GetData(), d.inputW, d.inputH, d.preproc)
	if !ok {
		return nil, nil
	}
	return d.runLocked(lb, float64(frame.W), float64(frame.H))
}

func (d *ORTDetector) runLocked(lb Letterbox, frameW, frameH float64) ([]Box, error) {
	dctx := DecodeContext{
		FrameW:   frameW,
		FrameH:   frameH,
		LB:       lb,
		MinScore: d.minScore,
	}
	if d.staticSess != nil {
		if err := d.staticSess.Run(); err != nil {
			return nil, err
		}
		for i, t := range d.staticOuts {
			d.outSlices[i] = t.GetData()
		}
		return d.decode(d.outSlices, dctx)
	}

	dynVals := make([]ort.Value, d.outCount)
	defer func() {
		for _, v := range dynVals {
			if v != nil {
				_ = v.Destroy()
			}
		}
	}()
	if err := d.dynamicSess.Run([]ort.Value{d.input}, dynVals); err != nil {
		return nil, err
	}
	for i, v := range dynVals {
		t, ok := v.(*ort.Tensor[float32])
		if !ok {
			return nil, fmt.Errorf("%s: unexpected output tensor type at index %d", d.kind, i)
		}
		d.outSlices[i] = t.GetData()
	}
	return d.decode(d.outSlices, dctx)
}

// Close 幂等释放会话、选项与全部输入/输出张量。
func (d *ORTDetector) Close() error {
	if d == nil {
		return nil
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	var err error
	if d.staticSess != nil {
		err = d.staticSess.Destroy()
		d.staticSess = nil
	}
	if d.dynamicSess != nil {
		if derr := d.dynamicSess.Destroy(); err == nil {
			err = derr
		}
		d.dynamicSess = nil
	}
	if d.opts != nil {
		_ = d.opts.Destroy()
		d.opts = nil
	}
	if d.input != nil {
		_ = d.input.Destroy()
		d.input = nil
	}
	for i, t := range d.staticOuts {
		if t != nil {
			_ = t.Destroy()
			d.staticOuts[i] = nil
		}
	}
	d.staticOuts = nil
	return err
}
