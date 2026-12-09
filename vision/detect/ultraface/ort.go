//go:build ort

package ultraface

import (
	"errors"
	"fmt"
	"image"
	"sync"

	ort "github.com/yalue/onnxruntime_go"
	"github.com/zombie-k/tinygo/vision/detect"
)

// 编译期接口断言：确保 *Detector 完整实现 detect.Detector。
var _ detect.Detector = (*Detector)(nil)

func init() {
	// 将 UltraFace ORT 推理工厂注册到 detect 注册表。
	detect.RegisterFactory(Kind, func(modelPath string, inputs, outputs []ort.InputOutputInfo) (detect.Detector, error) {
		return newFromIO(modelPath, inputs, outputs)
	})
}

// Detector 是基于 ONNX Runtime 的 UltraFace 人脸检测器实现。
type Detector struct {
	mu            sync.Mutex
	sess          *ort.AdvancedSession
	opts          *ort.SessionOptions
	input         *ort.Tensor[float32]
	scoresOut     *ort.Tensor[float32]
	boxesOut      *ort.Tensor[float32]
	inputW        int
	inputH        int
	numAnchors    int
	minScore      float64
	nmsIoU        float64
	candidateSize int
	topK          int
}

// New 直接加载 UltraFace ONNX 模型并创建检测器（不经过自动路由）。
func New(modelPath, sharedLib string) (*Detector, error) {
	if err := detect.EnsureORT(sharedLib); err != nil {
		return nil, err
	}
	inputs, outputs, err := detect.InspectModelIO(modelPath)
	if err != nil {
		return nil, err
	}
	return newFromIO(modelPath, inputs, outputs)
}

func newFromIO(modelPath string, inputs, outputs []ort.InputOutputInfo) (*Detector, error) {
	layout, err := ParseLayout(detect.ToTensorIOs(inputs), detect.ToTensorIOs(outputs))
	if err != nil {
		return nil, fmt.Errorf("ultraface: %w", err)
	}

	inName := inputs[0].Name
	if inName == "" {
		inName = "input"
	}
	scoresInfo := outputs[layout.ScoresIndex]
	boxesInfo := outputs[layout.BoxesIndex]
	scoresName := scoresInfo.Name
	if scoresName == "" {
		scoresName = "scores"
	}
	boxesName := boxesInfo.Name
	if boxesName == "" {
		boxesName = "boxes"
	}

	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, int64(layout.InputH), int64(layout.InputW)))
	if err != nil {
		return nil, fmt.Errorf("ultraface: create input tensor: %w", err)
	}
	scoresTensor, err := ort.NewEmptyTensor[float32](scoresInfo.Dimensions)
	if err != nil {
		_ = inTensor.Destroy()
		return nil, fmt.Errorf("ultraface: create scores tensor: %w", err)
	}
	boxesTensor, err := ort.NewEmptyTensor[float32](boxesInfo.Dimensions)
	if err != nil {
		_ = inTensor.Destroy()
		_ = scoresTensor.Destroy()
		return nil, fmt.Errorf("ultraface: create boxes tensor: %w", err)
	}
	opts, err := detect.NewDefaultSessionOptions()
	if err != nil {
		_ = inTensor.Destroy()
		_ = scoresTensor.Destroy()
		_ = boxesTensor.Destroy()
		return nil, fmt.Errorf("ultraface: create session options: %w", err)
	}

	// 按张量名字显式绑定输出，免疫导出时 scores/boxes 顺序互换。
	sess, err := ort.NewAdvancedSession(modelPath,
		[]string{inName}, []string{scoresName, boxesName},
		[]ort.Value{inTensor}, []ort.Value{scoresTensor, boxesTensor}, opts)
	if err != nil {
		_ = opts.Destroy()
		_ = inTensor.Destroy()
		_ = scoresTensor.Destroy()
		_ = boxesTensor.Destroy()
		return nil, fmt.Errorf("ultraface: create session: %w", err)
	}

	return &Detector{
		sess:          sess,
		opts:          opts,
		input:         inTensor,
		scoresOut:     scoresTensor,
		boxesOut:      boxesTensor,
		inputW:        layout.InputW,
		inputH:        layout.InputH,
		numAnchors:    layout.NumAnchors,
		minScore:      DefaultDecodeMinScore,
		nmsIoU:        DefaultNMSIoU,
		candidateSize: DefaultCandidateSize,
		topK:          0,
	}, nil
}

// Name 返回模型可读名称，如 "ultraface(320x240)" 或 "ultraface(640x480)"。
func (d *Detector) Name() string {
	return fmt.Sprintf("ultraface(%dx%d)", d.inputW, d.inputH)
}

// Kind 返回 ultraface.Kind。
func (d *Detector) Kind() detect.Kind {
	return Kind
}

// Target 返回 detect.TargetFace。
func (d *Detector) Target() detect.TargetProfile {
	return detect.TargetFace
}

// SetMinScore 设置解码置信度预筛下限，范围 (0, 1)。
func (d *Detector) SetMinScore(score float64) {
	if d == nil {
		return
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if score > 0 && score < 1 {
		d.minScore = score
	}
}

// Detect 对标准库 image.Image 执行前处理、推理与解码。
func (d *Detector) Detect(img image.Image) ([]detect.Box, error) {
	if d == nil {
		return nil, errors.New("ultraface: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil || d.scoresOut == nil || d.boxesOut == nil {
		return nil, errors.New("ultraface: detector is closed")
	}
	if img == nil {
		return nil, nil
	}
	b := img.Bounds()
	if !FillInput(img, d.input.GetData(), d.inputW, d.inputH) {
		return nil, nil
	}
	return d.runAndDecode(float64(b.Dx()), float64(b.Dy()))
}

// DetectBGR 直接对连续 BGR/BGRA 帧执行零分配双线性拉伸与推理。
func (d *Detector) DetectBGR(frame detect.RawFrame) ([]detect.Box, error) {
	if d == nil {
		return nil, errors.New("ultraface: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil || d.scoresOut == nil || d.boxesOut == nil {
		return nil, errors.New("ultraface: detector is closed")
	}
	if !FillInputBGR(frame, d.input.GetData(), d.inputW, d.inputH) {
		return nil, nil
	}
	return d.runAndDecode(float64(frame.W), float64(frame.H))
}

func (d *Detector) runAndDecode(frameW, frameH float64) ([]detect.Box, error) {
	if err := d.sess.Run(); err != nil {
		return nil, err
	}
	minSc := d.minScore
	if minSc <= 0 {
		minSc = DefaultDecodeMinScore
	}
	boxes := Decode(d.scoresOut.GetData(), d.boxesOut.GetData(), d.numAnchors, frameW, frameH, minSc)
	return NMS(boxes, d.nmsIoU, d.candidateSize, d.topK), nil
}

// Close 幂等释放推理会话与张量资源。
func (d *Detector) Close() error {
	if d == nil {
		return nil
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	var err error
	if d.sess != nil {
		err = d.sess.Destroy()
		d.sess = nil
	}
	if d.opts != nil {
		_ = d.opts.Destroy()
		d.opts = nil
	}
	if d.input != nil {
		_ = d.input.Destroy()
		d.input = nil
	}
	if d.scoresOut != nil {
		_ = d.scoresOut.Destroy()
		d.scoresOut = nil
	}
	if d.boxesOut != nil {
		_ = d.boxesOut.Destroy()
		d.boxesOut = nil
	}
	return err
}
