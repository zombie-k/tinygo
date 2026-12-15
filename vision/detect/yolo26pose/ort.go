//go:build ort

package yolo26pose

import (
	"errors"
	"fmt"
	"image"
	"sync"

	ort "github.com/yalue/onnxruntime_go"
	"github.com/zombie-k/tinygo/vision/detect"
)

var _ detect.Detector = (*Detector)(nil)

func init() {
	detect.RegisterFactory(Kind, func(modelPath string, inputs, outputs []ort.InputOutputInfo) (detect.Detector, error) {
		return newFromIO(modelPath, inputs, outputs)
	})
}

// Detector 是基于 ONNX Runtime 的 YOLO26n-pose 免 NMS 行人 + 17 关键点检测器实现。
type Detector struct {
	mu        sync.Mutex
	sess      *ort.AdvancedSession
	opts      *ort.SessionOptions
	input     *ort.Tensor[float32]
	output    *ort.Tensor[float32]
	inputSize int
	maxDet    int
	minScore  float64
}

func newFromIO(modelPath string, inputs, outputs []ort.InputOutputInfo) (*Detector, error) {
	layout, err := ParseLayout(detect.ToTensorIOs(inputs), detect.ToTensorIOs(outputs))
	if err != nil {
		return nil, fmt.Errorf("yolo26pose: %w", err)
	}

	d := &Detector{
		inputSize: layout.InputSize,
		maxDet:    layout.MaxDet,
		minScore:  DefaultDecodeMinScore,
	}
	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, int64(layout.InputSize), int64(layout.InputSize)))
	if err != nil {
		return nil, fmt.Errorf("yolo26pose: create input tensor: %w", err)
	}
	d.input = inTensor
	outTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, int64(layout.MaxDet), RowStride))
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("yolo26pose: create output tensor: %w", err)
	}
	d.output = outTensor
	opts, err := detect.NewDefaultSessionOptions()
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("yolo26pose: create session options: %w", err)
	}
	d.opts = opts
	sess, err := ort.NewAdvancedSession(modelPath,
		[]string{layout.InputName}, []string{layout.OutputName},
		[]ort.Value{inTensor}, []ort.Value{outTensor}, opts)
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("yolo26pose: create session: %w", err)
	}
	d.sess = sess
	return d, nil
}

func (d *Detector) Name() string                 { return fmt.Sprintf("yolo26pose(%dx%d)", d.inputSize, d.inputSize) }
func (d *Detector) Kind() detect.Kind            { return Kind }
func (d *Detector) Target() detect.TargetProfile { return detect.TargetPerson }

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

func (d *Detector) Detect(img image.Image) ([]detect.Box, error) {
	if d == nil {
		return nil, errors.New("yolo26pose: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil || d.output == nil {
		return nil, errors.New("yolo26pose: detector is closed")
	}
	if img == nil {
		return nil, nil
	}
	b := img.Bounds()
	lb, ok := FillInput(img, d.input.GetData(), d.inputSize)
	if !ok {
		return nil, nil
	}
	return d.runAndDecode(lb, float64(b.Dx()), float64(b.Dy()))
}

func (d *Detector) DetectBGR(frame detect.RawFrame) ([]detect.Box, error) {
	if d == nil {
		return nil, errors.New("yolo26pose: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil || d.output == nil {
		return nil, errors.New("yolo26pose: detector is closed")
	}
	lb, ok := FillInputBGR(frame, d.input.GetData(), d.inputSize)
	if !ok {
		return nil, nil
	}
	return d.runAndDecode(lb, float64(frame.W), float64(frame.H))
}

func (d *Detector) runAndDecode(lb detect.Letterbox, frameW, frameH float64) ([]detect.Box, error) {
	if err := d.sess.Run(); err != nil {
		return nil, err
	}
	return Decode(d.output.GetData(), d.maxDet, lb, frameW, frameH, d.minScore), nil
}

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
	if d.output != nil {
		_ = d.output.Destroy()
		d.output = nil
	}
	return err
}
