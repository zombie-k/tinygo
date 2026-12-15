//go:build ort

package yunet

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

// Detector 是基于 ONNX Runtime 的 YuNet 人脸 + 5 关键点检测器实现。
type Detector struct {
	mu       sync.Mutex
	sess     *ort.AdvancedSession
	opts     *ort.SessionOptions
	input    *ort.Tensor[float32]
	clsOut   [3]*ort.Tensor[float32]
	objOut   [3]*ort.Tensor[float32]
	bboxOut  [3]*ort.Tensor[float32]
	kpsOut   [3]*ort.Tensor[float32]
	inputW   int
	inputH   int
	minScore float64
}

func newFromIO(modelPath string, inputs, outputs []ort.InputOutputInfo) (*Detector, error) {
	layout, err := ParseLayout(detect.ToTensorIOs(inputs), detect.ToTensorIOs(outputs))
	if err != nil {
		return nil, fmt.Errorf("yunet: %w", err)
	}

	d := &Detector{
		inputW:   layout.InputW,
		inputH:   layout.InputH,
		minScore: DefaultDecodeMinScore,
	}
	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, int64(layout.InputH), int64(layout.InputW)))
	if err != nil {
		return nil, fmt.Errorf("yunet: create input tensor: %w", err)
	}
	d.input = inTensor

	outNames := make([]string, 0, 12)
	outVals := make([]ort.Value, 0, 12)
	for si, stride := range Strides {
		n := int64((layout.InputH / stride) * (layout.InputW / stride))
		specs := []struct {
			idx int
			dim int64
			dst **ort.Tensor[float32]
		}{
			{layout.ClsIndex[si], 1, &d.clsOut[si]},
			{layout.ObjIndex[si], 1, &d.objOut[si]},
			{layout.BBoxIndex[si], 4, &d.bboxOut[si]},
			{layout.KpsIndex[si], 10, &d.kpsOut[si]},
		}
		for _, sp := range specs {
			t, err := ort.NewEmptyTensor[float32](ort.NewShape(1, n, sp.dim))
			if err != nil {
				_ = d.Close()
				return nil, fmt.Errorf("yunet: create output tensor %q: %w", outputs[sp.idx].Name, err)
			}
			*sp.dst = t
			outNames = append(outNames, outputs[sp.idx].Name)
			outVals = append(outVals, t)
		}
	}

	opts, err := detect.NewDefaultSessionOptions()
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("yunet: create session options: %w", err)
	}
	d.opts = opts
	sess, err := ort.NewAdvancedSession(modelPath,
		[]string{layout.InputName}, outNames,
		[]ort.Value{inTensor}, outVals, opts)
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("yunet: create session: %w", err)
	}
	d.sess = sess
	return d, nil
}

func (d *Detector) Name() string                 { return fmt.Sprintf("yunet(%dx%d)", d.inputW, d.inputH) }
func (d *Detector) Kind() detect.Kind            { return Kind }
func (d *Detector) Target() detect.TargetProfile { return detect.TargetFace }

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
		return nil, errors.New("yunet: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil {
		return nil, errors.New("yunet: detector is closed")
	}
	if img == nil {
		return nil, nil
	}
	b := img.Bounds()
	lb, ok := FillInput(img, d.input.GetData(), d.inputW, d.inputH)
	if !ok {
		return nil, nil
	}
	return d.runAndDecode(lb, float64(b.Dx()), float64(b.Dy()))
}

func (d *Detector) DetectBGR(frame detect.RawFrame) ([]detect.Box, error) {
	if d == nil {
		return nil, errors.New("yunet: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil {
		return nil, errors.New("yunet: detector is closed")
	}
	lb, ok := FillInputBGR(frame, d.input.GetData(), d.inputW, d.inputH)
	if !ok {
		return nil, nil
	}
	return d.runAndDecode(lb, float64(frame.W), float64(frame.H))
}

func (d *Detector) runAndDecode(lb detect.Letterbox, frameW, frameH float64) ([]detect.Box, error) {
	if err := d.sess.Run(); err != nil {
		return nil, err
	}
	var cls, obj, bbox, kps [3][]float32
	for i := 0; i < 3; i++ {
		cls[i] = d.clsOut[i].GetData()
		obj[i] = d.objOut[i].GetData()
		bbox[i] = d.bboxOut[i].GetData()
		kps[i] = d.kpsOut[i].GetData()
	}
	boxes := Decode(cls, obj, bbox, kps, lb, frameW, frameH, d.minScore)
	return detect.NMS(boxes, DefaultNMSIoU), nil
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
	for i := 0; i < 3; i++ {
		for _, p := range []**ort.Tensor[float32]{&d.clsOut[i], &d.objOut[i], &d.bboxOut[i], &d.kpsOut[i]} {
			if *p != nil {
				_ = (*p).Destroy()
				*p = nil
			}
		}
	}
	return err
}
