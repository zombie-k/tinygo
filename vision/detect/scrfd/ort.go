//go:build ort

package scrfd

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

// Detector 是基于 ONNX Runtime 的 SCRFD 人脸 + 5 关键点检测器实现。
// 使用 DynamicAdvancedSession：官方 InsightFace det_500m.onnx 具有动态输入 [1,3,-1,-1]
// 但输出元数据静态标注为 640x640（12800/3200/800）；动态输出会话允许以 320x320（提速 ~5x）
// 正常推理并自动适配 2D/3D 输出张量形状。
type Detector struct {
	mu         sync.Mutex
	sess       *ort.DynamicAdvancedSession
	opts       *ort.SessionOptions
	input      *ort.Tensor[float32]
	inputW     int
	inputH     int
	numAnchors int
	minScore   float64
}

func newFromIO(modelPath string, inputs, outputs []ort.InputOutputInfo) (*Detector, error) {
	layout, err := ParseLayout(detect.ToTensorIOs(inputs), detect.ToTensorIOs(outputs))
	if err != nil {
		return nil, fmt.Errorf("scrfd: %w", err)
	}

	d := &Detector{
		inputW:     layout.InputW,
		inputH:     layout.InputH,
		numAnchors: layout.NumAnchors,
		minScore:   DefaultDecodeMinScore,
	}
	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, int64(layout.InputH), int64(layout.InputW)))
	if err != nil {
		return nil, fmt.Errorf("scrfd: create input tensor: %w", err)
	}
	d.input = inTensor

	outNames := []string{
		layout.Scores[0].Name, layout.Scores[1].Name, layout.Scores[2].Name,
		layout.BBoxes[0].Name, layout.BBoxes[1].Name, layout.BBoxes[2].Name,
		layout.Kps[0].Name, layout.Kps[1].Name, layout.Kps[2].Name,
	}

	opts, err := detect.NewDefaultSessionOptions()
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("scrfd: create session options: %w", err)
	}
	d.opts = opts
	sess, err := ort.NewDynamicAdvancedSession(modelPath, []string{layout.InputName}, outNames, opts)
	if err != nil {
		_ = d.Close()
		return nil, fmt.Errorf("scrfd: create session: %w", err)
	}
	d.sess = sess
	return d, nil
}

func (d *Detector) Name() string                 { return fmt.Sprintf("scrfd(%dx%d)", d.inputW, d.inputH) }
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
		return nil, errors.New("scrfd: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil {
		return nil, errors.New("scrfd: detector is closed")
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
		return nil, errors.New("scrfd: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil {
		return nil, errors.New("scrfd: detector is closed")
	}
	lb, ok := FillInputBGR(frame, d.input.GetData(), d.inputW, d.inputH)
	if !ok {
		return nil, nil
	}
	return d.runAndDecode(lb, float64(frame.W), float64(frame.H))
}

func (d *Detector) runAndDecode(lb detect.Letterbox, frameW, frameH float64) ([]detect.Box, error) {
	var outVals [9]ort.Value
	defer func() {
		for _, v := range outVals {
			if v != nil {
				_ = v.Destroy()
			}
		}
	}()
	if err := d.sess.Run([]ort.Value{d.input}, outVals[:]); err != nil {
		return nil, err
	}
	var scores, bboxes, kps [3][]float32
	for i := 0; i < 3; i++ {
		st, ok1 := outVals[i].(*ort.Tensor[float32])
		bt, ok2 := outVals[3+i].(*ort.Tensor[float32])
		kt, ok3 := outVals[6+i].(*ort.Tensor[float32])
		if !ok1 || !ok2 || !ok3 {
			return nil, fmt.Errorf("scrfd: unexpected output tensor type at stride index %d", i)
		}
		scores[i] = st.GetData()
		bboxes[i] = bt.GetData()
		kps[i] = kt.GetData()
	}
	// 按实际 stride-8 输出元素数反推/校验每格锚点数（1 或 2），防止动态 SCRFD 模型默认按 2 锚点错位解码。
	grid8 := (d.inputH / Strides[0]) * (d.inputW / Strides[0])
	numAnchors := d.numAnchors
	if grid8 > 0 && len(scores[0]) > 0 {
		switch len(scores[0]) {
		case grid8:
			numAnchors = 1
		case 2 * grid8:
			numAnchors = 2
		default:
			return nil, fmt.Errorf("scrfd: stride-8 output count %d incompatible with %dx%d grid (%d)",
				len(scores[0]), d.inputW, d.inputH, grid8)
		}
		d.numAnchors = numAnchors
	}
	boxes := Decode(scores, bboxes, kps, numAnchors, lb, frameW, frameH, d.minScore)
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
	return err
}
