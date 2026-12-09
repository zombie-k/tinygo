//go:build ort

package yolo

import (
	"errors"
	"fmt"
	"image"
	"sort"
	"sync"

	ort "github.com/yalue/onnxruntime_go"
	"github.com/zombie-k/tinygo/vision/detect"
)

// 编译期接口断言：确保 *Detector 完整实现 detect.Detector。
var _ detect.Detector = (*Detector)(nil)

func init() {
	// 将 YOLO ORT 推理工厂注册到 detect 注册表。
	detect.RegisterFactory(Kind, func(modelPath string, inputs, outputs []ort.InputOutputInfo) (detect.Detector, error) {
		return newFromIO(modelPath, inputs, outputs)
	})
}

// Detector 是基于 ONNX Runtime 的 YOLOv8n / YOLO11n 行人检测器实现。
type Detector struct {
	mu           sync.Mutex           // 串行化共享输入/输出 Tensor 的读写与 sess.Run()，防并发推理踩踏缓冲
	sess         *ort.AdvancedSession // 绑定固定 IO Tensor 的 ONNX Runtime 推理会话
	opts         *ort.SessionOptions  // 会话配置对象（Close 时随 sess 一并释放）
	input        *ort.Tensor[float32] // 预分配输入张量 [1, 3, inputSize, inputSize]（RGB NCHW, 0..1）
	output       *ort.Tensor[float32] // 预分配输出张量（[1, C, A] 或 [1, A, C]）
	inputSize    int                  // 正方形网络输入边长（像素，如 320 / 416 / 640，从 ONNX 元数据动态识别）
	channels     int                  // 单锚点通道数（4 坐标 + 类别数，如 COCO 为 84）
	anchors      int                  // 候选锚点总数（如 320×320 为 2100，640×640 为 8400）
	channelMajor bool                 // true 表示输出布局为 [1, C, A]；false 表示 [1, A, C] 需转置
	minScore     float64              // 行人置信度过滤阈值（0..1）
	transposeBuf []float32            // 复用转置缓冲，避免 !channelMajor 时每帧分配大块内存
}

// New 直接加载 YOLO ONNX 模型并创建检测器（不经过自动路由）。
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
		return nil, fmt.Errorf("yolo: %w", err)
	}
	inName, outName := inputs[0].Name, outputs[0].Name
	if inName == "" {
		inName = "images"
	}
	if outName == "" {
		outName = "output0"
	}

	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, int64(layout.InputSize), int64(layout.InputSize)))
	if err != nil {
		return nil, fmt.Errorf("yolo: create input tensor: %w", err)
	}
	outTensor, err := ort.NewEmptyTensor[float32](outputs[0].Dimensions)
	if err != nil {
		_ = inTensor.Destroy()
		return nil, fmt.Errorf("yolo: create output tensor: %w", err)
	}
	opts, err := detect.NewDefaultSessionOptions()
	if err != nil {
		_ = inTensor.Destroy()
		_ = outTensor.Destroy()
		return nil, fmt.Errorf("yolo: create session options: %w", err)
	}
	sess, err := ort.NewAdvancedSession(modelPath,
		[]string{inName}, []string{outName},
		[]ort.Value{inTensor}, []ort.Value{outTensor}, opts)
	if err != nil {
		_ = opts.Destroy()
		_ = inTensor.Destroy()
		_ = outTensor.Destroy()
		return nil, fmt.Errorf("yolo: create session: %w", err)
	}

	var tbuf []float32
	if !layout.ChannelMajor {
		tbuf = make([]float32, layout.Channels*layout.Anchors)
	}
	return &Detector{
		sess:         sess,
		opts:         opts,
		input:        inTensor,
		output:       outTensor,
		inputSize:    layout.InputSize,
		channels:     layout.Channels,
		anchors:      layout.Anchors,
		channelMajor: layout.ChannelMajor,
		minScore:     DefaultDecodeMinScore,
		transposeBuf: tbuf,
	}, nil
}

// Name 返回模型可读名称，如 "yolo(320x320)"。
func (d *Detector) Name() string {
	return fmt.Sprintf("yolo(%dx%d)", d.inputSize, d.inputSize)
}

// Kind 返回 yolo.Kind。
func (d *Detector) Kind() detect.Kind {
	return Kind
}

// Target 返回 detect.TargetPerson。
func (d *Detector) Target() detect.TargetProfile {
	return detect.TargetPerson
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
		return nil, errors.New("yolo: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil || d.output == nil {
		return nil, errors.New("yolo: detector is closed")
	}
	if img == nil {
		return nil, nil
	}
	b := img.Bounds()
	scale, padX, padY := FillInput(img, d.input.GetData(), d.inputSize)
	return d.runAndDecode(scale, padX, padY, float64(b.Dx()), float64(b.Dy()))
}

// DetectBGR 直接对连续 BGR/BGRA 帧执行零分配双线性 letterbox 与推理。
func (d *Detector) DetectBGR(frame detect.RawFrame) ([]detect.Box, error) {
	if d == nil {
		return nil, errors.New("yolo: detector is closed")
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.sess == nil || d.input == nil || d.output == nil {
		return nil, errors.New("yolo: detector is closed")
	}
	scale, padX, padY := FillInputBGR(frame, d.input.GetData(), d.inputSize)
	return d.runAndDecode(scale, padX, padY, float64(frame.W), float64(frame.H))
}

func (d *Detector) runAndDecode(scale, padX, padY, frameW, frameH float64) ([]detect.Box, error) {
	if scale <= 0 {
		return nil, nil
	}
	if err := d.sess.Run(); err != nil {
		return nil, err
	}
	raw := d.output.GetData()
	data := raw
	if !d.channelMajor {
		if len(d.transposeBuf) == d.channels*d.anchors && len(raw) >= d.channels*d.anchors {
			for a := 0; a < d.anchors; a++ {
				base := a * d.channels
				for c := 0; c < d.channels; c++ {
					d.transposeBuf[c*d.anchors+a] = raw[base+c]
				}
			}
			data = d.transposeBuf
		} else {
			data = ToChannelsFirst(raw, d.channels, d.anchors)
		}
	}
	minSc := d.minScore
	if minSc <= 0 {
		minSc = DefaultDecodeMinScore
	}
	boxes := Decode(data, d.anchors, minSc)
	const maxPreNMSCandidates = 200
	if len(boxes) > maxPreNMSCandidates {
		sort.Slice(boxes, func(i, j int) bool { return boxes[i].Score > boxes[j].Score })
		boxes = boxes[:maxPreNMSCandidates]
	}
	boxes = detect.NMS(boxes, DefaultNMSIoU)
	valid := boxes[:0]
	for _, b := range boxes {
		cb := detect.ClipBox(MapBox(b, scale, padX, padY), frameW, frameH)
		if cb.W > 0 && cb.H > 0 {
			valid = append(valid, cb)
		}
	}
	return valid, nil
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
	if d.output != nil {
		_ = d.output.Destroy()
		d.output = nil
	}
	return err
}
