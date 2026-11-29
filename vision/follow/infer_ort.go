//go:build ort

package follow

import (
	"fmt"
	"image"
	"sync"

	ort "github.com/yalue/onnxruntime_go"
)

var (
	ortInitOnce sync.Once
	ortInitErr  error
)

// Detector 用 ONNX Runtime 跑 YOLOv8n / YOLO11n（自动从 ONNX 输入/输出张量形状适配 256/320/640 等分辨率）。
// OpenCV 只负责采集，推理不走 OpenCV DNN。
// 线程数设为 3：树莓派 4B 共 4 核，预留 1 核给摄像头采集、Go GC 与串口保活，
// 减少线程争抢带来的尾延迟抖动。
type Detector struct {
	sess         *ort.AdvancedSession
	opts         *ort.SessionOptions
	input        *ort.Tensor[float32]
	output       *ort.Tensor[float32]
	inputSize    int
	channels     int
	anchors      int
	channelMajor bool
}

// NewDetector 加载 YOLOv8n/YOLO11n ONNX 模型，按模型输入/输出维度自动识别分辨率与锚点数。
// sharedLib 必须和 onnxruntime_go 发行说明里的 ONNX Runtime 版本一致：
// 笔记本用 linux-x64，树莓派用 linux-aarch64，不要用 GPU 包。
func NewDetector(modelPath, sharedLib string) (*Detector, error) {
	if sharedLib == "" {
		return nil, fmt.Errorf("missing libonnxruntime.so path")
	}
	ortInitOnce.Do(func() {
		ort.SetSharedLibraryPath(sharedLib)
		ortInitErr = ort.InitializeEnvironment()
	})
	if ortInitErr != nil {
		return nil, ortInitErr
	}
	inputs, outputs, err := ort.GetInputOutputInfo(modelPath)
	if err != nil {
		return nil, err
	}
	if len(inputs) != 1 || len(outputs) != 1 {
		return nil, fmt.Errorf("model inputs %d outputs %d, want 1 and 1", len(inputs), len(outputs))
	}
	inName, outName := inputs[0].Name, outputs[0].Name
	if inName == "" {
		inName = "images"
	}
	if outName == "" {
		outName = "output0"
	}
	imgSize, err := yoloInputSize(inputs[0].Dimensions)
	if err != nil {
		return nil, err
	}
	channels, anchors, channelMajor, err := yoloLayout(outputs[0].Dimensions, imgSize)
	if err != nil {
		return nil, err
	}
	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, int64(imgSize), int64(imgSize)))
	if err != nil {
		return nil, err
	}
	outShape := outputs[0].Dimensions
	if len(outShape) != 3 {
		inTensor.Destroy()
		return nil, fmt.Errorf("output shape %v", outShape)
	}
	outTensor, err := ort.NewEmptyTensor[float32](outShape)
	if err != nil {
		inTensor.Destroy()
		return nil, err
	}
	opts, err := ort.NewSessionOptions()
	if err != nil {
		inTensor.Destroy()
		outTensor.Destroy()
		return nil, err
	}
	if err := opts.SetIntraOpNumThreads(3); err != nil {
		opts.Destroy()
		inTensor.Destroy()
		outTensor.Destroy()
		return nil, err
	}
	sess, err := ort.NewAdvancedSession(modelPath,
		[]string{inName}, []string{outName},
		[]ort.Value{inTensor}, []ort.Value{outTensor}, opts)
	if err != nil {
		opts.Destroy()
		inTensor.Destroy()
		outTensor.Destroy()
		return nil, err
	}
	return &Detector{
		sess: sess, opts: opts, input: inTensor, output: outTensor,
		inputSize: imgSize, channels: channels, anchors: anchors, channelMajor: channelMajor,
	}, nil
}

// yoloInputSize 校验模型输入形状 [1, 3, S, S]（S 为 32 的正倍数，如 256/320/640）。
func yoloInputSize(shape ort.Shape) (int, error) {
	if len(shape) != 4 || shape[0] != 1 || shape[1] != 3 || shape[2] <= 0 || shape[2] != shape[3] || shape[2]%32 != 0 {
		return 0, fmt.Errorf("input shape %v, want static [1,3,S,S] with S%%32==0", shape)
	}
	return int(shape[2]), nil
}

// yoloLayout 接受 [1,C,N] 或 [1,N,C]（其中 N = (S/8)^2 + (S/16)^2 + (S/32)^2，C >= 5）。
func yoloLayout(shape ort.Shape, imgSize int) (channels, anchors int, channelMajor bool, err error) {
	if len(shape) != 3 || shape[0] != 1 {
		return 0, 0, false, fmt.Errorf("output shape %v, want [1,C,N] or [1,N,C]", shape)
	}
	s8, s16, s32 := imgSize/8, imgSize/16, imgSize/32
	wantAnc := int64(s8*s8 + s16*s16 + s32*s32)
	switch {
	case shape[2] == wantAnc && shape[1] >= 5:
		return int(shape[1]), int(wantAnc), true, nil
	case shape[1] == wantAnc && shape[2] >= 5:
		return int(shape[2]), int(wantAnc), false, nil
	default:
		return 0, 0, false, fmt.Errorf("output shape %v incompatible with imgsz %d (want %d anchors and >=5 channels)", shape, imgSize, wantAnc)
	}
}

// Detect 对标准 image.Image 执行推理（用于 -image 静态照片模式）。
func (d *Detector) Detect(img image.Image) ([]Box, error) {
	if img == nil {
		return nil, nil
	}
	b := img.Bounds()
	scale, padX, padY := FillInput(img, d.input.GetData(), d.inputSize)
	return d.runAndDecode(scale, padX, padY, float64(b.Dx()), float64(b.Dy()))
}

// DetectBGR 直接对 OpenCV 原始 BGR 帧执行双线性 letterbox 预处理与推理，零 RGBA 分配。
func (d *Detector) DetectBGR(frame RawFrame) ([]Box, error) {
	scale, padX, padY := FillInputBGR(frame, d.input.GetData(), d.inputSize)
	return d.runAndDecode(scale, padX, padY, float64(frame.W), float64(frame.H))
}

func (d *Detector) runAndDecode(scale, padX, padY, frameW, frameH float64) ([]Box, error) {
	if scale <= 0 {
		return nil, nil
	}
	if err := d.sess.Run(); err != nil {
		return nil, err
	}
	raw := d.output.GetData()
	data := raw
	if !d.channelMajor {
		data = ToChannelsFirst(raw, d.channels, d.anchors)
	}
	boxes := DecodeYOLOv8(data, d.anchors, 0.45)
	boxes = NMS(boxes, 0.45)
	for i := range boxes {
		boxes[i] = ClipBox(MapBox(boxes[i], scale, padX, padY), frameW, frameH)
	}
	return boxes, nil
}

// Close 释放会话和张量。环境是进程级的，留给进程退出。
func (d *Detector) Close() error {
	if d == nil {
		return nil
	}
	var err error
	if d.sess != nil {
		err = d.sess.Destroy()
	}
	if d.opts != nil {
		_ = d.opts.Destroy()
	}
	if d.input != nil {
		_ = d.input.Destroy()
	}
	if d.output != nil {
		_ = d.output.Destroy()
	}
	return err
}
