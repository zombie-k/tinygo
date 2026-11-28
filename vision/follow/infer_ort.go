//go:build ort

package follow

import (
	"fmt"
	"image"

	ort "github.com/yalue/onnxruntime_go"
)

const (
	inputSize = 320
	yoloCh    = 84
	yoloAnc   = 2100 // 40×40 + 20×20 + 10×10，输入 320 时的锚点数
)

// Detector 用 ONNX Runtime 跑 YOLOv8n。OpenCV 只负责采集，推理不走 OpenCV DNN。
// 线程数设为 3：树莓派 4B 共 4 核，预留 1 核给摄像头采集、Go GC 与串口保活，
// 减少线程争抢带来的尾延迟抖动。
type Detector struct {
	sess         *ort.AdvancedSession
	opts         *ort.SessionOptions
	input        *ort.Tensor[float32]
	output       *ort.Tensor[float32]
	anchors      int
	channelMajor bool
}

// NewDetector 加载 imgsz=320 的 YOLOv8n。sharedLib 必须和 onnxruntime_go 发行说明里的
// ONNX Runtime 版本一致：笔记本用 linux-x64，树莓派用 linux-aarch64，不要用 GPU 包。
func NewDetector(modelPath, sharedLib string) (*Detector, error) {
	if sharedLib == "" {
		return nil, fmt.Errorf("missing libonnxruntime.so path")
	}
	ort.SetSharedLibraryPath(sharedLib)
	if err := ort.InitializeEnvironment(); err != nil {
		return nil, err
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
	anchors, channelMajor, err := yoloLayout(outputs[0].Dimensions)
	if err != nil {
		return nil, err
	}
	inTensor, err := ort.NewEmptyTensor[float32](ort.NewShape(1, 3, inputSize, inputSize))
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
		anchors: anchors, channelMajor: channelMajor,
	}, nil
}

// yoloLayout 接受 [1,84,2100] 或 [1,2100,84]。后者要先转成通道优先再解码。
func yoloLayout(shape ort.Shape) (anchors int, channelMajor bool, err error) {
	if len(shape) != 3 || shape[0] != 1 {
		return 0, false, fmt.Errorf("output shape %v, want [1,84,2100] or [1,2100,84]", shape)
	}
	switch {
	case shape[1] == yoloCh && shape[2] == yoloAnc:
		return yoloAnc, true, nil
	case shape[1] == yoloAnc && shape[2] == yoloCh:
		return yoloAnc, false, nil
	default:
		return 0, false, fmt.Errorf("output shape %v, want 84×2100 for imgsz 320", shape)
	}
}

// Detect 对标准 image.Image 执行推理（用于 -image 静态照片模式）。
func (d *Detector) Detect(img image.Image) ([]Box, error) {
	b := img.Bounds()
	scale, padX, padY := FillInput(img, d.input.GetData(), inputSize)
	return d.runAndDecode(scale, padX, padY, float64(b.Dx()), float64(b.Dy()))
}

// DetectBGR 直接对 OpenCV 原始 BGR 帧执行双线性 letterbox 预处理与推理，零 RGBA 分配。
func (d *Detector) DetectBGR(frame RawFrame) ([]Box, error) {
	scale, padX, padY := FillInputBGR(frame, d.input.GetData(), inputSize)
	return d.runAndDecode(scale, padX, padY, float64(frame.W), float64(frame.H))
}

func (d *Detector) runAndDecode(scale, padX, padY, frameW, frameH float64) ([]Box, error) {
	if err := d.sess.Run(); err != nil {
		return nil, err
	}
	raw := d.output.GetData()
	data := raw
	if !d.channelMajor {
		data = ToChannelsFirst(raw, yoloCh, d.anchors)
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
