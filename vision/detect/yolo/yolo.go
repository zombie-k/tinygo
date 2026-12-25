// Package yolo 实现 Ultralytics YOLOv8n / YOLO11n 行人检测插件。
package yolo

import (
	"fmt"
	"image"
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

const Kind detect.Kind = "yolo"

const (
	DefaultDecodeMinScore         = 0.25
	DefaultNMSIoU                 = 0.45
	Inv255                float32 = 1.0 / 255.0
	LetterboxPad          float32 = 114.0 / 255.0
)

var Preprocess = detect.PreprocessSpec{
	Mode:     detect.ResizeLetterboxCentered,
	SwapRB:   true,
	Mean:     0,
	InvScale: Inv255,
	PadVal:   LetterboxPad,
}

func init() {
	detect.RegisterMatcher(detect.MatcherSpec{
		Kind:    Kind,
		Aliases: []string{"yolov8", "yolov8n", "yolo11", "yolo11n"},
		Match: func(inputs, outputs []detect.TensorIO) error {
			_, err := ParseLayout(inputs, outputs)
			return err
		},
	})
}

type Layout struct {
	InputSize    int
	Channels     int
	Anchors      int
	ChannelMajor bool
}

func ParseLayout(inputs, outputs []detect.TensorIO) (Layout, error) {
	if len(inputs) != 1 || len(outputs) != 1 {
		return Layout{}, fmt.Errorf("got %d inputs and %d outputs, want 1 and 1", len(inputs), len(outputs))
	}
	inShape := inputs[0].Shape
	if len(inShape) != 4 || inShape[0] != 1 || inShape[1] != 3 ||
		inShape[2] <= 0 || inShape[2] != inShape[3] || inShape[2]%32 != 0 {
		return Layout{}, fmt.Errorf("input shape %v, want static [1,3,S,S] with S%%32==0", inShape)
	}
	imgSize := int(inShape[2])
	outShape := outputs[0].Shape
	if len(outShape) != 3 || outShape[0] != 1 {
		return Layout{}, fmt.Errorf("output shape %v, want [1,C,N] or [1,N,C]", outShape)
	}
	s8, s16, s32 := imgSize/8, imgSize/16, imgSize/32
	wantAnc := int64(s8*s8 + s16*s16 + s32*s32)
	switch {
	case outShape[2] == wantAnc && outShape[1] >= 5:
		return Layout{InputSize: imgSize, Channels: int(outShape[1]), Anchors: int(wantAnc), ChannelMajor: true}, nil
	case outShape[1] == wantAnc && outShape[2] >= 5:
		return Layout{InputSize: imgSize, Channels: int(outShape[2]), Anchors: int(wantAnc), ChannelMajor: false}, nil
	default:
		return Layout{}, fmt.Errorf("output shape %v incompatible with imgsz %d (want %d anchors and >=5 channels)", outShape, imgSize, wantAnc)
	}
}

// FillInput 与 FillInputBGR 均复用统一双线性居中 Letterbox（消除静态图近邻 vs 实景双线性漂移）。
func FillInput(img image.Image, dst []float32, dstSize int) (detect.Letterbox, bool) {
	return detect.FillTensorImage(img, dst, dstSize, dstSize, Preprocess)
}

func FillInputBGR(frame detect.RawFrame, dst []float32, dstSize int) (detect.Letterbox, bool) {
	return detect.FillTensorBGR(frame, dst, dstSize, dstSize, Preprocess)
}

// Decode 读取通道优先输出 [C, A]（通道 4 为 COCO person）并反变换裁切至原图画幅。
func Decode(data []float32, anchors int, lb detect.Letterbox, frameW, frameH, minScore float64) []detect.Box {
	if anchors <= 0 || len(data) < 5*anchors || frameW <= 0 || frameH <= 0 || lb.ScaleX <= 0 || lb.ScaleY <= 0 {
		return nil
	}
	var boxes []detect.Box
	for i := 0; i < anchors; i++ {
		score := float64(data[4*anchors+i])
		if math.IsNaN(score) || math.IsInf(score, 0) || score < minScore {
			continue
		}
		cx, cy := float64(data[0*anchors+i]), float64(data[1*anchors+i])
		w, h := float64(data[2*anchors+i]), float64(data[3*anchors+i])
		if w <= 0 || h <= 0 || !detect.IsFiniteBox(detect.Box{X: cx, Y: cy, W: w, H: h, Score: score}) {
			continue
		}
		x1 := lb.UnmapX(cx - w/2)
		y1 := lb.UnmapY(cy - h/2)
		x2 := lb.UnmapX(cx + w/2)
		y2 := lb.UnmapY(cy + h/2)
		cb := detect.ClipBox(detect.Box{X: x1, Y: y1, W: x2 - x1, H: y2 - y1, Score: score}, frameW, frameH)
		if cb.W > 0 && cb.H > 0 {
			boxes = append(boxes, cb)
		}
	}
	return boxes
}

// TransposeToChannelsFirst 将锚点优先 [A, C] 转置写入通道优先 dst [C, A]（支持复用缓冲）。
func TransposeToChannelsFirst(dst, src []float32, channels, anchors int) []float32 {
	if channels <= 0 || anchors <= 0 {
		return nil
	}
	total := channels * anchors
	if cap(dst) < total {
		dst = make([]float32, total)
	} else {
		dst = dst[:total]
	}
	if len(src) < total {
		return dst
	}
	for a := 0; a < anchors; a++ {
		base := a * channels
		for c := 0; c < channels; c++ {
			dst[c*anchors+a] = src[base+c]
		}
	}
	return dst
}
