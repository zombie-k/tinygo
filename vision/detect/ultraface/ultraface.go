// Package ultraface 实现 Ultra-Light-Fast-Generic-Face-Detector-1MB 人脸检测插件。
package ultraface

import (
	"fmt"
	"image"
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

const Kind detect.Kind = "ultraface"

const (
	PixelMean             float32 = 127.0
	PixelInvStd           float32 = 1.0 / 128.0
	DefaultDecodeMinScore         = 0.45
	DefaultNMSIoU                 = 0.30
	DefaultCandidateSize          = 200
)

var Preprocess = detect.PreprocessSpec{
	Mode:     detect.ResizeStretch,
	SwapRB:   true,
	Mean:     PixelMean,
	InvScale: PixelInvStd,
}

func init() {
	detect.RegisterMatcher(detect.MatcherSpec{
		Kind:    Kind,
		Aliases: []string{"ultra", "face"},
		Match: func(inputs, outputs []detect.TensorIO) error {
			_, err := ParseLayout(inputs, outputs)
			return err
		},
	})
}

type Layout struct {
	InputW      int
	InputH      int
	NumAnchors  int
	ScoresIndex int
	BoxesIndex  int
}

func ParseLayout(inputs, outputs []detect.TensorIO) (Layout, error) {
	if len(inputs) != 1 || len(outputs) != 2 {
		return Layout{}, fmt.Errorf("got %d inputs and %d outputs, want 1 and 2", len(inputs), len(outputs))
	}
	inShape := inputs[0].Shape
	if len(inShape) != 4 || inShape[0] != 1 || inShape[1] != 3 || inShape[2] <= 0 || inShape[3] <= 0 {
		return Layout{}, fmt.Errorf("input shape %v, want static [1,3,H,W]", inShape)
	}
	scoresIdx, boxesIdx := -1, -1
	var scoresAnc, boxesAnc int64
	for i, o := range outputs {
		if len(o.Shape) != 3 || o.Shape[0] != 1 || o.Shape[1] <= 0 {
			return Layout{}, fmt.Errorf("output[%d] (%s) shape %v, want [1,N,2] or [1,N,4]", i, o.Name, o.Shape)
		}
		switch o.Shape[2] {
		case 2:
			if scoresIdx >= 0 {
				return Layout{}, fmt.Errorf("duplicate scores output shape %v", o.Shape)
			}
			scoresIdx, scoresAnc = i, o.Shape[1]
		case 4:
			if boxesIdx >= 0 {
				return Layout{}, fmt.Errorf("duplicate boxes output shape %v", o.Shape)
			}
			boxesIdx, boxesAnc = i, o.Shape[1]
		default:
			return Layout{}, fmt.Errorf("output[%d] (%s) unexpected last dim %d (want 2 or 4)", i, o.Name, o.Shape[2])
		}
	}
	if scoresIdx < 0 || boxesIdx < 0 || scoresAnc != boxesAnc {
		return Layout{}, fmt.Errorf("invalid scores/boxes outputs (scores=%d/%d, boxes=%d/%d)", scoresIdx, scoresAnc, boxesIdx, boxesAnc)
	}
	return Layout{
		InputW:      int(inShape[3]),
		InputH:      int(inShape[2]),
		NumAnchors:  int(scoresAnc),
		ScoresIndex: scoresIdx,
		BoxesIndex:  boxesIdx,
	}, nil
}

// FillInput 与 FillInputBGR 均复用 detect.FillStretch* 统一双线性拉伸预处理。
func FillInput(img image.Image, dst []float32, dstW, dstH int) bool {
	return detect.FillStretchImage(img, dst, dstW, dstH, true, PixelMean, PixelInvStd)
}

func FillInputBGR(frame detect.RawFrame, dst []float32, dstW, dstH int) bool {
	return detect.FillStretchBGR(frame, dst, dstW, dstH, true, PixelMean, PixelInvStd)
}

// Decode 解析 UltraFace 双张量输出 [1, N, 2] 与 [1, N, 4]，返回原图像素坐标人脸候选框。
func Decode(scoresData, boxesData []float32, numAnchors int, frameW, frameH, minScore float64) []detect.Box {
	if numAnchors <= 0 || frameW <= 0 || frameH <= 0 || len(scoresData) < numAnchors*2 || len(boxesData) < numAnchors*4 {
		return nil
	}
	var boxes []detect.Box
	for i := 0; i < numAnchors; i++ {
		score := float64(scoresData[i*2+1])
		if math.IsNaN(score) || math.IsInf(score, 0) || score < minScore {
			continue
		}
		base := i * 4
		x1, y1 := float64(boxesData[base+0]), float64(boxesData[base+1])
		x2, y2 := float64(boxesData[base+2]), float64(boxesData[base+3])
		b := detect.Box{X: x1 * frameW, Y: y1 * frameH, W: (x2 - x1) * frameW, H: (y2 - y1) * frameH, Score: score}
		if !detect.IsFiniteBox(b) || x2 <= x1 || y2 <= y1 {
			continue
		}
		if cb := detect.ClipBox(b, frameW, frameH); cb.W > 0 && cb.H > 0 {
			boxes = append(boxes, cb)
		}
	}
	return boxes
}

// NMS 执行有候选上限的硬 NMS 并可选保留 TopK（topK <= 0 不截断）。
func NMS(boxes []detect.Box, iouThresh float64, candidateSize, topK int) []detect.Box {
	kept := detect.NMS(boxes, iouThresh, candidateSize)
	if topK > 0 && len(kept) > topK {
		kept = kept[:topK]
	}
	return kept
}
