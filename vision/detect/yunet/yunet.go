// Package yunet 实现 OpenCV Zoo YuNet 人脸 + 5 关键点检测插件。
package yunet

import (
	"fmt"
	"image"
	"math"
	"strings"

	"github.com/zombie-k/tinygo/vision/detect"
)

const Kind detect.Kind = "yunet"

const (
	DefaultInputW         = 320
	DefaultInputH         = 256
	DefaultDecodeMinScore = 0.60
	DefaultNMSIoU         = 0.30
)

var Strides = [3]int{8, 16, 32}

var Preprocess = detect.PreprocessSpec{
	Mode:     detect.ResizeLetterboxTopLeft,
	SwapRB:   false,
	Mean:     0,
	InvScale: 1,
	PadVal:   0,
}

func init() {
	detect.RegisterMatcher(detect.MatcherSpec{
		Kind:    Kind,
		Aliases: []string{"yunet2026", "yunet-face"},
		Match: func(inputs, outputs []detect.TensorIO) error {
			_, err := ParseLayout(inputs, outputs)
			return err
		},
	})
}

type Layout struct {
	InputName string
	InputW    int
	InputH    int
	ClsIndex  [3]int
	ObjIndex  [3]int
	BBoxIndex [3]int
	KpsIndex  [3]int
}

func ParseLayout(inputs, outputs []detect.TensorIO) (Layout, error) {
	if len(inputs) != 1 {
		return Layout{}, fmt.Errorf("expected 1 input, got %d", len(inputs))
	}
	inShape := inputs[0].Shape
	if len(inShape) != 4 || (inShape[0] > 0 && inShape[0] != 1) || (inShape[1] > 0 && inShape[1] != 3) {
		return Layout{}, fmt.Errorf("expected 4D input [1,3,H,W], got %v", inShape)
	}
	if len(outputs) != 12 {
		return Layout{}, fmt.Errorf("expected 12 outputs (cls/obj/bbox/kps x 3 strides), got %d", len(outputs))
	}

	inH, inW := DefaultInputH, DefaultInputW
	if inShape[2] > 0 {
		if inShape[2]%32 != 0 {
			return Layout{}, fmt.Errorf("input H must be multiple of 32, got %d", inShape[2])
		}
		inH = int(inShape[2])
	}
	if inShape[3] > 0 {
		if inShape[3]%32 != 0 {
			return Layout{}, fmt.Errorf("input W must be multiple of 32, got %d", inShape[3])
		}
		inW = int(inShape[3])
	}

	lay := Layout{
		InputName: inputs[0].Name,
		InputW:    inW,
		InputH:    inH,
		ClsIndex:  [3]int{-1, -1, -1},
		ObjIndex:  [3]int{-1, -1, -1},
		BBoxIndex: [3]int{-1, -1, -1},
		KpsIndex:  [3]int{-1, -1, -1},
	}
	if lay.InputName == "" {
		lay.InputName = "input"
	}

	for i, out := range outputs {
		if len(out.Shape) != 3 || (out.Shape[0] > 0 && out.Shape[0] != 1) {
			return Layout{}, fmt.Errorf("output %q expected 3D [1,N,C] shape, got %v", out.Name, out.Shape)
		}
		name := strings.ToLower(strings.TrimSpace(out.Name))
		si := strideIdxFromName(name)
		if si < 0 {
			return Layout{}, fmt.Errorf("output %q missing stride suffix _8/_16/_32", out.Name)
		}
		switch {
		case strings.HasPrefix(name, "cls_") && out.Shape[2] == 1:
			lay.ClsIndex[si] = i
		case strings.HasPrefix(name, "obj_") && out.Shape[2] == 1:
			lay.ObjIndex[si] = i
		case strings.HasPrefix(name, "bbox_") && out.Shape[2] == 4:
			lay.BBoxIndex[si] = i
		case strings.HasPrefix(name, "kps_") && out.Shape[2] == 10:
			lay.KpsIndex[si] = i
		default:
			return Layout{}, fmt.Errorf("unexpected output %q shape %v", out.Name, out.Shape)
		}
	}
	for si, s := range Strides {
		if lay.ClsIndex[si] < 0 || lay.ObjIndex[si] < 0 || lay.BBoxIndex[si] < 0 || lay.KpsIndex[si] < 0 {
			return Layout{}, fmt.Errorf("incomplete output group for stride %d", s)
		}
	}
	return lay, nil
}

func strideIdxFromName(name string) int {
	switch {
	case strings.HasSuffix(name, "_8"):
		return 0
	case strings.HasSuffix(name, "_16"):
		return 1
	case strings.HasSuffix(name, "_32"):
		return 2
	default:
		return -1
	}
}

func FillInputBGR(frame detect.RawFrame, dst []float32, inputW, inputH int) (detect.Letterbox, bool) {
	return detect.FillTensorBGR(frame, dst, inputW, inputH, Preprocess)
}

func FillInput(img image.Image, dst []float32, inputW, inputH int) (detect.Letterbox, bool) {
	return detect.FillTensorImage(img, dst, inputW, inputH, Preprocess)
}

// Decode 将 3 个特征层（stride 8/16/32）的 12 个扁平输出解码为原图像素坐标下的带 5 关键点人脸框。
func Decode(cls, obj, bbox, kps [3][]float32, lb detect.Letterbox, frameW, frameH, minScore float64) []detect.Box {
	if frameW <= 0 || frameH <= 0 || lb.DstW <= 0 || lb.DstH <= 0 || lb.ScaleX <= 0 || lb.ScaleY <= 0 {
		return nil
	}
	if minScore <= 0 {
		minScore = DefaultDecodeMinScore
	}
	var out []detect.Box
	for si, stride := range Strides {
		cols, rows := lb.DstW/stride, lb.DstH/stride
		n := rows * cols
		if len(cls[si]) < n || len(obj[si]) < n || len(bbox[si]) < 4*n || len(kps[si]) < 10*n {
			continue
		}
		sf := float64(stride)
		cSlice, oSlice, bSlice, kSlice := cls[si], obj[si], bbox[si], kps[si]

		for r := 0; r < rows; r++ {
			rf := float64(r)
			rowBase := r * cols
			for c := 0; c < cols; c++ {
				idx := rowBase + c
				score := math.Sqrt(clamp01(float64(cSlice[idx])) * clamp01(float64(oSlice[idx])))
				if math.IsNaN(score) || score < minScore {
					continue
				}
				bo := idx * 4
				bwRaw, bhRaw := float64(bSlice[bo+2]), float64(bSlice[bo+3])
				if bwRaw > 20 || bhRaw > 20 || math.IsNaN(bwRaw) || math.IsNaN(bhRaw) {
					continue
				}
				cf := float64(c)
				cx, cy := (cf+float64(bSlice[bo+0]))*sf, (rf+float64(bSlice[bo+1]))*sf
				bw, bh := math.Exp(bwRaw)*sf, math.Exp(bhRaw)*sf
				x1, y1 := lb.UnmapX(cx-bw/2), lb.UnmapY(cy-bh/2)
				x2, y2 := lb.UnmapX(cx+bw/2), lb.UnmapY(cy+bh/2)

				ko := idx * 10
				landmarks := make([]detect.Keypoint, 5)
				for m := 0; m < 5; m++ {
					kx := lb.UnmapX((cf + float64(kSlice[ko+2*m+0])) * sf)
					ky := lb.UnmapY((rf + float64(kSlice[ko+2*m+1])) * sf)
					landmarks[m] = detect.Keypoint{X: detect.ClampCoord(kx, frameW), Y: detect.ClampCoord(ky, frameH), Conf: score}
				}
				box := detect.ClipBox(detect.Box{
					X: x1, Y: y1, W: x2 - x1, H: y2 - y1, Score: score, Keypoints: landmarks,
				}, frameW, frameH)
				if box.W > 0 && box.H > 0 {
					out = append(out, box)
				}
			}
		}
	}
	return out
}

func clamp01(v float64) float64 {
	if math.IsNaN(v) || v < 0 {
		return 0
	}
	if v > 1 {
		return 1
	}
	return v
}
