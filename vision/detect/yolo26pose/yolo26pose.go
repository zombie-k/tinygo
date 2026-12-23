// Package yolo26pose 实现 Ultralytics YOLO26n-pose（原生免 NMS One-to-One 头）行人 + COCO-17 关键点插件。
//
// 纯 Go 文件零 OpenCV / 零 ORT 依赖，通过 init() 向 vision/detect 注册布局匹配器。
// 关键特征：
//   - 输入：[1, 3, S, S]（正方形 32 倍数，如 320 或 640），居中灰边(114/255) Letterbox，RGB，v/255
//   - 输出：单张量 [1, K, 57]（K 通常为 300 且 != 常规 YOLO 锚点数，与 vision/detect/yolo 零冲突）
//   - 单行 57 维：[x1, y1, x2, y2, conf, class_id, kx0, ky0, kc0, ..., kx16, ky16, kc16]
//   - 原生免 NMS：直接按置信度过滤并逆映射回原图，无需后处理 NMS
package yolo26pose

import (
	"fmt"
	"image"
	"math"
	"sort"

	"github.com/zombie-k/tinygo/vision/detect"
)

// Kind 是 YOLO26n-pose 插件在 detect 注册表中的规范名称。
const Kind detect.Kind = "yolo26pose"

const (
	NumKeypoints = 17
	RowStride    = 6 + NumKeypoints*3 // 4(xyxy) + 1(conf) + 1(cls) + 51(17*3) = 57
	PersonClass  = 0

	DefaultDecodeMinScore         = 0.50
	MinValidKeypoints             = 3    // 至少具备 3 个有效人体关键点，过滤无骨架家具/挂衣误检
	MinValidKeypointConf          = 0.35 // 参与骨架完整性门控的单点置信度门槛
	Inv255                float32 = 1.0 / 255.0
	LetterboxPad          float32 = 114.0 / 255.0
)

func init() {
	detect.RegisterMatcher(detect.MatcherSpec{
		Kind:    Kind,
		Aliases: []string{"yolo26-pose", "yolo26n-pose", "pose"},
		Match: func(inputs, outputs []detect.TensorIO) error {
			_, err := ParseLayout(inputs, outputs)
			return err
		},
	})
}

// Layout 描述校验通过的 YOLO26n-pose 输入/输出张量布局。
type Layout struct {
	InputName  string
	OutputName string
	InputSize  int // 正方形输入边长 S（如 320 / 640）
	MaxDet     int // 单帧最大输出候选数 K（如 300）
}

// ParseLayout 校验 ONNX 输入/输出是否符合 YOLO26-pose 端到端免 NMS [1, K, 57] 签名。
func ParseLayout(inputs, outputs []detect.TensorIO) (Layout, error) {
	if len(inputs) != 1 || len(outputs) != 1 {
		return Layout{}, fmt.Errorf("expected 1 input and 1 output, got %d/%d", len(inputs), len(outputs))
	}
	inShape := inputs[0].Shape
	if len(inShape) != 4 || inShape[0] != 1 || inShape[1] != 3 {
		return Layout{}, fmt.Errorf("expected input [1,3,S,S], got %v", inShape)
	}
	s := inShape[2]
	if s <= 0 || inShape[3] != s || s%32 != 0 {
		return Layout{}, fmt.Errorf("expected square multiple-of-32 input, got %v", inShape)
	}
	outShape := outputs[0].Shape
	if len(outShape) != 3 || outShape[0] != 1 || outShape[2] != RowStride || outShape[1] <= 0 {
		return Layout{}, fmt.Errorf("expected output [1,K,%d], got %v", RowStride, outShape)
	}
	// 排除传统非免 NMS 的 [1, N_anchors, C] 导出形态，确保与 vision/detect/yolo 零冲突。
	anchors := (s/8)*(s/8) + (s/16)*(s/16) + (s/32)*(s/32)
	if outShape[1] == anchors {
		return Layout{}, fmt.Errorf("output rows %d equals dense anchor count (not end-to-end NMS-free)", outShape[1])
	}

	inName := inputs[0].Name
	if inName == "" {
		inName = "images"
	}
	outName := outputs[0].Name
	if outName == "" {
		outName = "output0"
	}
	return Layout{
		InputName:  inName,
		OutputName: outName,
		InputSize:  int(s),
		MaxDet:     int(outShape[1]),
	}, nil
}

// FillInputBGR 将 BGR/BGRA 帧做居中灰边 Letterbox、转 RGB 并按 v/255 写入 NCHW 输入张量。
func FillInputBGR(frame detect.RawFrame, dst []float32, inputSize int) (detect.Letterbox, bool) {
	return detect.FillLetterboxBGR(frame, dst, inputSize, inputSize, true, true, 0, Inv255, LetterboxPad)
}

// FillInput 将标准库 image.Image 按相同规则写入 RGB NCHW 输入张量。
func FillInput(img image.Image, dst []float32, inputSize int) (detect.Letterbox, bool) {
	return detect.FillLetterboxImage(img, dst, inputSize, inputSize, true, true, 0, Inv255, LetterboxPad)
}

// Decode 将免 NMS 输出 [1, maxDet, 57] 解码为原图像素坐标下的行人框与 17 个 COCO 关键点（按分数降序）。
func Decode(output []float32, maxDet int, lb detect.Letterbox, frameW, frameH, minScore float64) []detect.Box {
	if frameW <= 0 || frameH <= 0 || maxDet <= 0 || lb.ScaleX <= 0 || lb.ScaleY <= 0 {
		return nil
	}
	if len(output) < maxDet*RowStride {
		maxDet = len(output) / RowStride
	}
	if minScore <= 0 {
		minScore = DefaultDecodeMinScore
	}

	var out []detect.Box
	for i := 0; i < maxDet; i++ {
		base := i * RowStride
		score := float64(output[base+4])
		if math.IsNaN(score) || math.IsInf(score, 0) || score < minScore {
			continue
		}
		clsID := int(math.Round(float64(output[base+5])))
		if clsID != PersonClass {
			continue
		}

		x1 := lb.UnmapX(float64(output[base+0]))
		y1 := lb.UnmapY(float64(output[base+1]))
		x2 := lb.UnmapX(float64(output[base+2]))
		y2 := lb.UnmapY(float64(output[base+3]))
		if x2 <= x1 || y2 <= y1 {
			continue
		}

		kps := make([]detect.Keypoint, NumKeypoints)
		validKPs := 0
		for k := 0; k < NumKeypoints; k++ {
			ko := base + 6 + 3*k
			kx := lb.UnmapX(float64(output[ko+0]))
			ky := lb.UnmapY(float64(output[ko+1]))
			kc := float64(output[ko+2])
			if math.IsNaN(kc) || math.IsInf(kc, 0) || kc < 0 {
				kc = 0
			} else if kc > 1 {
				kc = 1
			}
			cx := detect.ClampCoord(kx, frameW)
			cy := detect.ClampCoord(ky, frameH)
			if kc >= MinValidKeypointConf && !math.IsNaN(kx) && !math.IsInf(kx, 0) && !math.IsNaN(ky) && !math.IsInf(ky, 0) {
				validKPs++
			}
			kps[k] = detect.Keypoint{
				X:    cx,
				Y:    cy,
				Conf: kc,
			}
		}
		if validKPs < MinValidKeypoints {
			continue
		}

		box := detect.ClipBox(detect.Box{
			X:         x1,
			Y:         y1,
			W:         x2 - x1,
			H:         y2 - y1,
			Score:     score,
			Keypoints: kps,
		}, frameW, frameH)
		if box.W >= 4 && box.H >= 4 && box.W <= 4*box.H && box.H <= 6*box.W {
			out = append(out, box)
		}
	}

	sort.Slice(out, func(i, j int) bool { return out[i].Score > out[j].Score })
	return out
}
