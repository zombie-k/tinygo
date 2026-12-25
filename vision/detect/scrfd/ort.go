//go:build ort

package scrfd

import (
	"fmt"

	ort "github.com/yalue/onnxruntime_go"
	"github.com/zombie-k/tinygo/vision/detect"
)

func init() {
	detect.RegisterFactory(Kind, newDetector)
}

func newDetector(modelPath string, inputs, outputs []ort.InputOutputInfo) (detect.Detector, error) {
	layout, err := ParseLayout(detect.ToTensorIOs(inputs), detect.ToTensorIOs(outputs))
	if err != nil {
		return nil, fmt.Errorf("scrfd: %w", err)
	}
	outNames := []string{
		layout.Scores[0].Name, layout.Scores[1].Name, layout.Scores[2].Name,
		layout.BBoxes[0].Name, layout.BBoxes[1].Name, layout.BBoxes[2].Name,
		layout.Kps[0].Name, layout.Kps[1].Name, layout.Kps[2].Name,
	}
	numAnchors := layout.NumAnchors
	grid8 := (layout.InputH / Strides[0]) * (layout.InputW / Strides[0])

	return detect.NewORTDetector(detect.ORTDetectorConfig{
		Kind:            Kind,
		Target:          detect.TargetFace,
		ModelPath:       modelPath,
		InputName:       layout.InputName,
		InputW:          layout.InputW,
		InputH:          layout.InputH,
		OutputNames:     outNames,
		Preprocess:      Preprocess,
		DefaultMinScore: DefaultDecodeMinScore,
		Decode: func(outs [][]float32, ctx detect.DecodeContext) ([]detect.Box, error) {
			var scores, bboxes, kps [3][]float32
			for i := 0; i < 3; i++ {
				scores[i], bboxes[i], kps[i] = outs[i], outs[3+i], outs[6+i]
			}
			if grid8 > 0 && len(scores[0]) > 0 {
				switch len(scores[0]) {
				case grid8:
					numAnchors = 1
				case 2 * grid8:
					numAnchors = 2
				default:
					return nil, fmt.Errorf("scrfd: stride-8 output count %d incompatible with %dx%d grid (%d)",
						len(scores[0]), layout.InputW, layout.InputH, grid8)
				}
			}
			boxes := Decode(scores, bboxes, kps, numAnchors, ctx.LB, ctx.FrameW, ctx.FrameH, ctx.MinScore)
			return detect.NMS(boxes, DefaultNMSIoU, detect.DefaultMaxNMSCandidates), nil
		},
	})
}
