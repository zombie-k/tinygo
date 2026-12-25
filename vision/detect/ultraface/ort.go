//go:build ort

package ultraface

import (
	"fmt"
	"math"
	"os"

	ort "github.com/yalue/onnxruntime_go"
	"github.com/zombie-k/tinygo/vision/detect"
)

func init() {
	detect.RegisterFactory(Kind, newDetector)
}

func newDetector(modelPath string, inputs, outputs []ort.InputOutputInfo) (detect.Detector, error) {
	layout, err := ParseLayout(detect.ToTensorIOs(inputs), detect.ToTensorIOs(outputs))
	if err != nil {
		return nil, fmt.Errorf("ultraface: %w", err)
	}
	inName := inputs[0].Name
	if inName == "" {
		inName = "input"
	}
	scoresInfo := outputs[layout.ScoresIndex]
	boxesInfo := outputs[layout.BoxesIndex]
	scoresName, boxesName := scoresInfo.Name, boxesInfo.Name
	if scoresName == "" {
		scoresName = "scores"
	}
	if boxesName == "" {
		boxesName = "boxes"
	}
	warnedAspect := false

	return detect.NewORTDetector(detect.ORTDetectorConfig{
		Kind:            Kind,
		Target:          detect.TargetFace,
		ModelPath:       modelPath,
		InputName:       inName,
		InputW:          layout.InputW,
		InputH:          layout.InputH,
		OutputNames:     []string{scoresName, boxesName},
		OutputShapes:    []ort.Shape{scoresInfo.Dimensions, boxesInfo.Dimensions},
		Preprocess:      Preprocess,
		DefaultMinScore: DefaultDecodeMinScore,
		Decode: func(outs [][]float32, ctx detect.DecodeContext) ([]detect.Box, error) {
			if !warnedAspect && ctx.FrameW > 0 && ctx.FrameH > 0 {
				inRatio := float64(layout.InputW) / float64(layout.InputH)
				if frRatio := ctx.FrameW / ctx.FrameH; math.Abs(frRatio-inRatio)/inRatio > 0.15 {
					warnedAspect = true
					fmt.Fprintf(os.Stderr, "ultraface: warning: frame %.0fx%.0f stretched to %dx%d\n",
						ctx.FrameW, ctx.FrameH, layout.InputW, layout.InputH)
				}
			}
			minSc := ctx.MinScore
			if minSc <= 0 {
				minSc = DefaultDecodeMinScore
			}
			boxes := Decode(outs[0], outs[1], layout.NumAnchors, ctx.FrameW, ctx.FrameH, minSc)
			return NMS(boxes, DefaultNMSIoU, DefaultCandidateSize, 0), nil
		},
	})
}
