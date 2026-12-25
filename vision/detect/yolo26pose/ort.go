//go:build ort

package yolo26pose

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
		return nil, fmt.Errorf("yolo26pose: %w", err)
	}
	return detect.NewORTDetector(detect.ORTDetectorConfig{
		Kind:            Kind,
		Target:          detect.TargetPerson,
		ModelPath:       modelPath,
		InputName:       layout.InputName,
		InputW:          layout.InputSize,
		InputH:          layout.InputSize,
		OutputNames:     []string{layout.OutputName},
		OutputShapes:    []ort.Shape{ort.NewShape(1, int64(layout.MaxDet), RowStride)},
		Preprocess:      Preprocess,
		DefaultMinScore: DefaultDecodeMinScore,
		Decode: func(outs [][]float32, ctx detect.DecodeContext) ([]detect.Box, error) {
			return Decode(outs[0], layout.MaxDet, ctx.LB, ctx.FrameW, ctx.FrameH, ctx.MinScore), nil
		},
	})
}
