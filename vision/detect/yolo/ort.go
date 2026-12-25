//go:build ort

package yolo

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
		return nil, fmt.Errorf("yolo: %w", err)
	}
	inName, outName := inputs[0].Name, outputs[0].Name
	if inName == "" {
		inName = "images"
	}
	if outName == "" {
		outName = "output0"
	}
	var transposeBuf []float32
	if !layout.ChannelMajor {
		transposeBuf = make([]float32, layout.Channels*layout.Anchors)
	}

	return detect.NewORTDetector(detect.ORTDetectorConfig{
		Kind:            Kind,
		Target:          detect.TargetPerson,
		ModelPath:       modelPath,
		InputName:       inName,
		InputW:          layout.InputSize,
		InputH:          layout.InputSize,
		OutputNames:     []string{outName},
		OutputShapes:    []ort.Shape{outputs[0].Dimensions},
		Preprocess:      Preprocess,
		DefaultMinScore: DefaultDecodeMinScore,
		Decode: func(outs [][]float32, ctx detect.DecodeContext) ([]detect.Box, error) {
			data := outs[0]
			if !layout.ChannelMajor {
				transposeBuf = TransposeToChannelsFirst(transposeBuf, data, layout.Channels, layout.Anchors)
				data = transposeBuf
			}
			minSc := ctx.MinScore
			if minSc <= 0 {
				minSc = DefaultDecodeMinScore
			}
			boxes := Decode(data, layout.Anchors, ctx.LB, ctx.FrameW, ctx.FrameH, minSc)
			return detect.NMS(boxes, DefaultNMSIoU, detect.DefaultMaxNMSCandidates), nil
		},
	})
}
