//go:build ort

package yunet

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
		return nil, fmt.Errorf("yunet: %w", err)
	}
	outNames := make([]string, 0, 12)
	outShapes := make([]ort.Shape, 0, 12)
	for si, stride := range Strides {
		n := int64((layout.InputH / stride) * (layout.InputW / stride))
		outNames = append(outNames,
			outputs[layout.ClsIndex[si]].Name,
			outputs[layout.ObjIndex[si]].Name,
			outputs[layout.BBoxIndex[si]].Name,
			outputs[layout.KpsIndex[si]].Name,
		)
		outShapes = append(outShapes,
			ort.NewShape(1, n, 1),
			ort.NewShape(1, n, 1),
			ort.NewShape(1, n, 4),
			ort.NewShape(1, n, 10),
		)
	}

	return detect.NewORTDetector(detect.ORTDetectorConfig{
		Kind:            Kind,
		Target:          detect.TargetFace,
		ModelPath:       modelPath,
		InputName:       layout.InputName,
		InputW:          layout.InputW,
		InputH:          layout.InputH,
		OutputNames:     outNames,
		OutputShapes:    outShapes,
		Preprocess:      Preprocess,
		DefaultMinScore: DefaultDecodeMinScore,
		Decode: func(outs [][]float32, ctx detect.DecodeContext) ([]detect.Box, error) {
			var cls, obj, bbox, kps [3][]float32
			for i := 0; i < 3; i++ {
				cls[i], obj[i], bbox[i], kps[i] = outs[4*i], outs[4*i+1], outs[4*i+2], outs[4*i+3]
			}
			boxes := Decode(cls, obj, bbox, kps, ctx.LB, ctx.FrameW, ctx.FrameH, ctx.MinScore)
			return detect.NMS(boxes, DefaultNMSIoU, detect.DefaultMaxNMSCandidates), nil
		},
	})
}
