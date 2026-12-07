//go:build !ort

package main

import "errors"

type visionConfig struct {
	Enabled      bool
	Camera       string
	RotateDeg    int
	DetectorKind string
	ModelPath    string
	ORTLib       string
	TrackMode    string
	YawSign      float64
	PitchSign    float64
}

func newVisionPlugin(cfg visionConfig) (visionRunner, error) {
	if !cfg.Enabled {
		return nil, nil
	}
	return nil, errors.New("agent: -vision requires building with `-tags ort` (OpenCV + ONNX Runtime)")
}
