//go:build !ort

package main

import "errors"

func newVisionPlugin(cfg visionConfig) (visionRunner, error) {
	if !cfg.Enabled {
		return nil, nil
	}
	return nil, errors.New("agent: -vision requires building with `-tags ort` (OpenCV + ONNX Runtime)")
}
