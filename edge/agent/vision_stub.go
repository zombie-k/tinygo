//go:build !ort

package main

import (
	"errors"

	"github.com/zombie-k/tinygo/pkg/relay"
)

func newVisionPlugin(cfg visionConfig) (visionRunner, error) {
	if cfg.VisionMode == "" || cfg.VisionMode == relay.VisionOff {
		return nil, nil
	}
	return nil, errors.New("agent: -vision / -vision-mode requires building with `-tags ort` (OpenCV + ONNX Runtime)")
}
