//go:build ort

package detect_test

import (
	"image"
	"image/color"
	"os"
	"path/filepath"
	"runtime"
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
	"github.com/zombie-k/tinygo/vision/detect/scrfd"
	"github.com/zombie-k/tinygo/vision/detect/ultraface"
	"github.com/zombie-k/tinygo/vision/detect/yolo"
	"github.com/zombie-k/tinygo/vision/detect/yolo26pose"
	"github.com/zombie-k/tinygo/vision/detect/yunet"
)

func testORTLibPath(t *testing.T) string {
	t.Helper()
	rel := detect.DefaultORTLib()
	if rel == "" {
		t.Skipf("no bundled onnxruntime library for %s/%s", runtime.GOOS, runtime.GOARCH)
	}
	abs, err := filepath.Abs(filepath.Join("../..", rel))
	if err != nil {
		t.Skip(err)
	}
	if _, err := os.Stat(abs); err != nil {
		t.Skipf("onnxruntime shared library not present: %s", abs)
	}
	return abs
}

func TestOpenAutoAndInferenceAllModels(t *testing.T) {
	ortLib := testORTLibPath(t)

	img := image.NewRGBA(image.Rect(0, 0, 640, 480))
	for y := 0; y < 480; y++ {
		for x := 0; x < 640; x++ {
			img.SetRGBA(x, y, color.RGBA{R: 128, G: 128, B: 128, A: 255})
		}
	}
	raw := detect.RawFrame{
		W:      640,
		H:      480,
		Stride: 640 * 3,
		Ch:     3,
		Pix:    make([]byte, 640*480*3),
	}

	cases := []struct {
		name       string
		modelRel   string
		reqKind    detect.Kind
		wantKind   detect.Kind
		wantTarget detect.TargetProfile
	}{
		{"yolo_320_auto", "../models/yolo/yolov8n-320.onnx", detect.KindAuto, yolo.Kind, detect.TargetPerson},
		{"ultraface_rfb320_auto", "../models/ultraface/version-RFB-320.onnx", detect.KindAuto, ultraface.Kind, detect.TargetFace},
		{"ultraface_slim320_explicit", "../models/ultraface/version-slim-320.onnx", ultraface.Kind, ultraface.Kind, detect.TargetFace},
		{"ultraface_rfb640_auto", "../models/ultraface/version-RFB-640.onnx", detect.KindAuto, ultraface.Kind, detect.TargetFace},
		{"yunet_2026may_auto", "../models/yunet/face_detection_yunet_2026may.onnx", detect.KindAuto, yunet.Kind, detect.TargetFace},
		{"scrfd_500m_auto", "../models/scrfd/det_500m.onnx", detect.KindAuto, scrfd.Kind, detect.TargetFace},
		{"yolo26pose_320_auto", "../models/yolo26/yolo26n-pose-320.onnx", detect.KindAuto, yolo26pose.Kind, detect.TargetPerson},
	}

	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			if _, err := os.Stat(tc.modelRel); err != nil {
				t.Skipf("model not present locally: %s", tc.modelRel)
			}
			det, err := detect.Open(tc.reqKind, tc.modelRel, ortLib)
			if err != nil {
				t.Fatalf("detect.Open(%s, %s) failed: %v", tc.reqKind, tc.modelRel, err)
			}
			if det.Kind() != tc.wantKind {
				t.Fatalf("Kind() = %q, want %q", det.Kind(), tc.wantKind)
			}
			if det.Target() != tc.wantTarget {
				t.Fatalf("Target() = %q, want %q", det.Target(), tc.wantTarget)
			}
			if _, err := det.Detect(img); err != nil {
				t.Fatalf("Detect(img) failed: %v", err)
			}
			if _, err := det.DetectBGR(raw); err != nil {
				t.Fatalf("DetectBGR(raw) failed: %v", err)
			}
			// 验证幂等 Close
			if err := det.Close(); err != nil {
				t.Fatalf("first Close failed: %v", err)
			}
			if err := det.Close(); err != nil {
				t.Fatalf("second Close failed: %v", err)
			}
		})
	}
}
