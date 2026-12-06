package detect_test

import (
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
	"github.com/zombie-k/tinygo/vision/detect/ultraface"
	"github.com/zombie-k/tinygo/vision/detect/yolo"
)

func TestNMSAndClipBox(t *testing.T) {
	overlap := []detect.Box{
		{X: 0, Y: 0, W: 100, H: 100, Score: 0.6},
		{X: 10, Y: 10, W: 100, H: 100, Score: 0.9},
	}
	kept := detect.NMS(overlap, 0.45)
	if len(kept) != 1 || kept[0].Score != 0.9 {
		t.Fatalf("overlap NMS got %+v", kept)
	}

	far := []detect.Box{
		{X: 0, Y: 0, W: 10, H: 10, Score: 0.8},
		{X: 200, Y: 0, W: 10, H: 10, Score: 0.7},
	}
	kept = detect.NMS(far, 0.45)
	if len(kept) != 2 {
		t.Fatalf("far NMS got %+v", kept)
	}

	clipped := detect.ClipBox(detect.Box{X: -10, Y: 450, W: 50, H: 60, Score: 0.9}, 640, 480)
	if clipped.X != 0 || clipped.Y != 450 || clipped.W != 40 || clipped.H != 30 {
		t.Fatalf("ClipBox got %+v", clipped)
	}
}

func TestNormalizeKindAndAutoInfer(t *testing.T) {
	// 验证 yolo 与 ultraface 子包通过 init() 自动注册了 Matcher 和别名
	cases := []struct {
		raw     string
		want    detect.Kind
		wantErr bool
	}{
		{"", detect.KindAuto, false},
		{"auto", detect.KindAuto, false},
		{"AUTO", detect.KindAuto, false},
		{"yolo", yolo.Kind, false},
		{"YOLOv8n", yolo.Kind, false},
		{"yolo11", yolo.Kind, false},
		{"ultraface", ultraface.Kind, false},
		{"Ultra", ultraface.Kind, false},
		{"face", ultraface.Kind, false},
		{"unknown-model", "", true},
	}
	for _, tc := range cases {
		got, err := detect.NormalizeKind(tc.raw)
		if (err != nil) != tc.wantErr {
			t.Fatalf("NormalizeKind(%q) err=%v wantErr=%v", tc.raw, err, tc.wantErr)
		}
		if got != tc.want {
			t.Fatalf("NormalizeKind(%q) = %q, want %q", tc.raw, got, tc.want)
		}
	}

	// 自动路由：YOLO 320x320
	kind, err := detect.InferKind(
		[]detect.TensorIO{{Name: "images", Shape: []int64{1, 3, 320, 320}}},
		[]detect.TensorIO{{Name: "output0", Shape: []int64{1, 84, 2100}}},
	)
	if err != nil || kind != yolo.Kind {
		t.Fatalf("InferKind(YOLO) = (%q, %v)", kind, err)
	}

	// 自动路由：UltraFace 320x240（含输出顺序互换）
	kind, err = detect.InferKind(
		[]detect.TensorIO{{Name: "input", Shape: []int64{1, 3, 240, 320}}},
		[]detect.TensorIO{
			{Name: "boxes", Shape: []int64{1, 4420, 4}},
			{Name: "scores", Shape: []int64{1, 4420, 2}},
		},
	)
	if err != nil || kind != ultraface.Kind {
		t.Fatalf("InferKind(UltraFace) = (%q, %v)", kind, err)
	}

	// 不匹配任何已知插件应返回清晰错误
	if _, err := detect.InferKind(
		[]detect.TensorIO{{Name: "in", Shape: []int64{1, 3, 100, 100}}},
		[]detect.TensorIO{{Name: "out", Shape: []int64{1, 10}}},
	); err == nil {
		t.Fatalf("expected error for unrecognized model signature")
	}
}
