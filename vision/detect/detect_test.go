package detect_test

import (
	"encoding/json"
	"image"
	"image/color"
	"math"
	"strings"
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
	"github.com/zombie-k/tinygo/vision/detect/scrfd"
	"github.com/zombie-k/tinygo/vision/detect/ultraface"
	"github.com/zombie-k/tinygo/vision/detect/yolo"
	"github.com/zombie-k/tinygo/vision/detect/yolo26pose"
	"github.com/zombie-k/tinygo/vision/detect/yunet"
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
		{"yunet", yunet.Kind, false},
		{"yunet2026", yunet.Kind, false},
		{"scrfd", scrfd.Kind, false},
		{"buffalo_sc", scrfd.Kind, false},
		{"yolo26pose", yolo26pose.Kind, false},
		{"pose", yolo26pose.Kind, false},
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

func TestBoxKeypointsJSONOmitEmpty(t *testing.T) {
	raw, err := json.Marshal(detect.Box{X: 1, Y: 2, W: 30, H: 40, Score: 0.9})
	if err != nil {
		t.Fatalf("marshal box without keypoints: %v", err)
	}
	if strings.Contains(string(raw), "Keypoints") {
		t.Fatalf("expected Keypoints omitted when nil, got %s", raw)
	}
	withKP, err := json.Marshal(detect.Box{
		X: 1, Y: 2, W: 30, H: 40, Score: 0.9,
		Keypoints: []detect.Keypoint{{X: 10, Y: 12, Conf: 0.9}},
	})
	if err != nil || !strings.Contains(string(withKP), `"Keypoints":[`) {
		t.Fatalf("expected Keypoints serialized when non-empty, got %s err=%v", withKP, err)
	}
}

func TestFillLetterboxBGRZeroAllocAndEdgeCases(t *testing.T) {
	// 1x1 极小图与非 32 倍数尺寸（零 panic）
	tiny := detect.RawFrame{W: 1, H: 1, Ch: 3, Pix: []byte{20, 40, 60}}
	dstTiny := make([]float32, 3*17*13)
	lb, ok := detect.FillLetterboxBGR(tiny, dstTiny, 17, 13, true, true, 0, 1, -1)
	if !ok || lb.NewW != 13 || lb.NewH != 13 || lb.PadX != 2 || lb.PadY != 0 {
		t.Fatalf("1x1 letterbox unexpected: ok=%v lb=%+v", ok, lb)
	}
	// Image 版本同样正常
	img := image.NewRGBA(image.Rect(0, 0, 1, 1))
	img.SetRGBA(0, 0, color.RGBA{R: 60, G: 40, B: 20, A: 255})
	dstImg := make([]float32, 3*17*13)
	if _, ok := detect.FillLetterboxImage(img, dstImg, 17, 13, true, true, 0, 1, -1); !ok {
		t.Fatalf("FillLetterboxImage 1x1 failed")
	}
	for i := range dstTiny {
		if math.Abs(float64(dstTiny[i]-dstImg[i])) > 1e-4 {
			t.Fatalf("BGR vs Image mismatch at %d: %v vs %v", i, dstTiny[i], dstImg[i])
		}
	}
	// 非法输入均返回 false，零 panic
	if _, ok := detect.FillLetterboxBGR(detect.RawFrame{}, dstTiny, 17, 13, false, false, 0, 1, 0); ok {
		t.Fatalf("expected false for empty frame")
	}
	if _, ok := detect.FillLetterboxBGR(tiny, dstTiny, -10, -10, false, false, 0, 1, 0); ok {
		t.Fatalf("expected false for negative dst")
	}

	// 热路径零每帧堆分配断言（仅在非 -race 下检查，避免 race 检测器插桩影响计数）
	frame := detect.RawFrame{W: 64, H: 48, Stride: 64 * 3, Ch: 3, Pix: make([]byte, 64*48*3)}
	dst := make([]float32, 3*32*32)
	if allocs := testing.AllocsPerRun(50, func() {
		_, _ = detect.FillLetterboxBGR(frame, dst, 32, 32, true, true, 0, 1.0/255.0, 114.0/255.0)
	}); allocs != 0 {
		t.Fatalf("FillLetterboxBGR allocated %.1f times/op, want 0", allocs)
	}
}
