package ultraface

import (
	"image"
	"image/color"
	"math"
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
)

func TestParseLayout(t *testing.T) {
	in320 := []detect.TensorIO{{Name: "input", Shape: []int64{1, 3, 240, 320}}}
	out320 := []detect.TensorIO{
		{Name: "scores", Shape: []int64{1, 4420, 2}},
		{Name: "boxes", Shape: []int64{1, 4420, 4}},
	}
	lay, err := ParseLayout(in320, out320)
	if err != nil || lay.InputW != 320 || lay.InputH != 240 || lay.NumAnchors != 4420 || lay.ScoresIndex != 0 || lay.BoxesIndex != 1 {
		t.Fatalf("ParseLayout 320 got (%+v, %v)", lay, err)
	}

	// RFB-640 且输出顺序互换（boxes 在前，scores 在后）
	in640 := []detect.TensorIO{{Name: "input", Shape: []int64{1, 3, 480, 640}}}
	out640Swapped := []detect.TensorIO{
		{Name: "boxes", Shape: []int64{1, 17640, 4}},
		{Name: "scores", Shape: []int64{1, 17640, 2}},
	}
	lay640, err := ParseLayout(in640, out640Swapped)
	if err != nil || lay640.InputW != 640 || lay640.InputH != 480 || lay640.NumAnchors != 17640 || lay640.ScoresIndex != 1 || lay640.BoxesIndex != 0 {
		t.Fatalf("ParseLayout 640 swapped got (%+v, %v)", lay640, err)
	}

	// 锚点数不一致应拒绝
	badOut := []detect.TensorIO{
		{Name: "scores", Shape: []int64{1, 4420, 2}},
		{Name: "boxes", Shape: []int64{1, 1000, 4}},
	}
	if _, err := ParseLayout(in320, badOut); err == nil {
		t.Fatalf("expected error for mismatched anchor counts")
	}
}

func TestFillInputBGRAndImage(t *testing.T) {
	pix := []byte{
		0, 127, 255, 0, 127, 255,
		0, 127, 255, 0, 127, 255,
	}
	raw := detect.RawFrame{W: 2, H: 2, Stride: 6, Ch: 3, Pix: pix}
	const dstW, dstH = 4, 3
	const n = dstW * dstH
	dstBGR := make([]float32, 3*n)
	if !FillInputBGR(raw, dstBGR, dstW, dstH) {
		t.Fatalf("FillInputBGR returned false")
	}

	wantR := float32(1.0)
	wantG := float32(0.0)
	wantB := float32(-127.0 / 128.0)
	for i := 0; i < n; i++ {
		if math.Abs(float64(dstBGR[i]-wantR)) > 1e-5 ||
			math.Abs(float64(dstBGR[n+i]-wantG)) > 1e-5 ||
			math.Abs(float64(dstBGR[2*n+i]-wantB)) > 1e-5 {
			t.Fatalf("pixel %d got RGB=(%v,%v,%v), want (%v,%v,%v)",
				i, dstBGR[i], dstBGR[n+i], dstBGR[2*n+i], wantR, wantG, wantB)
		}
	}

	img := image.NewRGBA(image.Rect(0, 0, 2, 2))
	for y := 0; y < 2; y++ {
		for x := 0; x < 2; x++ {
			img.SetRGBA(x, y, color.RGBA{R: 255, G: 127, B: 0, A: 255})
		}
	}
	dstImg := make([]float32, 3*n)
	if !FillInput(img, dstImg, dstW, dstH) {
		t.Fatalf("FillInput returned false")
	}
	for i := range dstImg {
		if math.Abs(float64(dstImg[i]-dstBGR[i])) > 1e-5 {
			t.Fatalf("FillInput mismatch at %d: %v vs %v", i, dstImg[i], dstBGR[i])
		}
	}

	if FillInput(nil, dstImg, dstW, dstH) {
		t.Fatalf("expected false for nil image")
	}
	if FillInputBGR(raw, make([]float32, 5), dstW, dstH) {
		t.Fatalf("expected false for short dst")
	}
}

func TestDecodeAndNMS(t *testing.T) {
	const numAnchors = 5
	scores := make([]float32, numAnchors*2)
	boxes := make([]float32, numAnchors*4)

	scores[0*2+0], scores[0*2+1] = 0.08, 0.92
	boxes[0*4+0], boxes[0*4+1], boxes[0*4+2], boxes[0*4+3] = -0.05, 0.25, 0.25, 0.75

	scores[1*2+0], scores[1*2+1] = 0.22, 0.78
	boxes[1*4+0], boxes[1*4+1], boxes[1*4+2], boxes[1*4+3] = 0.02, 0.26, 0.26, 0.74

	scores[2*2+0], scores[2*2+1] = 0.15, 0.85
	boxes[2*4+0], boxes[2*4+1], boxes[2*4+2], boxes[2*4+3] = 0.60, 0.20, 0.80, 0.50

	scores[3*2+0], scores[3*2+1] = 0.05, 0.95
	boxes[3*4+0], boxes[3*4+1], boxes[3*4+2], boxes[3*4+3] = 0.50, 0.20, 0.40, 0.50

	scores[4*2+1] = float32(math.NaN())
	boxes[4*4+0], boxes[4*4+1], boxes[4*4+2], boxes[4*4+3] = 0.10, 0.10, 0.20, 0.20

	decoded := Decode(scores, boxes, numAnchors, 640, 480, 0.45)
	if len(decoded) != 3 {
		t.Fatalf("Decode got %d boxes (%+v), want 3", len(decoded), decoded)
	}
	if decoded[0].X != 0 || decoded[0].Y != 120 || math.Abs(decoded[0].W-160) > 1e-4 || math.Abs(decoded[0].H-240) > 1e-4 {
		t.Fatalf("anchor 0 clipped box mismatch: %+v", decoded[0])
	}

	// topK == 0 不应截断（修复旧版 goface Bug）
	kept := NMS(decoded, 0.30, 200, 0)
	if len(kept) != 2 {
		t.Fatalf("NMS(topK=0) got %d boxes (%+v), want 2", len(kept), kept)
	}
	if math.Abs(kept[0].Score-0.92) > 1e-5 || math.Abs(kept[1].Score-0.85) > 1e-5 {
		t.Fatalf("NMS order mismatch: %+v", kept)
	}

	keptOne := NMS(decoded, 0.30, 200, 1)
	if len(keptOne) != 1 || math.Abs(keptOne[0].Score-0.92) > 1e-5 {
		t.Fatalf("NMS(topK=1) got %+v", keptOne)
	}
}
