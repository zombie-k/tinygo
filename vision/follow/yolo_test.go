package follow

import (
	"image"
	"image/color"
	"math"
	"testing"
)

func TestLetterbox640x480(t *testing.T) {
	scale, padX, padY := LetterboxParams(640, 480, 320)
	if scale != 0.5 || padX != 0 || padY != 40 {
		t.Fatalf("got scale=%v padX=%v padY=%v", scale, padX, padY)
	}
}

func TestFillInputPadsWith114(t *testing.T) {
	img := image.NewRGBA(image.Rect(0, 0, 640, 480))
	for y := 0; y < 480; y++ {
		for x := 0; x < 640; x++ {
			img.SetRGBA(x, y, color.RGBA{R: 255, A: 255})
		}
	}
	dst := make([]float32, 3*320*320)
	FillInput(img, dst, 320)
	const n = 320 * 320
	if math.Abs(float64(dst[0])-114.0/255) > 1e-5 {
		t.Fatalf("pad R = %v", dst[0])
	}
	idx := 40*320 + 0
	if math.Abs(float64(dst[idx])-1) > 0.02 || dst[n+idx] > 0.02 || dst[2*n+idx] > 0.02 {
		t.Fatalf("content RGB = %v %v %v", dst[idx], dst[n+idx], dst[2*n+idx])
	}
}

func TestDecodeOnePerson(t *testing.T) {
	const anchors = 2100
	data := make([]float32, 84*anchors)
	data[0*anchors+0] = 100
	data[1*anchors+0] = 80
	data[2*anchors+0] = 40
	data[3*anchors+0] = 60
	data[4*anchors+0] = 0.9
	data[5*anchors+0] = 0.99 // 类别 1，不能产生框
	boxes := DecodeYOLOv8(data, anchors, 0.45)
	if len(boxes) != 1 {
		t.Fatalf("len=%d", len(boxes))
	}
	got := boxes[0]
	want := Box{X: 80, Y: 50, W: 40, H: 60, Score: 0.9}
	if got.X != want.X || got.Y != want.Y || got.W != want.W || got.H != want.H || math.Abs(got.Score-want.Score) > 1e-6 {
		t.Fatalf("got %+v", got)
	}
}

func TestNMSKeepsHigherScore(t *testing.T) {
	overlap := []Box{
		{X: 0, Y: 0, W: 100, H: 100, Score: 0.6},
		{X: 10, Y: 10, W: 100, H: 100, Score: 0.9},
	}
	kept := NMS(overlap, 0.45)
	if len(kept) != 1 || kept[0].Score != 0.9 {
		t.Fatalf("overlap %+v", kept)
	}
	far := []Box{
		{X: 0, Y: 0, W: 10, H: 10, Score: 0.8},
		{X: 200, Y: 0, W: 10, H: 10, Score: 0.7},
	}
	kept = NMS(far, 0.45)
	if len(kept) != 2 {
		t.Fatalf("far %+v", kept)
	}
}

func TestToChannelsFirst(t *testing.T) {
	// 两个锚点、三个通道。锚点优先时第 0 个锚点的通道 2 是 5。
	src := []float32{1, 2, 5, 3, 4, 6}
	got := ToChannelsFirst(src, 3, 2)
	if got[2*2+0] != 5 || got[0*2+1] != 3 {
		t.Fatalf("%v", got)
	}
}

func TestMapBox(t *testing.T) {
	got := MapBox(Box{X: 10, Y: 50, W: 20, H: 40}, 0.5, 0, 40)
	want := Box{X: 20, Y: 20, W: 40, H: 80}
	if got != want {
		t.Fatalf("got %+v", got)
	}
}

func TestFillInputBGRAndClipBox(t *testing.T) {
	// 2x2 BGR 图像：全红 (B=0, G=0, R=255)
	pix := []byte{
		0, 0, 255, 0, 0, 255,
		0, 0, 255, 0, 0, 255,
	}
	raw := RawFrame{W: 2, H: 2, Stride: 6, Ch: 3, Pix: pix}
	dst := make([]float32, 3*4*4)
	scale, padX, padY := FillInputBGR(raw, dst, 4)
	if scale != 2 || padX != 0 || padY != 0 {
		t.Fatalf("letterbox got (%v,%v,%v), want (2,0,0)", scale, padX, padY)
	}
	// R 通道应接近 1.0，G/B 通道应接近 0.0
	if dst[0] < 0.99 || dst[16] > 0.01 || dst[32] > 0.01 {
		t.Fatalf("RGB mismatch: R=%v G=%v B=%v", dst[0], dst[16], dst[32])
	}

	clipped := ClipBox(Box{X: -10, Y: 450, W: 50, H: 60, Score: 0.9}, 640, 480)
	if clipped.X != 0 || clipped.Y != 450 || clipped.W != 40 || clipped.H != 30 {
		t.Fatalf("ClipBox got %+v", clipped)
	}
}

func TestYOLOEdgeGuardsAnd256Layout(t *testing.T) {
	// dst 过小或 dstSize<=0 不得 panic
	if s, _, _ := FillInput(nil, nil, 320); s != 0 {
		t.Fatalf("nil image scale=%v", s)
	}
	if s, _, _ := FillInputBGR(RawFrame{W: 2, H: 2, Stride: 6, Ch: 3, Pix: make([]byte, 12)}, make([]float32, 10), 320); s != 0 {
		t.Fatalf("short dst scale=%v", s)
	}
	if got := ToChannelsFirst(nil, -1, 10); got != nil {
		t.Fatalf("negative channels=%v", got)
	}

	// DecodeYOLOv8 拒绝 w<=0 / h<=0 / NaN，同时支持 256×256（1344 anchors）
	const anchors256 = 1344 // 32*32 + 16*16 + 8*8
	data := make([]float32, 84*anchors256)
	// anchor 0: 合法 person
	data[0*anchors256+0] = 128
	data[1*anchors256+0] = 128
	data[2*anchors256+0] = 40
	data[3*anchors256+0] = 80
	data[4*anchors256+0] = 0.85
	// anchor 1: w=0 非法框
	data[0*anchors256+1] = 100
	data[1*anchors256+1] = 100
	data[2*anchors256+1] = 0
	data[3*anchors256+1] = 50
	data[4*anchors256+1] = 0.95
	// anchor 2: NaN 分数
	data[4*anchors256+2] = float32(math.NaN())
	boxes := DecodeYOLOv8(data, anchors256, 0.45)
	if len(boxes) != 1 || boxes[0].W != 40 || boxes[0].H != 80 {
		t.Fatalf("unexpected 256 boxes: %+v", boxes)
	}
}
