package scrfd

import (
	"math"
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
)

func TestParseLayout2DDynamicAnd3DStatic(t *testing.T) {
	// 1. InsightFace buffalo_sc/det_500m.onnx 真实形态：动态输入 + 9 个 2D 输出（纯数字节点名）
	inDyn := []detect.TensorIO{{Name: "input.1", Shape: []int64{1, 3, -1, -1}}}
	outDyn := []detect.TensorIO{
		{Name: "448", Shape: []int64{-1, 1}},
		{Name: "471", Shape: []int64{-1, 1}},
		{Name: "494", Shape: []int64{-1, 1}},
		{Name: "451", Shape: []int64{-1, 4}},
		{Name: "474", Shape: []int64{-1, 4}},
		{Name: "497", Shape: []int64{-1, 4}},
		{Name: "454", Shape: []int64{-1, 10}},
		{Name: "477", Shape: []int64{-1, 10}},
		{Name: "500", Shape: []int64{-1, 10}},
	}
	lay, err := ParseLayout(inDyn, outDyn)
	if err != nil {
		t.Fatalf("ParseLayout 2D dynamic: %v", err)
	}
	if lay.InputW != 320 || lay.InputH != 320 || lay.NumAnchors != 2 || lay.Scores[0].Rank != 2 {
		t.Fatalf("unexpected dynamic layout: %+v", lay)
	}
	if kind, err := detect.InferKind(inDyn, outDyn); err != nil || kind != Kind {
		t.Fatalf("InferKind = (%q, %v), want (%q, nil)", kind, err, Kind)
	}

	// 2. 乱序静态 3D 输出（320x320，stride 32/8/16 乱序导出，验证按行数自动排序）
	inStat := []detect.TensorIO{{Name: "input", Shape: []int64{1, 3, 320, 320}}}
	outStat := []detect.TensorIO{
		{Name: "s32", Shape: []int64{1, 200, 1}},
		{Name: "s8", Shape: []int64{1, 3200, 1}},
		{Name: "s16", Shape: []int64{1, 800, 1}},
		{Name: "b16", Shape: []int64{1, 800, 4}},
		{Name: "b32", Shape: []int64{1, 200, 4}},
		{Name: "b8", Shape: []int64{1, 3200, 4}},
		{Name: "k8", Shape: []int64{1, 3200, 10}},
		{Name: "k32", Shape: []int64{1, 200, 10}},
		{Name: "k16", Shape: []int64{1, 800, 10}},
	}
	lay2, err := ParseLayout(inStat, outStat)
	if err != nil {
		t.Fatalf("ParseLayout 3D static: %v", err)
	}
	if lay2.Scores[0].Name != "s8" || lay2.Scores[1].Name != "s16" || lay2.Scores[2].Name != "s32" {
		t.Fatalf("stride sort failed: %+v", lay2.Scores)
	}
	if lay2.BBoxes[0].Name != "b8" || lay2.Kps[2].Name != "k32" {
		t.Fatalf("bbox/kps sort failed: %+v / %+v", lay2.BBoxes, lay2.Kps)
	}

	// 3. InsightFace 官方 det_500m.onnx 真实形态：动态输入 [1,3,-1,-1] + 静态 640x640 输出元数据 [12800/3200/800]
	outMixed := []detect.TensorIO{
		{Name: "443", Shape: []int64{12800, 1}},
		{Name: "468", Shape: []int64{3200, 1}},
		{Name: "493", Shape: []int64{800, 1}},
		{Name: "446", Shape: []int64{12800, 4}},
		{Name: "471", Shape: []int64{3200, 4}},
		{Name: "496", Shape: []int64{800, 4}},
		{Name: "449", Shape: []int64{12800, 10}},
		{Name: "474", Shape: []int64{3200, 10}},
		{Name: "499", Shape: []int64{800, 10}},
	}
	lay3, err := ParseLayout(inDyn, outMixed)
	if err != nil {
		t.Fatalf("ParseLayout mixed official det_500m: %v", err)
	}
	if lay3.InputW != 320 || lay3.InputH != 320 || lay3.Scores[0].Name != "443" || lay3.Scores[2].Name != "493" {
		t.Fatalf("unexpected mixed layout: %+v", lay3)
	}
}

func TestFillInputBGRSwapRBAndPadValue(t *testing.T) {
	// 4x2 BGR 图像（宽大于高，缩放进 32x32 时底部补边）: B=0, G=127, R=255
	pix := make([]byte, 4*2*3)
	for i := 0; i < len(pix); i += 3 {
		pix[i], pix[i+1], pix[i+2] = 0, 127, 255
	}
	dst := make([]float32, 3*32*32)
	lb, ok := FillInputBGR(detect.RawFrame{W: 4, H: 2, Ch: 3, Pix: pix}, dst, 32, 32)
	if !ok || lb.NewW != 32 || lb.NewH != 16 {
		t.Fatalf("FillInputBGR unexpected lb=%+v ok=%v", lb, ok)
	}
	plane := 32 * 32
	// 有效区左上角：RGB = (255, 127, 0) -> ((255-127.5)/128, -0.5/128, -127.5/128)
	if math.Abs(float64(dst[0]-float32((255-127.5)/128))) > 1e-4 {
		t.Fatalf("R plane=%v", dst[0])
	}
	if math.Abs(float64(dst[2*plane]-PadValue)) > 1e-4 {
		t.Fatalf("B plane=%v", dst[2*plane])
	}
	// 底部填充区 (y=20, x=0) 必须等于 PadValue = -127.5/128
	if math.Abs(float64(dst[20*32]-PadValue)) > 1e-4 {
		t.Fatalf("pad pixel=%v, want %v", dst[20*32], PadValue)
	}
}

func TestDecodeDistanceAnd5Keypoints(t *testing.T) {
	lb, _ := detect.ComputeLetterbox(640, 480, 320, 320, false) // scale=0.5
	var scores, bboxes, kps [3][]float32
	for si, stride := range Strides {
		n := (320 / stride) * (320 / stride) * 2
		scores[si] = make([]float32, n)
		bboxes[si] = make([]float32, 4*n)
		kps[si] = make([]float32, 10*n)
	}
	// stride=16 (20x20x2), cell (r=5, c=10), anchor=1 -> 中心 (160, 80)
	// l=2, t=2, r=2, b=3 格 -> 输入 [128, 48, 192, 128] -> 原图 [256, 96, 384, 256] (W=128, H=160)
	idx := (5*20+10)*2 + 1
	scores[1][idx] = 0.88
	bboxes[1][4*idx+0] = 2
	bboxes[1][4*idx+1] = 2
	bboxes[1][4*idx+2] = 2
	bboxes[1][4*idx+3] = 3
	// 鼻尖 kp[2] 偏移 (0, 0.5) -> 输入 (160, 88) -> 原图 (320, 176)
	kps[1][10*idx+4] = 0
	kps[1][10*idx+5] = 0.5

	boxes := Decode(scores, bboxes, kps, 2, lb, 640, 480, 0.5)
	if len(boxes) != 1 {
		t.Fatalf("got %d boxes, want 1", len(boxes))
	}
	b := boxes[0]
	if math.Abs(b.X-256) > 1e-2 || math.Abs(b.Y-96) > 1e-2 || math.Abs(b.W-128) > 1e-2 || math.Abs(b.H-160) > 1e-2 {
		t.Fatalf("box=%+v, want X=256 Y=96 W=128 H=160", b)
	}
	if len(b.Keypoints) != 5 || math.Abs(b.Keypoints[2].X-320) > 1e-2 || math.Abs(b.Keypoints[2].Y-176) > 1e-2 {
		t.Fatalf("nose kp=%+v, want (320,176)", b.Keypoints)
	}
}
