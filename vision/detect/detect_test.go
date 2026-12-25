package detect_test

import (
	"encoding/json"
	"image"
	"image/color"
	"math"
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
	"github.com/zombie-k/tinygo/vision/detect/scrfd"
	"github.com/zombie-k/tinygo/vision/detect/ultraface"
	"github.com/zombie-k/tinygo/vision/detect/yolo"
	"github.com/zombie-k/tinygo/vision/detect/yolo26pose"
	"github.com/zombie-k/tinygo/vision/detect/yunet"
)

func TestBoxJSONAndSanitize(t *testing.T) {
	b := detect.Box{
		X: 10, Y: 20, W: 30, H: 40, Score: 0.9,
		Keypoints: []detect.Keypoint{{X: 12.34, Y: 22.56, Conf: 0.8765}},
	}
	raw, err := json.Marshal(b)
	if err != nil {
		t.Fatal(err)
	}
	var m map[string]any
	if err := json.Unmarshal(raw, &m); err != nil {
		t.Fatal(err)
	}
	for _, k := range []string{"x", "y", "w", "h", "score", "keypoints"} {
		if _, ok := m[k]; !ok {
			t.Fatalf("missing snake_case key %q in %s", k, raw)
		}
	}

	dirty := detect.Box{X: math.NaN(), Y: math.Inf(1), W: 10, H: 20, Score: 0.5,
		Keypoints: []detect.Keypoint{{X: math.NaN(), Y: 1, Conf: 0.9}}}
	clean := detect.SanitizeBox(dirty)
	if !detect.IsFiniteBox(clean) || clean.X != 0 || clean.Y != 0 || clean.Keypoints[0].X != 0 {
		t.Fatalf("SanitizeBox failed: %+v", clean)
	}
}

func TestNMSMaxCandidatesCap(t *testing.T) {
	boxes := make([]detect.Box, 500)
	for i := range boxes {
		// 互不重叠的框，验证 maxCandidates 严格截断并按分数降序保留。
		boxes[i] = detect.Box{X: float64(i * 10), Y: 0, W: 5, H: 5, Score: float64(i) / 500.0}
	}
	kept := detect.NMS(boxes, 0.45, 50)
	if len(kept) != 50 {
		t.Fatalf("len(kept) = %d, want 50", len(kept))
	}
	if kept[0].Score < kept[len(kept)-1].Score {
		t.Fatal("NMS output not sorted descending by score")
	}
	if kept[0].Score != boxes[499].Score {
		t.Fatalf("top score = %v, want %v", kept[0].Score, boxes[499].Score)
	}
}

func TestPreprocessImageMatchesBGRBilinear(t *testing.T) {
	// 构造 8x6 渐变图，验证 FillTensorImage 与 FillTensorBGR 在 Letterbox 和 Stretch 模式下逐像素一致（根治 YOLO 近邻 vs 双线性漂移）。
	const w, h = 8, 6
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	pix := make([]byte, w*h*3)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			r := uint8(x * 30)
			g := uint8(y * 40)
			b := uint8((x + y) * 15)
			img.SetRGBA(x, y, color.RGBA{R: r, G: g, B: b, A: 255})
			off := (y*w + x) * 3
			pix[off+0], pix[off+1], pix[off+2] = b, g, r
		}
	}
	raw := detect.RawFrame{W: w, H: h, Stride: w * 3, Ch: 3, Pix: pix}

	specs := []struct {
		name string
		spec detect.PreprocessSpec
	}{
		{"yolo_letterbox", yolo.Preprocess},
		{"ultraface_stretch", ultraface.Preprocess},
		{"yunet_bgr", yunet.Preprocess},
	}
	for _, tc := range specs {
		dstImg := make([]float32, 3*12*12)
		dstBGR := make([]float32, 3*12*12)
		lb1, ok1 := detect.FillTensorImage(img, dstImg, 12, 12, tc.spec)
		lb2, ok2 := detect.FillTensorBGR(raw, dstBGR, 12, 12, tc.spec)
		if !ok1 || !ok2 || lb1 != lb2 {
			t.Fatalf("%s: letterbox mismatch ok=(%v,%v) lb=(%+v,%+v)", tc.name, ok1, ok2, lb1, lb2)
		}
		for i := range dstImg {
			if diff := math.Abs(float64(dstImg[i] - dstBGR[i])); diff > 1e-4 {
				t.Fatalf("%s: tensor[%d] img=%v vs bgr=%v (diff=%v)", tc.name, i, dstImg[i], dstBGR[i], diff)
			}
		}
	}
}

func TestInferKindAllFivePlugins(t *testing.T) {
	cases := []struct {
		want    detect.Kind
		inputs  []detect.TensorIO
		outputs []detect.TensorIO
	}{
		{
			want:    yolo.Kind,
			inputs:  []detect.TensorIO{{Name: "images", Shape: []int64{1, 3, 320, 320}}},
			outputs: []detect.TensorIO{{Name: "output0", Shape: []int64{1, 84, 2100}}},
		},
		{
			want:   ultraface.Kind,
			inputs: []detect.TensorIO{{Name: "input", Shape: []int64{1, 3, 240, 320}}},
			outputs: []detect.TensorIO{
				{Name: "scores", Shape: []int64{1, 4420, 2}},
				{Name: "boxes", Shape: []int64{1, 4420, 4}},
			},
		},
		{
			want:    yolo26pose.Kind,
			inputs:  []detect.TensorIO{{Name: "images", Shape: []int64{1, 3, 320, 320}}},
			outputs: []detect.TensorIO{{Name: "output0", Shape: []int64{1, 300, 57}}},
		},
		{
			want:   yunet.Kind,
			inputs: []detect.TensorIO{{Name: "input", Shape: []int64{1, 3, 256, 320}}},
			outputs: []detect.TensorIO{
				{Name: "cls_8", Shape: []int64{1, 1280, 1}}, {Name: "obj_8", Shape: []int64{1, 1280, 1}},
				{Name: "bbox_8", Shape: []int64{1, 1280, 4}}, {Name: "kps_8", Shape: []int64{1, 1280, 10}},
				{Name: "cls_16", Shape: []int64{1, 320, 1}}, {Name: "obj_16", Shape: []int64{1, 320, 1}},
				{Name: "bbox_16", Shape: []int64{1, 320, 4}}, {Name: "kps_16", Shape: []int64{1, 320, 10}},
				{Name: "cls_32", Shape: []int64{1, 80, 1}}, {Name: "obj_32", Shape: []int64{1, 80, 1}},
				{Name: "bbox_32", Shape: []int64{1, 80, 4}}, {Name: "kps_32", Shape: []int64{1, 80, 10}},
			},
		},
		{
			want:   scrfd.Kind,
			inputs: []detect.TensorIO{{Name: "input.1", Shape: []int64{1, 3, -1, -1}}},
			outputs: []detect.TensorIO{
				{Name: "score_8", Shape: []int64{12800, 1}}, {Name: "score_16", Shape: []int64{3200, 1}}, {Name: "score_32", Shape: []int64{800, 1}},
				{Name: "bbox_8", Shape: []int64{12800, 4}}, {Name: "bbox_16", Shape: []int64{3200, 4}}, {Name: "bbox_32", Shape: []int64{800, 4}},
				{Name: "kps_8", Shape: []int64{12800, 10}}, {Name: "kps_16", Shape: []int64{3200, 10}}, {Name: "kps_32", Shape: []int64{800, 10}},
			},
		},
	}

	for _, tc := range cases {
		got, err := detect.InferKind(tc.inputs, tc.outputs)
		if err != nil || got != tc.want {
			t.Fatalf("InferKind want %q, got (%q, %v)", tc.want, got, err)
		}
	}
}

func TestPluginDecodersSmoke(t *testing.T) {
	// 1. YOLO Decode
	lbY, _ := detect.ComputeLetterbox(640, 480, 320, 320, true)
	yData := make([]float32, 5*2)
	yData[0*2+0], yData[1*2+0], yData[2*2+0], yData[3*2+0], yData[4*2+0] = 160, 160, 100, 120, 0.85
	yBoxes := yolo.Decode(yData, 2, lbY, 640, 480, 0.5)
	if len(yBoxes) != 1 || math.Abs(yBoxes[0].X+yBoxes[0].W/2-320) > 2 {
		t.Fatalf("yolo.Decode unexpected: %+v", yBoxes)
	}

	// 2. UltraFace Decode
	uBoxes := ultraface.Decode([]float32{0.1, 0.9}, []float32{0.25, 0.25, 0.75, 0.75}, 1, 640, 480, 0.5)
	if len(uBoxes) != 1 || math.Abs(uBoxes[0].W-320) > 1 {
		t.Fatalf("ultraface.Decode unexpected: %+v", uBoxes)
	}

	// 3. YOLO26Pose Decode
	pOut := make([]float32, yolo26pose.RowStride)
	pOut[0], pOut[1], pOut[2], pOut[3], pOut[4], pOut[5] = 80, 80, 200, 240, 0.9, 0
	for k := 0; k < 5; k++ {
		pOut[6+3*k], pOut[6+3*k+1], pOut[6+3*k+2] = 140, 140, 0.9
	}
	pBoxes := yolo26pose.Decode(pOut, 1, lbY, 640, 480, 0.5)
	if len(pBoxes) != 1 || len(pBoxes[0].Keypoints) != 17 {
		t.Fatalf("yolo26pose.Decode unexpected: %+v", pBoxes)
	}

	// 4. SCRFD Decode
	lbS, _ := detect.ComputeLetterbox(640, 480, 320, 320, false)
	var sScores, sBBoxes, sKps [3][]float32
	for i, st := range scrfd.Strides {
		n := (320 / st) * (320 / st) * 2
		sScores[i] = make([]float32, n)
		sBBoxes[i] = make([]float32, 4*n)
		sKps[i] = make([]float32, 10*n)
	}
	sScores[2][0] = 0.92
	sBBoxes[2][0], sBBoxes[2][1], sBBoxes[2][2], sBBoxes[2][3] = 0, 0, 2, 2
	sBoxes := scrfd.Decode(sScores, sBBoxes, sKps, 2, lbS, 640, 480, 0.5)
	if len(sBoxes) != 1 || len(sBoxes[0].Keypoints) != 5 {
		t.Fatalf("scrfd.Decode unexpected: %+v", sBoxes)
	}

	// 5. YuNet Decode
	lbU, _ := detect.ComputeLetterbox(640, 480, 320, 256, false)
	var uCls, uObj, uBBox, uKps [3][]float32
	for i, st := range yunet.Strides {
		n := (256 / st) * (320 / st)
		uCls[i] = make([]float32, n)
		uObj[i] = make([]float32, n)
		uBBox[i] = make([]float32, 4*n)
		uKps[i] = make([]float32, 10*n)
	}
	uCls[2][11] = 0.9
	uObj[2][11] = 0.9
	uBBox[2][11*4+2] = 0.5
	uBBox[2][11*4+3] = 0.5
	ynBoxes := yunet.Decode(uCls, uObj, uBBox, uKps, lbU, 640, 480, 0.5)
	if len(ynBoxes) != 1 || len(ynBoxes[0].Keypoints) != 5 {
		t.Fatalf("yunet.Decode unexpected: %+v", ynBoxes)
	}
}
