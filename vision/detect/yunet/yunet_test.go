package yunet

import (
	"math"
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
)

func sampleYuNetIO(h, w int64) ([]detect.TensorIO, []detect.TensorIO) {
	inputs := []detect.TensorIO{{Name: "input", Shape: []int64{1, 3, h, w}}}
	var outputs []detect.TensorIO
	for _, s := range []string{"8", "16", "32"} {
		outputs = append(outputs, detect.TensorIO{Name: "cls_" + s, Shape: []int64{1, -1, 1}})
	}
	for _, s := range []string{"8", "16", "32"} {
		outputs = append(outputs, detect.TensorIO{Name: "obj_" + s, Shape: []int64{1, -1, 1}})
	}
	for _, s := range []string{"8", "16", "32"} {
		outputs = append(outputs, detect.TensorIO{Name: "bbox_" + s, Shape: []int64{1, -1, 4}})
	}
	for _, s := range []string{"8", "16", "32"} {
		outputs = append(outputs, detect.TensorIO{Name: "kps_" + s, Shape: []int64{1, -1, 10}})
	}
	return inputs, outputs
}

func TestParseLayoutAndInferKind(t *testing.T) {
	// 动态输入维度（OpenCV Zoo 2026may 默认导出形态）
	in, out := sampleYuNetIO(-1, -1)
	lay, err := ParseLayout(in, out)
	if err != nil {
		t.Fatalf("ParseLayout dynamic: %v", err)
	}
	if lay.InputW != DefaultInputW || lay.InputH != DefaultInputH {
		t.Fatalf("dynamic default size = %dx%d, want %dx%d", lay.InputW, lay.InputH, DefaultInputW, DefaultInputH)
	}
	if kind, err := detect.InferKind(in, out); err != nil || kind != Kind {
		t.Fatalf("InferKind = (%q, %v), want (%q, nil)", kind, err, Kind)
	}

	// 静态 32 倍数输入
	in2, out2 := sampleYuNetIO(320, 320)
	lay2, err := ParseLayout(in2, out2)
	if err != nil || lay2.InputW != 320 || lay2.InputH != 320 {
		t.Fatalf("ParseLayout static 320: %+v err=%v", lay2, err)
	}
}

func TestFillInputBGRKeepsBGR255(t *testing.T) {
	// 2x2 BGR 图像：B=10, G=120, R=240
	pix := make([]byte, 2*2*3)
	for i := 0; i < len(pix); i += 3 {
		pix[i], pix[i+1], pix[i+2] = 10, 120, 240
	}
	dst := make([]float32, 3*32*32)
	lb, ok := FillInputBGR(detect.RawFrame{W: 2, H: 2, Ch: 3, Pix: pix}, dst, 32, 32)
	if !ok || lb.ScaleX != 16 || lb.ScaleY != 16 {
		t.Fatalf("FillInputBGR failed: ok=%v lb=%+v", ok, lb)
	}
	plane := 32 * 32
	if math.Abs(float64(dst[0]-10)) > 1e-3 || math.Abs(float64(dst[plane]-120)) > 1e-3 || math.Abs(float64(dst[2*plane]-240)) > 1e-3 {
		t.Fatalf("expected BGR [10,120,240], got [%.1f, %.1f, %.1f]", dst[0], dst[plane], dst[2*plane])
	}
}

func TestDecodeBoxAnd5Keypoints(t *testing.T) {
	lb, _ := detect.ComputeLetterbox(640, 480, 320, 256, false) // scale = 0.5
	var cls, obj, bbox, kps [3][]float32
	for si, stride := range Strides {
		n := (320 / stride) * (256 / stride)
		cls[si] = make([]float32, n)
		obj[si] = make([]float32, n)
		bbox[si] = make([]float32, 4*n)
		kps[si] = make([]float32, 10*n)
	}
	// 在 stride=16（20x16 网格）的 (r=5, c=10) 处放置一个人脸：
	// cx=(10+0)*16=160 -> 原图 320；cy=(5+0)*16=80 -> 原图 160；
	// w=exp(ln(4))*16=64 -> 原图 128；h=exp(ln(5))*16=80 -> 原图 160。
	cols := 320 / 16
	idx := 5*cols + 10
	cls[1][idx] = 0.81
	obj[1][idx] = 1.0
	bbox[1][4*idx+0] = 0
	bbox[1][4*idx+1] = 0
	bbox[1][4*idx+2] = float32(math.Log(4))
	bbox[1][4*idx+3] = float32(math.Log(5))
	// 右眼偏移 (-1, -0.5) 格 -> 输入 (144, 72) -> 原图 (288, 144)
	kps[1][10*idx+0] = -1
	kps[1][10*idx+1] = -0.5

	boxes := Decode(cls, obj, bbox, kps, lb, 640, 480, 0.5)
	if len(boxes) != 1 {
		t.Fatalf("got %d boxes, want 1", len(boxes))
	}
	b := boxes[0]
	if math.Abs(b.Score-0.9) > 1e-4 {
		t.Fatalf("score=%.4f, want 0.9", b.Score)
	}
	if math.Abs(b.X-256) > 1e-2 || math.Abs(b.Y-80) > 1e-2 || math.Abs(b.W-128) > 1e-2 || math.Abs(b.H-160) > 1e-2 {
		t.Fatalf("box=%+v, want X=256 Y=80 W=128 H=160", b)
	}
	if len(b.Keypoints) != 5 {
		t.Fatalf("keypoints len=%d, want 5", len(b.Keypoints))
	}
	if math.Abs(b.Keypoints[0].X-288) > 1e-2 || math.Abs(b.Keypoints[0].Y-144) > 1e-2 {
		t.Fatalf("kp0=%+v, want (288,144)", b.Keypoints[0])
	}
}
