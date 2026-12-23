package yolo26pose

import (
	"math"
	"testing"

	"github.com/zombie-k/tinygo/vision/detect"
)

func TestParseLayoutAndNonConflict(t *testing.T) {
	in := []detect.TensorIO{{Name: "images", Shape: []int64{1, 3, 320, 320}}}
	out := []detect.TensorIO{{Name: "output0", Shape: []int64{1, 300, 57}}}
	lay, err := ParseLayout(in, out)
	if err != nil {
		t.Fatalf("ParseLayout: %v", err)
	}
	if lay.InputSize != 320 || lay.MaxDet != 300 {
		t.Fatalf("unexpected layout: %+v", lay)
	}
	if kind, err := detect.InferKind(in, out); err != nil || kind != Kind {
		t.Fatalf("InferKind = (%q, %v), want (%q, nil)", kind, err, Kind)
	}

	// 常规 YOLOv8n [1, 84, 2100] 与旧非免 NMS [1, 2100, 57] 必须被拒绝
	for _, bad := range [][]int64{{1, 84, 2100}, {1, 2100, 57}, {1, 300, 56}} {
		if _, err := ParseLayout(in, []detect.TensorIO{{Name: "output0", Shape: bad}}); err == nil {
			t.Fatalf("expected error for output shape %v", bad)
		}
	}
}

func TestDecodeCenteredLetterboxAnd17Keypoints(t *testing.T) {
	// 原图 640x480 -> 320x320 居中 letterbox：scale=0.5, padX=0, padY=40
	lb, ok := detect.ComputeLetterbox(640, 480, 320, 320, true)
	if !ok || lb.PadX != 0 || lb.PadY != 40 {
		t.Fatalf("unexpected lb: %+v", lb)
	}
	out := make([]float32, 3*RowStride)
	// Row 0: 低于阈值，忽略
	out[4] = 0.20
	// Row 1: 合法 person，输入框 [100, 90, 200, 240] -> 原图 [200, 100, 400, 400] (W=200, H=300)，具备 >=3 个有效关键点
	b1 := RowStride
	out[b1+0], out[b1+1], out[b1+2], out[b1+3] = 100, 90, 200, 240
	out[b1+4] = 0.92
	out[b1+5] = 0
	// COCO kp[0] 鼻尖、kp[5] 左肩、kp[6] 右肩
	out[b1+6+0*3+0], out[b1+6+0*3+1], out[b1+6+0*3+2] = 150, 110, 0.90
	out[b1+6+5*3+0], out[b1+6+5*3+1], out[b1+6+5*3+2] = 130, 140, 0.85
	out[b1+6+6*3+0], out[b1+6+6*3+1], out[b1+6+6*3+2] = 170, 140, 0.82
	// Row 2: 非 person 类别，忽略
	b2 := 2 * RowStride
	out[b2+0], out[b2+1], out[b2+2], out[b2+3] = 10, 50, 50, 150
	out[b2+4] = 0.99
	out[b2+5] = 1

	boxes := Decode(out, 3, lb, 640, 480, 0.45)
	if len(boxes) != 1 {
		t.Fatalf("got %d boxes, want 1", len(boxes))
	}
	b := boxes[0]
	if math.Abs(b.X-200) > 1e-2 || math.Abs(b.Y-100) > 1e-2 || math.Abs(b.W-200) > 1e-2 || math.Abs(b.H-300) > 1e-2 {
		t.Fatalf("box=%+v, want X=200 Y=100 W=200 H=300", b)
	}
	if len(b.Keypoints) != NumKeypoints {
		t.Fatalf("keypoints len=%d, want %d", len(b.Keypoints), NumKeypoints)
	}
	kp5 := b.Keypoints[5]
	if math.Abs(kp5.X-260) > 1e-2 || math.Abs(kp5.Y-200) > 1e-2 || math.Abs(kp5.Conf-0.85) > 1e-3 {
		t.Fatalf("kp5=%+v, want (260,200,0.85)", kp5)
	}
}

func TestDecodeRejectsFalsePositiveWithoutValidKeypoints(t *testing.T) {
	lb, ok := detect.ComputeLetterbox(640, 480, 320, 320, true)
	if !ok {
		t.Fatal("ComputeLetterbox failed")
	}
	out := make([]float32, 3*RowStride)
	// Row 0: 高分无骨架家具误检（0 个有效关键点）-> 过滤
	out[0], out[1], out[2], out[3], out[4], out[5] = 40, 60, 220, 260, 0.88, 0
	// Row 1: 仅 2 个有效关键点（< MinValidKeypoints=3）-> 过滤
	r1 := RowStride
	out[r1+0], out[r1+1], out[r1+2], out[r1+3], out[r1+4], out[r1+5] = 50, 70, 180, 240, 0.82, 0
	out[r1+6+5*3+0], out[r1+6+5*3+1], out[r1+6+5*3+2] = 90, 120, 0.70
	out[r1+6+6*3+0], out[r1+6+6*3+1], out[r1+6+6*3+2] = 130, 120, 0.68
	// Row 2: 正常真人（4 个有效关键点）-> 放行
	r2 := 2 * RowStride
	out[r2+0], out[r2+1], out[r2+2], out[r2+3], out[r2+4], out[r2+5] = 100, 80, 200, 250, 0.78, 0
	for _, k := range []int{0, 5, 6, 11} {
		out[r2+6+k*3+0], out[r2+6+k*3+1], out[r2+6+k*3+2] = 150, 120, 0.80
	}

	boxes := Decode(out, 3, lb, 640, 480, 0)
	if len(boxes) != 1 || math.Abs(boxes[0].Score-0.78) > 1e-3 {
		t.Fatalf("expected only valid 4-kp person to survive, got %+v", boxes)
	}
}
