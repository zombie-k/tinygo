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
	// Row 1: 合法 person，输入框 [100, 90, 200, 240] -> 原图 [200, 100, 400, 400] (W=200, H=300)
	b1 := RowStride
	out[b1+0], out[b1+1], out[b1+2], out[b1+3] = 100, 90, 200, 240
	out[b1+4] = 0.92
	out[b1+5] = 0
	// COCO kp[5] 左肩：输入 (130, 140) -> 原图 (260, 200), conf=0.85
	out[b1+6+5*3+0] = 130
	out[b1+6+5*3+1] = 140
	out[b1+6+5*3+2] = 0.85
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
