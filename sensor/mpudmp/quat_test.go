package mpudmp

import "testing"

func TestYawIdentity(t *testing.T) {
	if YawCentiDegFromQuat(16384, 0, 0, 0) != 0 {
		t.Fatal("identity yaw")
	}
}

func TestYawApprox90(t *testing.T) {
	// ≈ 90° about Z: (0.707,0,0,0.707) → Q30 ≈ 11585
	y := YawCentiDegFromQuat(11585, 0, 0, 11585)
	if y < 0 {
		y = -y
	}
	if y < 8000 || y > 10000 {
		t.Fatalf("yaw90 |got|=%d", y)
	}
}

func TestPitchRollIdentity(t *testing.T) {
	p, r := PitchRollCentiDegFromQuat(16384, 0, 0, 0)
	if abs(p) > 200 || abs(r) > 200 {
		t.Fatalf("p=%d r=%d", p, r)
	}
}

func abs(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}
