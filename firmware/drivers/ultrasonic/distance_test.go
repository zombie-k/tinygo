package ultrasonic

import "testing"

func TestDistanceFromPulseNs(t *testing.T) {
	// 约 1 m 往返：2m / 343m/s ≈ 5.83 ms → ~5830904 ns → ~1000 mm
	got := DistanceFromPulseNs(5_830_904)
	if got < 990 || got > 1010 {
		t.Fatalf("1m ≈ got %d mm", got)
	}
	if DistanceFromPulseNs(0) != 0 {
		t.Fatal("zero")
	}
}
