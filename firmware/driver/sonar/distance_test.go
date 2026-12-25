package sonar

import "testing"

func TestDistanceConversions32Bit(t *testing.T) {
	// 1000 µs -> 171 mm；2041 µs -> 350 mm；30000 µs -> 5145 mm
	casesUs := []struct {
		us   uint32
		want int32
	}{
		{0, 0},
		{583, 99},
		{1000, 171},
		{2041, 350},
		{30000, 5145},
	}
	for _, tc := range casesUs {
		if got := DistanceFromPulseUs(tc.us); got != tc.want {
			t.Fatalf("DistanceFromPulseUs(%d) = %d, want %d", tc.us, got, tc.want)
		}
		gotNs := DistanceFromPulseNs(tc.us * 1000)
		diff := gotNs - tc.want
		if diff < -1 || diff > 1 {
			t.Fatalf("DistanceFromPulseNs(%d) = %d, want %d (±1)", tc.us*1000, gotNs, tc.want)
		}
	}
	// 大值不溢出
	if got := DistanceFromPulseUs(12_000_000); got <= 0 {
		t.Fatalf("overflow on large us: %d", got)
	}
	if got := DistanceFromPulseNs(2_000_000_000); got <= 0 {
		t.Fatalf("overflow on large ns: %d", got)
	}
}
