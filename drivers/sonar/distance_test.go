package sonar

import "testing"

func TestPulseNanosToMM(t *testing.T) {
	cases := []struct {
		ns   int64
		want int32
	}{
		{0, 0},
		{-1, 0},
		{1_000_000, 171},   // 1ms 往返 → 171.5mm
		{2_000_000, 343},   // 2ms → 343mm
		{23_000_000, 3944}, // 约 4m
	}
	for _, tc := range cases {
		if got := PulseNanosToMM(tc.ns); got != tc.want {
			t.Fatalf("PulseNanosToMM(%d) = %d, want %d", tc.ns, got, tc.want)
		}
	}
}

func TestMedian3(t *testing.T) {
	cases := []struct {
		a, b, c, want int32
	}{
		{1, 2, 3, 2},
		{3, 1, 2, 2},
		{100, 100, 999, 100},
		{5, 5, 5, 5},
	}
	for _, tc := range cases {
		if got := Median3(tc.a, tc.b, tc.c); got != tc.want {
			t.Fatalf("Median3(%d,%d,%d) = %d, want %d", tc.a, tc.b, tc.c, got, tc.want)
		}
	}
}

func TestValidMM(t *testing.T) {
	if ValidMM(0) || ValidMM(-1) || ValidMM(4001) {
		t.Fatal("out-of-range distance accepted")
	}
	if !ValidMM(1) || !ValidMM(10) || !ValidMM(1000) || !ValidMM(4000) {
		t.Fatal("valid distance rejected")
	}
}
