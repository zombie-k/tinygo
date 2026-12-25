package motor

import "testing"

func TestNormalizeAndDirection(t *testing.T) {
	cases := []struct {
		in       int16
		in1, in2 bool
		mag      int16
	}{
		{0, false, false, 0},
		{1, true, false, 1},
		{150, true, false, 100},
		{-1, false, true, 1},
		{-200, false, true, 100},
	}
	for _, tc := range cases {
		in1, in2, mag := Direction(tc.in)
		if in1 != tc.in1 || in2 != tc.in2 || mag != tc.mag {
			t.Fatalf("Direction(%d) = (%v,%v,%d), want (%v,%v,%d)",
				tc.in, in1, in2, mag, tc.in1, tc.in2, tc.mag)
		}
	}
}

func TestDuty(t *testing.T) {
	if got := Duty(50, 3600); got != 1800 {
		t.Fatalf("Duty(50, 3600) = %d, want 1800", got)
	}
	if got := Duty(-10, 3600); got != 0 {
		t.Fatalf("Duty(-10, 3600) = %d, want 0", got)
	}
	if got := Duty(120, 3600); got != 3600 {
		t.Fatalf("Duty(120, 3600) = %d, want 3600", got)
	}
	if got := Duty(50, 0); got != 0 {
		t.Fatalf("Duty(50, 0) = %d, want 0", got)
	}
}

func TestApplyCalib(t *testing.T) {
	c := Calib{InvertLeft: true, InvertRight: false, SwapLR: true, Deadzone: 5}
	l, r := ApplyCalib(40, -30, c)
	// Swap -> (-30, 40), InvertLeft -> (30, 40)
	if l != 30 || r != 40 {
		t.Fatalf("ApplyCalib = (%d,%d), want (30,40)", l, r)
	}
	l, r = ApplyCalib(4, -4, c)
	if l != 0 || r != 0 {
		t.Fatalf("Deadzone failed: (%d,%d)", l, r)
	}
}
