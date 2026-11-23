package motor

import "testing"

func TestNormalize(t *testing.T) {
	cases := []struct {
		in  int16
		dir int8
		mag int16
	}{
		{-101, -1, 100},
		{-100, -1, 100},
		{-1, -1, 1},
		{0, 0, 0},
		{1, 1, 1},
		{100, 1, 100},
		{101, 1, 100},
	}
	for _, tc := range cases {
		got := Normalize(tc.in)
		if got.Dir != tc.dir || got.Magnitude != tc.mag {
			t.Fatalf("Normalize(%d) = {%d,%d}, want {%d,%d}",
				tc.in, got.Dir, got.Magnitude, tc.dir, tc.mag)
		}
	}
}

func TestDuty(t *testing.T) {
	cases := []struct {
		mag  int16
		top  uint32
		want uint32
	}{
		{0, 1000, 0},
		{1, 1000, 10},
		{50, 1000, 500},
		{100, 1000, 1000},
		{150, 1000, 1000},
		{50, 0, 0},
	}
	for _, tc := range cases {
		if got := Duty(tc.mag, tc.top); got != tc.want {
			t.Fatalf("Duty(%d,%d) = %d, want %d", tc.mag, tc.top, got, tc.want)
		}
	}
}
