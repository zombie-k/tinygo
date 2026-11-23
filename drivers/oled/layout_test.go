package oled

import "testing"

func TestLineY(t *testing.T) {
	cases := []struct {
		row  int
		want int16
	}{
		{-1, 7},
		{0, 7},
		{1, 15},
		{7, 63},
		{8, 63},
	}
	for _, tc := range cases {
		if got := LineY(tc.row); got != tc.want {
			t.Fatalf("LineY(%d) = %d, want %d", tc.row, got, tc.want)
		}
	}
}

func TestFit(t *testing.T) {
	if got := Fit("abcdef", 3); got != "abc" {
		t.Fatalf("Fit = %q, want abc", got)
	}
	if got := Fit("abc", 10); got != "abc" {
		t.Fatalf("Fit short = %q", got)
	}
	if got := Fit("abc", 0); got != "" {
		t.Fatalf("Fit zero = %q", got)
	}
}
