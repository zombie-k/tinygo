package line

import "testing"

func TestFormatLevelsAndPackMask(t *testing.T) {
	raw := [5]bool{true, false, true, false, true}
	if got := FormatLevels(raw); got != " 1 0 1 0 1" {
		t.Fatalf("FormatLevels = %q, want %q", got, " 1 0 1 0 1")
	}
	active := [5]bool{true, false, true, true, false}
	if got := PackMask(active); got != 0b01101 {
		t.Fatalf("PackMask = %05b, want 01101", got)
	}
}
