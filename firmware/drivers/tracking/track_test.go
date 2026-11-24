package tracking

import "testing"

func TestFormatLevels(t *testing.T) {
	got := FormatLevels([5]bool{true, false, true, false, true})
	if got != " 1 0 1 0 1" {
		t.Fatalf("%q", got)
	}
}
