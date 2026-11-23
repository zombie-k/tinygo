package tracking

import "testing"

func TestCompute(t *testing.T) {
	cases := []struct {
		name   string
		pins   [5]bool
		err    int32
		mask   uint16
		active int
	}{
		{"all_white", [5]bool{}, 0, 0, 0},
		{"leftmost", [5]bool{true}, 200, 0x01, 1},
		{"rightmost", [5]bool{false, false, false, false, true}, -200, 0x10, 1},
		{"center", [5]bool{false, false, true}, 0, 0x04, 1},
		{"left_two", [5]bool{true, true}, 150, 0x03, 2},
		{"right_two", [5]bool{false, false, false, true, true}, -150, 0x18, 2},
		{"all", [5]bool{true, true, true, true, true}, 0, 0x1F, 5},
	}
	for _, tc := range cases {
		got := Compute(tc.pins)
		if got.Error != tc.err || got.Mask != tc.mask || got.Active != tc.active {
			t.Fatalf("%s: got %+v, want err=%d mask=0x%02X active=%d",
				tc.name, got, tc.err, tc.mask, tc.active)
		}
	}
}

func TestPinState(t *testing.T) {
	if got := PinState([5]bool{true, false, false, true, false}); got != " 1 0 0 1 0" {
		t.Fatalf("PinState = %q", got)
	}
}
