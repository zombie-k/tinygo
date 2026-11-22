package servo

import "testing"

func TestPulseToTickClamps(t *testing.T) {
	cases := []struct {
		pulseNs int32
		want    uint32
	}{
		{0, 102},          // below MinPulseNs sleeps at the minimum
		{-1_000_000, 102}, // negative pulses too
		{MinPulseNs, 102}, // 0.5 ms
		{MidPulseNs, 307}, // 1.5 ms centre
		{MaxPulseNs, 512}, // 2.5 ms
		{5_000_000, 512},  // above MaxPulseNs
	}
	for _, c := range cases {
		if got := pulseToTick(c.pulseNs); got != c.want {
			t.Errorf("pulseToTick(%d) = %d, want %d", c.pulseNs, got, c.want)
		}
	}
}
