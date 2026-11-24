package servo

import "testing"

// TestPulseToTickClamps 验证脉宽到 12 位 tick 的换算以及两端夹取：
// 越界（含负数）落到 0.5/2.5 ms 对应的 102/512，中位是 307。
func TestPulseToTickClamps(t *testing.T) {
	cases := []struct {
		pulseNs int32
		want    uint32
	}{
		{0, 102},          // 低于 MinPulseNs，按最小脉宽输出
		{-1_000_000, 102}, // 负脉宽同样夹到最小
		{MinPulseNs, 102}, // 0.5 ms
		{MidPulseNs, 307}, // 1.5 ms 中位
		{MaxPulseNs, 512}, // 2.5 ms
		{5_000_000, 512},  // 高于 MaxPulseNs，夹到最大
	}
	for _, c := range cases {
		if got := pulseToTick(c.pulseNs); got != c.want {
			t.Errorf("pulseToTick(%d) = %d, want %d", c.pulseNs, got, c.want)
		}
	}
}
