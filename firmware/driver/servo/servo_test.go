package servo

import "testing"

// TestPulseToTickClamps 验证脉宽（µs）到 12 位 tick 的换算以及两端夹取：
// 越界落到 500/2500 µs 对应的 102/512，中位是 307。
func TestPulseToTickClamps(t *testing.T) {
	if got := ClampPulseUs(-1000); got != MIN_PULSE_US {
		t.Fatalf("ClampPulseUs(-1000) = %d, want %d", got, MIN_PULSE_US)
	}
	cases := []struct {
		pulseUs uint16
		want    uint32
	}{
		{0, 102},            // 低于 MIN_PULSE_US，按最小脉宽输出
		{MIN_PULSE_US, 102}, // 500 µs
		{MID_PULSE_US, 307}, // 1500 µs 中位
		{MAX_PULSE_US, 512}, // 2500 µs
		{5000, 512},         // 高于 MAX_PULSE_US，夹到最大
	}
	for _, c := range cases {
		if got := pulseToTick(c.pulseUs); got != c.want {
			t.Errorf("pulseToTick(%d) = %d, want %d", c.pulseUs, got, c.want)
		}
	}
}

func TestAnglePulseRoundTripAndClamp(t *testing.T) {
	for deg := 0; deg <= 180; deg++ {
		us := AngleToPulseUs(deg)
		if got := PulseUsToAngle(us); int(got) != deg {
			t.Fatalf("PulseUsToAngle(AngleToPulseUs(%d)) = %d", deg, got)
		}
		if sum := us + AngleToPulseUs(180-deg); sum != MIN_PULSE_US+MAX_PULSE_US {
			t.Fatalf("mirror identity broken at %d°: %d + %d = %d, want 3000", deg, us, AngleToPulseUs(180-deg), sum)
		}
	}
	if AngleToPulseUs(0) != 500 || AngleToPulseUs(45) != 1000 || AngleToPulseUs(90) != 1500 ||
		AngleToPulseUs(135) != 2000 || AngleToPulseUs(180) != 2500 {
		t.Fatalf("key angle landmarks mismatch")
	}
	if AngleToPulseUs(-10) != MIN_PULSE_US || AngleToPulseUs(200) != MAX_PULSE_US {
		t.Fatalf("AngleToPulseUs clamp failed")
	}
	if PulseUsToAngle(0) != 0 || PulseUsToAngle(5000) != 180 || PulseUsToAngle(1499) != 90 {
		t.Fatalf("PulseUsToAngle clamp/round failed")
	}
}

func TestTrimLinearShiftAndClamp(t *testing.T) {
	const trimUs int32 = 50
	if got := ClampPulseUs(int32(AngleToPulseUs(90)) + trimUs); got != 1550 {
		t.Fatalf("90 deg + 50us = %d, want 1550", got)
	}
	if got := ClampPulseUs(int32(AngleToPulseUs(45)) + trimUs); got != 1050 {
		t.Fatalf("45 deg + 50us = %d, want 1050", got)
	}
	if got := ClampPulseUs(int32(AngleToPulseUs(135)) + trimUs); got != 2050 {
		t.Fatalf("135 deg + 50us = %d, want 2050", got)
	}
	if got := ClampPulseUs(int32(AngleToPulseUs(180)) + trimUs); got != MAX_PULSE_US {
		t.Fatalf("180 deg + 50us should clamp to MAX_PULSE_US, got %d", got)
	}
	if got := PulseUsToAngle(ClampPulseUs(1550 - trimUs)); got != 90 {
		t.Fatalf("1550us -> %d, want 90", got)
	}
	if got := PulseUsToAngle(ClampPulseUs(int32(MIN_PULSE_US) - trimUs)); got != 0 {
		t.Fatalf("500us - 50us -> %d, want 0", got)
	}
	for deg := 0; deg <= 175; deg++ {
		pulse := ClampPulseUs(int32(AngleToPulseUs(deg)) + trimUs)
		if got := int(PulseUsToAngle(ClampPulseUs(int32(pulse) - trimUs))); got != deg {
			t.Fatalf("roundtrip(%d) = %d", deg, got)
		}
	}
}
