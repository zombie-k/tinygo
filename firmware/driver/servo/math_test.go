package servo

import "testing"

func TestAngleToPulseUsSymmetryAndRoundTrip(t *testing.T) {
	for deg := int16(0); deg <= 180; deg++ {
		lo := AngleToPulseUs(deg)
		hi := AngleToPulseUs(180 - deg)
		if lo+hi != MIN_PULSE_US+MAX_PULSE_US {
			t.Fatalf("symmetry broken at deg=%d: %d + %d != 3000", deg, lo, hi)
		}
		if back := PulseUsToAngle(lo); back != deg {
			t.Fatalf("roundtrip broken at deg=%d: us=%d -> back=%d", deg, lo, back)
		}
	}
	// AkeMan 云台 Pitch 水平中位 75° 精确检查
	if got := AngleToPulseUs(75); got != 1333 {
		t.Fatalf("AngleToPulseUs(75) = %d, want 1333", got)
	}
}

func TestAnglePulseUsTrimClampThenInvert(t *testing.T) {
	cfg := Config{
		MinPulseUs: 611,  // 10°
		MidPulseUs: 1500, // 90°
		MaxPulseUs: 2389, // 170°
		TrimUs:     50,
		Invert:     true,
	}
	// 180° + Trim(50) = 2550 -> 夹紧至 2389 -> Invert 镜像 3000-2389 = 611（护线不越界）
	if got := AnglePulseUs(180, cfg); got != 611 {
		t.Fatalf("AnglePulseUs(180, invert) = %d, want 611", got)
	}
	// 0° + Trim(50) = 550 -> 夹紧至 611 -> Invert 镜像 3000-611 = 2389
	if got := AnglePulseUs(0, cfg); got != 2389 {
		t.Fatalf("AnglePulseUs(0, invert) = %d, want 2389", got)
	}
	// 90° + Trim(50) = 1550 -> Invert -> 1450；逆映射应还原 90°
	mid := AnglePulseUs(90, cfg)
	if mid != 1450 {
		t.Fatalf("AnglePulseUs(90, trim+50, invert) = %d, want 1450", mid)
	}
	if back := PulseToLogicalAngle(mid, cfg); back != 90 {
		t.Fatalf("PulseToLogicalAngle(%d) = %d, want 90", mid, back)
	}
}

func TestTurnPulseUsAsymmetricInvertProtection(t *testing.T) {
	// 非对称拉杆：左端 1100，中位 1500，右端 1800，Trim +50 -> center=1550
	cfg := Config{
		MinPulseUs: 1100,
		MidPulseUs: 1500,
		MaxPulseUs: 1800,
		TrimUs:     50,
		Invert:     true,
	}
	// Invert 先对输入取反：turn=+100 -> -100 -> 物理左端点 1100（绝不镜像成 1900 顶死右端 1800！）
	if got := TurnPulseUs(100, cfg); got != 1100 {
		t.Fatalf("TurnPulseUs(+100, invert) = %d, want 1100", got)
	}
	if got := TurnPulseUs(-100, cfg); got != 1800 {
		t.Fatalf("TurnPulseUs(-100, invert) = %d, want 1800", got)
	}
	if got := TurnPulseUs(0, cfg); got != 1550 {
		t.Fatalf("TurnPulseUs(0, invert) = %d, want 1550", got)
	}
	// 逆映射验证：1100 -> 180°（满右逻辑），1550 -> 90°（回中），1800 -> 0°（满左逻辑）
	if deg := PulseToSteerAngle(1100, cfg); deg != 180 {
		t.Fatalf("PulseToSteerAngle(1100, invert) = %d, want 180", deg)
	}
	if deg := PulseToSteerAngle(1550, cfg); deg != 90 {
		t.Fatalf("PulseToSteerAngle(1550, invert) = %d, want 90", deg)
	}
	if deg := PulseToSteerAngle(1800, cfg); deg != 0 {
		t.Fatalf("PulseToSteerAngle(1800, invert) = %d, want 0", deg)
	}
}

func TestPulseToTick(t *testing.T) {
	if got := PulseToTick(500); got != 102 {
		t.Fatalf("PulseToTick(500) = %d, want 102", got)
	}
	if got := PulseToTick(1500); got != 307 {
		t.Fatalf("PulseToTick(1500) = %d, want 307", got)
	}
	if got := PulseToTick(2500); got != 512 {
		t.Fatalf("PulseToTick(2500) = %d, want 512", got)
	}
	if got := PulseToTick(100); got != 102 {
		t.Fatalf("PulseToTick(100 clamped) = %d, want 102", got)
	}
}
