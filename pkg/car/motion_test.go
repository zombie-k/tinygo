package car

import "testing"

func TestClamp100(t *testing.T) {
	cases := []struct {
		in   int32
		want int16
	}{
		{-101, -100}, {-100, -100}, {-1, -1}, {0, 0}, {1, 1}, {100, 100}, {101, 100},
	}
	for _, tc := range cases {
		if got := Clamp100(tc.in); got != tc.want {
			t.Fatalf("Clamp100(%d) = %d, want %d", tc.in, got, tc.want)
		}
	}
}

func TestArcadeMix(t *testing.T) {
	cases := []struct {
		throttle, turn, left, right int16
	}{
		{0, 0, 0, 0},
		{100, 0, 100, 100},
		{100, 50, 100, 50},
		{-100, -50, -100, -50},
		{100, 100, 100, 0},
		{100, -100, 0, 100},
	}
	for _, tc := range cases {
		l, r := ArcadeMix(tc.throttle, tc.turn)
		if l != tc.left || r != tc.right {
			t.Fatalf("ArcadeMix(%d,%d) = (%d,%d), want (%d,%d)",
				tc.throttle, tc.turn, l, r, tc.left, tc.right)
		}
	}
}

func TestAckermannMix(t *testing.T) {
	cases := []struct {
		throttle, turn, left, right int16
	}{
		{0, 0, 0, 0},
		{100, 0, 100, 100},
		{100, 50, 100, 50},
		{100, -50, 50, 100},
		{-100, 50, -100, -50},
		{100, 100, 100, 0},
		{-100, -100, 0, -100},
	}
	for _, tc := range cases {
		l, r := AckermannMix(tc.throttle, tc.turn)
		if l != tc.left || r != tc.right {
			t.Fatalf("AckermannMix(%d,%d) = (%d,%d), want (%d,%d)",
				tc.throttle, tc.turn, l, r, tc.left, tc.right)
		}
	}
}

func TestWheelToArcade(t *testing.T) {
	cases := []struct {
		left, right, throttle, turn int16
	}{
		{100, 100, 100, 0},
		{100, 0, 50, 50},
		{0, 100, 50, -50},
		{-100, 100, 0, -100},
	}
	for _, tc := range cases {
		th, tu := WheelToArcade(tc.left, tc.right)
		if th != tc.throttle || tu != tc.turn {
			t.Fatalf("WheelToArcade(%d,%d) = (%d,%d), want (%d,%d)",
				tc.left, tc.right, th, tu, tc.throttle, tc.turn)
		}
	}
}

func TestNormalizeMotorSpeed(t *testing.T) {
	cases := []struct {
		in  int16
		dir int8
		mag int16
	}{
		{-101, -1, 100},
		{-1, -1, 1},
		{0, 0, 0},
		{1, 1, 1},
		{100, 1, 100},
		{101, 1, 100},
	}
	for _, tc := range cases {
		d, m := NormalizeMotorSpeed(tc.in)
		if d != tc.dir || m != tc.mag {
			t.Fatalf("NormalizeMotorSpeed(%d) = (%d,%d), want (%d,%d)",
				tc.in, d, m, tc.dir, tc.mag)
		}
	}
}

func TestServoPulse(t *testing.T) {
	cfg := ServoConfig{
		MinPulseNs:     1_166_666,
		MaxPulseNs:     1_833_333,
		PeriodUs:       20_000,
		TickResolution: 4096,
	}
	if got := ServoTurnPulse(-100, cfg); got != cfg.MinPulseNs {
		t.Fatalf("turn -100 = %d, want %d", got, cfg.MinPulseNs)
	}
	if got := ServoTurnPulse(100, cfg); got != cfg.MaxPulseNs {
		t.Fatalf("turn 100 = %d, want %d", got, cfg.MaxPulseNs)
	}
	if got := ServoAnglePulse(0, cfg); got != cfg.MinPulseNs {
		t.Fatalf("angle 0 = %d, want %d", got, cfg.MinPulseNs)
	}
	if got := ServoAnglePulse(180, cfg); got != cfg.MaxPulseNs {
		t.Fatalf("angle 180 = %d, want %d", got, cfg.MaxPulseNs)
	}
	if got := ServoAnglePulse(-5, cfg); got != cfg.MinPulseNs {
		t.Fatalf("angle -5 = %d, want %d", got, cfg.MinPulseNs)
	}
	if got := ServoAnglePulse(185, cfg); got != cfg.MaxPulseNs {
		t.Fatalf("angle 185 = %d, want %d", got, cfg.MaxPulseNs)
	}
}

func TestServoPulseReversed(t *testing.T) {
	// 舵机反向安装：对调 Min/Max 后数值上 Min > Max。
	cfg := ServoConfig{
		MinPulseNs:     1_833_333,
		MaxPulseNs:     1_166_666,
		PeriodUs:       20_000,
		TickResolution: 4096,
	}
	if got := ServoTurnPulse(-100, cfg); got != 1_833_333 {
		t.Fatalf("reversed turn -100 = %d, want 1833333", got)
	}
	if got := ServoTurnPulse(100, cfg); got != 1_166_666 {
		t.Fatalf("reversed turn 100 = %d, want 1166666", got)
	}
	if got := ServoTurnPulse(0, cfg); got != 1_500_000 {
		t.Fatalf("reversed turn 0 = %d, want 1500000", got)
	}
	if got := ServoAnglePulse(0, cfg); got != 1_833_333 {
		t.Fatalf("reversed angle 0 = %d, want 1833333", got)
	}
	if got := ServoAnglePulse(90, cfg); got != 1_500_000 {
		t.Fatalf("reversed angle 90 = %d, want 1500000", got)
	}
	if got := ServoAnglePulse(180, cfg); got != 1_166_666 {
		t.Fatalf("reversed angle 180 = %d, want 1166666", got)
	}
}

func TestPulseToTickReversed(t *testing.T) {
	cfg := ServoConfig{
		MinPulseNs:     1_833_333,
		MaxPulseNs:     1_166_666,
		PeriodUs:       20_000,
		TickResolution: 4096,
	}
	cases := []struct {
		pulse int
		tick  uint32
	}{
		{1_166_666, 238},
		{1_500_000, 307},
		{1_833_333, 375},
		{500_000, 238},   // 低于数值下限，夹到 1.166ms
		{2_500_000, 375}, // 高于数值上限，夹到 1.833ms
	}
	for _, tc := range cases {
		if got := PulseToTick(tc.pulse, cfg); got != tc.tick {
			t.Fatalf("reversed PulseToTick(%d) = %d, want %d", tc.pulse, got, tc.tick)
		}
	}
}

func TestPulseToTick(t *testing.T) {
	cfg := ServoConfig{
		MinPulseNs:     500_000,
		MaxPulseNs:     2_500_000,
		PeriodUs:       20_000,
		TickResolution: 4096,
	}
	cases := []struct {
		pulse int
		tick  uint32
	}{
		{500_000, 102},
		{1_500_000, 307},
		{2_500_000, 512},
		{2_600_000, 512},
	}
	for _, tc := range cases {
		if got := PulseToTick(tc.pulse, cfg); got != tc.tick {
			t.Fatalf("PulseToTick(%d) = %d, want %d", tc.pulse, got, tc.tick)
		}
	}
}
