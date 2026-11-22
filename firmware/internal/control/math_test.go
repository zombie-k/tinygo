package control

import "testing"

func TestArcadeMixNormalizes(t *testing.T) {
	l, r := ArcadeMix(100, 100)
	if l != 100 || r != 0 {
		t.Fatalf("got %d,%d", l, r)
	}
	l, r = ArcadeMix(50, 100)
	if l != 100 || r != -33 {
		t.Fatalf("got %d,%d", l, r)
	}
}

func TestAckermannMix(t *testing.T) {
	if l, r := AckermannMix(100, 50); l != 100 || r != 50 {
		t.Fatalf("got %d,%d", l, r)
	}
	if l, r := AckermannMix(-100, 50); l != -100 || r != -50 {
		t.Fatalf("got %d,%d", l, r)
	}
	if l, r := AckermannMix(100, -100); l != 0 || r != 100 {
		t.Fatalf("got %d,%d", l, r)
	}
}

func TestTurnPulseNs(t *testing.T) {
	cfg := ServoConfig{MinPulseNs: 1_166_666, MidPulseNs: 1_500_000, MaxPulseNs: 1_833_333, TrimNs: 50_000}
	if got := TurnPulseNs(-100, cfg); got != 1_166_666 {
		t.Fatalf("min %d", got)
	}
	if got := TurnPulseNs(100, cfg); got != 1_833_333 {
		t.Fatalf("max %d", got)
	}
	if got := TurnPulseNs(0, cfg); got != 1_550_000 {
		t.Fatalf("center %d", got)
	}
}

func TestClamp100(t *testing.T) {
	if got := Clamp100(-101); got != -100 {
		t.Fatalf("low got %d", got)
	}
	if got := Clamp100(101); got != 100 {
		t.Fatalf("high got %d", got)
	}
	if got := Clamp100(42); got != 42 {
		t.Fatalf("pass-through got %d", got)
	}
}

func TestTankMix(t *testing.T) {
	if l, r := TankMix(50, true); l != -50 || r != 50 {
		t.Fatalf("left got %d,%d", l, r)
	}
	if l, r := TankMix(50, false); l != 50 || r != -50 {
		t.Fatalf("right got %d,%d", l, r)
	}
}

func TestMixesSaturate(t *testing.T) {
	if l, r := ArcadeMix(200, 0); l != 100 || r != 100 {
		t.Fatalf("arcade input clamp got %d,%d", l, r)
	}
	if l, r := AckermannMix(-200, 50); l != -100 || r != -50 {
		t.Fatalf("ackermann input clamp got %d,%d", l, r)
	}
}
