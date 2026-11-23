package imu

import "testing"

func TestYawIntegrator(t *testing.T) {
	// 1°/s = 1,000,000 µ°/s；1000ms → 1° = 100 centideg。
	y := NewYawIntegrator(YawConfig{DeadzoneMicro: 0, MaxDtMs: 2000, Sign: 1})
	if got := y.Update(1_000_000, 1000); got != 100 {
		t.Fatalf("1°/s 1s = %d, want 100", got)
	}
	y = NewYawIntegrator(YawConfig{DeadzoneMicro: 0, MaxDtMs: 2000, Sign: -1})
	if got := y.Update(1_000_000, 1000); got != -100 {
		t.Fatalf("inverted = %d, want -100", got)
	}
}

func TestYawDeadzone(t *testing.T) {
	y := NewYawIntegrator(YawConfig{DeadzoneMicro: 1_500_000, MaxDtMs: 2000, Sign: 1})
	if got := y.Update(1_000_000, 1000); got != 0 {
		t.Fatalf("within deadzone = %d, want 0", got)
	}
}

func TestYawDtCap(t *testing.T) {
	y := NewYawIntegrator(YawConfig{DeadzoneMicro: 0, MaxDtMs: 2000, Sign: 1})
	// 10s 被截断为 2s：2°/s × 2s = 4° = 400 centideg。
	if got := y.Update(2_000_000, 10_000); got != 400 {
		t.Fatalf("dt cap = %d, want 400", got)
	}
}

func TestYawReset(t *testing.T) {
	y := NewYawIntegrator(YawConfig{DeadzoneMicro: 0, MaxDtMs: 2000, Sign: 1})
	y.Update(1_000_000, 1000)
	y.Reset()
	if got := y.YawCentiDeg(); got != 0 {
		t.Fatalf("after reset = %d, want 0", got)
	}
}
