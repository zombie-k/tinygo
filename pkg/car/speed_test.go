package car

import "testing"

func testSpeedConfig() SpeedConfig {
	return SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      100,
		MaxPulsesR:      100,
		EncoderSignL:    1,
		EncoderSignR:    1,
		MinPWM:          5,
		Kp:              1000,
		Ki:              0,
		Kd:              0,
		SlewLimit:       100,
		StallPWM:        10,
		StallCycles:     3,
		ControlPeriodMs: 50,
	}
}

func TestSpeedOpenLoopAndDeadzone(t *testing.T) {
	cfg := testSpeedConfig()
	cfg.Enabled = false
	s := NewSpeedController(cfg)
	s.SetTarget(50, 50)
	if l, r := s.Update(0, 0); l != 50 || r != 50 {
		t.Fatalf("open loop 50: got (%d,%d), want (50,50)", l, r)
	}
	s.SetTarget(1, 1)
	if l, r := s.Update(0, 0); l != cfg.MinPWM || r != cfg.MinPWM {
		t.Fatalf("deadzone: got (%d,%d), want (%d,%d)", l, r, cfg.MinPWM, cfg.MinPWM)
	}
	s.SetTarget(0, 0)
	if l, r := s.Update(0, 0); l != 0 || r != 0 {
		t.Fatalf("zero target: got (%d,%d)", l, r)
	}
}

func TestSpeedTargetMappingAndSlew(t *testing.T) {
	cfg := testSpeedConfig()
	cfg.Kp = 1000
	cfg.Ki = 0
	cfg.Kd = 0
	cfg.SlewLimit = 20
	s := NewSpeedController(cfg)
	s.SetTarget(50, 50)
	if l, r := s.Update(0, 0); l != 20 || r != 20 {
		t.Fatalf("first slew: got (%d,%d), want (20,20)", l, r)
	}
	if l, r := s.Update(0, 0); l != 40 || r != 40 {
		t.Fatalf("second slew: got (%d,%d), want (40,40)", l, r)
	}
}

func TestSpeedPIDConverges(t *testing.T) {
	cfg := testSpeedConfig()
	cfg.Kp = 1000
	cfg.Ki = 0
	cfg.Kd = 0
	cfg.SlewLimit = 100
	s := NewSpeedController(cfg)
	s.SetTarget(50, 50)
	if l, _ := s.Update(0, 0); l != 100 {
		t.Fatalf("no feedback: got %d, want 100", l)
	}
	// 增量式 PID 在误差首次归零的周期会产生一次反向增量，
	// 下一个周期误差历史归零后应回到前馈目标。
	s.Update(50, 50)
	if l, _ := s.Update(50, 50); l != 50 {
		t.Fatalf("at setpoint: got %d, want 50", l)
	}
}

func TestSpeedDirectionSign(t *testing.T) {
	cfg := testSpeedConfig()
	cfg.EncoderSignL = -1
	cfg.EncoderSignR = -1
	s := NewSpeedController(cfg)
	s.SetTarget(50, 50)
	s.Update(-50, -50)
	l, r := s.Speeds()
	if l != 50 || r != 50 {
		t.Fatalf("corrected speeds: got (%d,%d), want (50,50)", l, r)
	}
}

func TestSpeedStallLockAndReset(t *testing.T) {
	cfg := testSpeedConfig()
	cfg.Kp = 1000
	cfg.Ki = 0
	cfg.Kd = 0
	cfg.StallPWM = 10
	cfg.StallCycles = 3
	s := NewSpeedController(cfg)
	s.SetTarget(50, 50)
	for i := 0; i < 6; i++ {
		s.Update(0, 0)
	}
	if !s.Locked() {
		t.Fatal("stall did not lock")
	}
	if l, r := s.PWM(); l != 0 || r != 0 {
		t.Fatalf("locked output: got (%d,%d), want (0,0)", l, r)
	}
	s.SetTarget(0, 0)
	if s.Locked() {
		t.Fatal("zero target did not clear lock")
	}
	s.SetTarget(50, 50)
	s.Update(50, 50)
	if s.Locked() {
		t.Fatal("relock after reset")
	}
}

func TestSpeedSetPIDAndMaxPulses(t *testing.T) {
	cfg := testSpeedConfig()
	cfg.Kp = 500
	cfg.Ki = 0
	cfg.Kd = 0
	cfg.SlewLimit = 100
	s := NewSpeedController(cfg)
	s.SetTarget(50, 50)
	if l, _ := s.Update(0, 0); l != 75 {
		t.Fatalf("max pulses 100: got %d, want 75", l)
	}
	s.SetTarget(0, 0)
	s.SetMaxPulses(200, 200)
	s.SetTarget(50, 50)
	if l, _ := s.Update(0, 0); l != 100 {
		t.Fatalf("max pulses 200: got %d, want 100", l)
	}
}

func TestSpeedDisableClearsLock(t *testing.T) {
	cfg := testSpeedConfig()
	cfg.Kp = 1000
	cfg.StallPWM = 10
	cfg.StallCycles = 1
	s := NewSpeedController(cfg)
	s.SetTarget(50, 50)
	s.Update(0, 0)
	s.Update(0, 0)
	if !s.Locked() {
		t.Fatal("expected lock")
	}
	s.SetEnabled(false)
	if s.Locked() {
		t.Fatal("disable should clear lock")
	}
	if l, _ := s.Update(0, 0); l != 50 {
		t.Fatalf("open loop after disable: got %d, want 50", l)
	}
}
