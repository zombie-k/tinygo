package control

import "testing"

func TestPIDComputeError(t *testing.T) {
	p := NewPID(300, 0, 0, 100000)
	if got := p.ComputeError(200); got != 60000 {
		t.Fatalf("got %d", got)
	}
	p.Reset()
	if got := p.ComputeError(-200); got != -60000 {
		t.Fatalf("got %d", got)
	}
}

func TestPIDIntegralClamp(t *testing.T) {
	p := NewPID(0, 1, 0, 1000)
	for i := 0; i < 10; i++ {
		p.ComputeError(1000)
	}
	if got := p.ComputeError(0); got != 1000 {
		t.Fatalf("clamp got %d", got)
	}
}

func TestPIDDerivative(t *testing.T) {
	p := NewPID(300, 0, 800, 100000)
	if got := p.ComputeError(10); got != 11000 {
		t.Fatalf("first got %d", got)
	}
	if got := p.ComputeError(10); got != 3000 {
		t.Fatalf("steady got %d", got)
	}
}

func TestSetPIDResets(t *testing.T) {
	p := NewPID(300, 0, 800, 100000)
	p.ComputeError(100)
	SetPID(&p, 10, 20, 30)
	if got := p.ComputeError(1); got != 60 {
		t.Fatalf("got %d", got)
	}
}

func TestNewState(t *testing.T) {
	cfg := Config{
		DefaultMode:        ModeTracker,
		TrackerKp:          300,
		TrackerKi:          0,
		TrackerKd:          800,
		TrackerMaxIntegral: 100000,
	}
	st := NewState(cfg)
	if st.Mode != ModeTracker {
		t.Fatalf("mode %d", st.Mode)
	}
	if st.Level != 0 {
		t.Fatalf("level %d", st.Level)
	}
	if st.Armed || st.Failsafe || st.Reason != FailsafeNone {
		t.Fatalf("safety %+v", st.Safety)
	}
	if !st.TelemetryEnabled {
		t.Fatal("telemetry disabled")
	}
	if st.Avoid.Phase != AvoidIdle {
		t.Fatalf("avoid phase %d", st.Avoid.Phase)
	}
	if st.PID.Kp != 300 || st.PID.Ki != 0 || st.PID.Kd != 800 || st.PID.maxIntegral != 100000 {
		t.Fatalf("pid %+v", st.PID)
	}
}
