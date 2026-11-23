package control

import "testing"

// speedTestConfig 返回小量程、易推算的速度环参数（MaxPulses=100，便于把
// setpoint 直接看成百分比），关闭积分与微分，先锁定纯比例/前馈行为。
func speedTestConfig() SpeedConfig {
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

// TestSpeedOpenLoopAndDeadzone 验证关闭闭环时目标直通为 PWM，小幅非零目标
// 被死区抬到 MinPWM，零目标保持 0。
func TestSpeedOpenLoopAndDeadzone(t *testing.T) {
	cfg := speedTestConfig()
	cfg.Enabled = false
	s := NewSpeedState(cfg)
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

// TestSpeedSlewLimit 验证每次 Update 的 PWM 变化被限制在 SlewLimit 内：
// 目标 50、斜率为 20 时依次输出 20、40，而不是一步跳到 50。
func TestSpeedSlewLimit(t *testing.T) {
	cfg := speedTestConfig()
	cfg.SlewLimit = 20
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	if l, r := s.Update(0, 0); l != 20 || r != 20 {
		t.Fatalf("first slew: got (%d,%d), want (20,20)", l, r)
	}
	if l, r := s.Update(0, 0); l != 40 || r != 40 {
		t.Fatalf("second slew: got (%d,%d), want (40,40)", l, r)
	}
}

// TestSpeedPIDConverges 钉住“前馈 + 增量 P”的数学：无反馈时首拍修正 +50，
// 输出饱和到 100；误差首次归零的那一拍会产生反向增量（输出跌落），下一拍
// 误差历史归零后回到前馈目标 50。
func TestSpeedPIDConverges(t *testing.T) {
	cfg := speedTestConfig()
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	if l, _ := s.Update(0, 0); l != 100 {
		t.Fatalf("no feedback: got %d, want 100", l)
	}
	// 第一次读到 setpoint：Δu = Kp·(0-50) = -50 → 输出 0。
	if l, _ := s.Update(50, 50); l != 0 {
		t.Fatalf("error step: got %d, want 0", l)
	}
	// 误差历史归零：Δu=0 → 回到前馈 50。
	if l, _ := s.Update(50, 50); l != 50 {
		t.Fatalf("at setpoint: got %d, want 50", l)
	}
}

// TestSpeedDirectionSign 验证编码器符号修正：物理反转的脉冲乘 -1 后，
// Speeds 报告为正向前进。这里同时检查左右轮独立符号。
func TestSpeedDirectionSign(t *testing.T) {
	cfg := speedTestConfig()
	cfg.EncoderSignL = -1
	cfg.EncoderSignR = 1
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	s.Update(-50, 50)
	l, r := s.Speeds()
	if l != 50 || r != 50 {
		t.Fatalf("corrected speeds: got (%d,%d), want (50,50)", l, r)
	}
}

// TestSpeedStallLockAndReset 验证持续有 PWM 但无脉冲超过 StallCycles 后锁存、
// 输出清零；目标清零解除锁存，重新给目标后不再误锁。
func TestSpeedStallLockAndReset(t *testing.T) {
	cfg := speedTestConfig()
	cfg.StallPWM = 10
	cfg.StallCycles = 3
	s := NewSpeedState(cfg)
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

// TestSpeedSetPIDAndMaxPulses 验证 setpoint 随 MaxPulses 缩放：Kp=500、
// MaxPulses=100 时首拍修正 +25（输出 75）；MaxPulses=200 时 setpoint 翻倍，
// 修正饱和到 100。
func TestSpeedSetPIDAndMaxPulses(t *testing.T) {
	cfg := speedTestConfig()
	cfg.Kp = 500
	s := NewSpeedState(cfg)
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

// TestSpeedDisableClearsLock 验证关闭闭环会清除堵转锁存和输出，并立即退回
// 开环输出（目标 50 直通为 PWM 50）。
func TestSpeedDisableClearsLock(t *testing.T) {
	cfg := speedTestConfig()
	cfg.StallPWM = 10
	cfg.StallCycles = 1
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	s.Update(0, 0)
	s.Update(0, 0)
	if !s.Locked() {
		t.Fatal("expected lock")
	}
	s.SetEnabled(false)
	if l, r := s.PWM(); s.Locked() || l != 0 || r != 0 {
		t.Fatalf("disable should clear lock/output, locked=%v PWM=(%d,%d)", s.Locked(), l, r)
	}
	if l, _ := s.Update(0, 0); l != 50 {
		t.Fatalf("open loop after disable: got %d, want 50", l)
	}
}

// TestSpeedTargetReversalResetsHistory 验证目标换向时清空误差历史与堵转计数：
// 正向 50 积累误差后直接给反向 -50，输出应基于新的误差历史，而不是带着
// 正向历史产生反向冲击。
func TestSpeedTargetReversalResetsHistory(t *testing.T) {
	cfg := speedTestConfig()
	cfg.SlewLimit = 100
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	s.Update(0, 0)
	s.SetTarget(-50, -50)
	// 第一拍：误差历史已清零，但斜率限制仍从上一拍 +100 最多下降 100，
	// 因此先到 0；这正是斜率限制要防止的换向冲击。
	if l, _ := s.Update(0, 0); l != 0 {
		t.Fatalf("reverse slew: got %d, want 0", l)
	}
	// 第二拍：误差不再变化，P 项修正为 0，稳定在前馈 -50；关键是方向
	// 已经反转为负，而不是带着正向历史继续给正输出。
	if l, _ := s.Update(0, 0); l != -50 {
		t.Fatalf("reverse steady: got %d, want -50", l)
	}
}

// TestSpeedNoOverflowWithLargeGains 验证大增益/大量程下 PID 用 int64 计算后
// 仍被 Clamp100 收紧，不会因 int32 溢出产生反向异常输出。
func TestSpeedNoOverflowWithLargeGains(t *testing.T) {
	cfg := speedTestConfig()
	cfg.MaxPulsesL, cfg.MaxPulsesR = 60000, 60000
	cfg.Kp, cfg.Ki, cfg.Kd = 10000, 10000, 10000
	s := NewSpeedState(cfg)
	s.SetTarget(100, 100)
	for _, raw := range []int32{0, 60000, 0, 60000} {
		l, r := s.Update(raw, raw)
		if l < -100 || l > 100 || r < -100 || r > 100 {
			t.Fatalf("output out of range: (%d,%d)", l, r)
		}
	}
}
