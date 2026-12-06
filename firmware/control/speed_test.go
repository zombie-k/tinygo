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

// TestSpeedPIDConverges 验证前馈 + 增量式 PID：无反馈时首拍修正 +50 达到 100；
// 速度到达 setpoint（e=0）时 Δu=-50 抵消累加修正量，平滑落回前馈 50 而不反冲。
func TestSpeedPIDConverges(t *testing.T) {
	cfg := speedTestConfig()
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	if l, _ := s.Update(0, 0); l != 100 {
		t.Fatalf("no feedback: got %d, want 100", l)
	}
	// 到达 setpoint：Δu = Kp·(0-50) = -50，corr 由 +50 回到 0 → 输出平滑回到 50。
	if l, _ := s.Update(50, 50); l != 50 {
		t.Fatalf("error step: got %d, want 50", l)
	}
	// 误差持续为 0：Δu=0 → 保持前馈 50。
	if l, _ := s.Update(50, 50); l != 50 {
		t.Fatalf("at setpoint: got %d, want 50", l)
	}
}

// TestSpeedIntegralEliminatesSteadyStateError 验证增量式 PID 的 Ki 真正逐周期积分，
// 在恒定负载欠速时持续抬高 PWM 以消除稳态误差。
func TestSpeedIntegralEliminatesSteadyStateError(t *testing.T) {
	cfg := speedTestConfig()
	cfg.Kp = 0
	cfg.Ki = 500
	cfg.StallCycles = 100
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	// 持续欠速 10 脉冲：每周期积分增加 500*10/1000 = +5。
	if l, _ := s.Update(40, 40); l != 55 {
		t.Fatalf("step 1: got %d, want 55", l)
	}
	if l, _ := s.Update(40, 40); l != 60 {
		t.Fatalf("step 2: got %d, want 60", l)
	}
	if l, _ := s.Update(40, 40); l != 65 {
		t.Fatalf("step 3: got %d, want 65", l)
	}
}

// TestSpeedSmallErrorStillIntegrates 验证小误差下（|Ki*e| < 1000）反馈累加器在 ×1000
// 精度下不会每拍被整数截断为 0，持续累加仍能消除稳态误差。
func TestSpeedSmallErrorStillIntegrates(t *testing.T) {
	cfg := speedTestConfig()
	cfg.Kp = 0
	cfg.Ki = 200 // e=2 时单拍增量 400/1000 = 0.4% PWM，旧实现会被截断为 0 永远不积分
	cfg.StallCycles = 100
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	var out int16
	for i := 0; i < 5; i++ {
		out, _ = s.Update(48, 48)
	}
	// 5 拍累计 5 * 400 = 2000 → +2% PWM → 52
	if out != 52 {
		t.Fatalf("small error integral after 5 steps: got %d, want 52", out)
	}
}

// TestSpeedConditionalIntegrationDuringSlew 验证斜坡限幅期间条件积分抗饱和：
// 起步被 SlewLimit 钳制时积分项不继续正向累加，防止到达设定转速时出现积分过冲。
func TestSpeedConditionalIntegrationDuringSlew(t *testing.T) {
	cfg := speedTestConfig()
	cfg.Kp = 0
	cfg.Ki = 1000
	cfg.SlewLimit = 20
	cfg.StallCycles = 100
	s := NewSpeedState(cfg)
	s.SetTarget(60, 60)

	// 第 1 拍：prev=0, maxAllowed=20，前馈 60 已超过斜坡上限 20，积分应被冻结。
	l1, _ := s.Update(0, 0)
	if l1 != 20 {
		t.Fatalf("step 1 slew got %d, want 20", l1)
	}
	if s.corrL != 0 {
		t.Fatalf("integral wound up during slew saturation: corrL=%d, want 0", s.corrL)
	}
}

// TestSpeedProductionParamsNoReverseBraking 回归测试：生产默认参数
// (MaxPulses=370, Kp=500, Ki=800, SlewLimit=30, target=80) 起步加速过程不得发生
// 累加器饱和中毒与反向急刹，到达设定转速时平滑回到前馈 80%。
func TestSpeedProductionParamsNoReverseBraking(t *testing.T) {
	cfg := SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      370,
		MaxPulsesR:      370,
		EncoderSignL:    1,
		EncoderSignR:    1,
		MinPWM:          5,
		Kp:              500,
		Ki:              800,
		Kd:              0,
		SlewLimit:       30,
		StallPWM:        60,
		StallCycles:     20,
		ControlPeriodMs: 50,
	}
	s := NewSpeedState(cfg)
	s.SetTarget(80, 80)

	samples := []int32{0, 80, 180, 260, 296, 296}
	for i, actual := range samples {
		l, _ := s.Update(actual, actual)
		if l < 30 {
			t.Fatalf("step %d (actual=%d): PWM dropped to %d (reverse-braking regression!)", i, actual, l)
		}
	}
	if l, _ := s.PWM(); l != 80 {
		t.Fatalf("settled PWM = %d, want 80", l)
	}
}

// TestSpeedSingleWheelZeroImmediate 验证单轮目标归零时该轮 PWM 立即清零，不滞后到下一编码器拍。
func TestSpeedSingleWheelZeroImmediate(t *testing.T) {
	cfg := speedTestConfig()
	s := NewSpeedState(cfg)
	s.SetTarget(60, 60)
	s.Update(60, 60)
	s.SetTarget(60, 0)
	l, r := s.PWM()
	if l != 60 || r != 0 {
		t.Fatalf("single wheel zero: got (%d,%d), want (60,0)", l, r)
	}
}

// TestSpeedReversedEncoderTriggersStall 验证编码器反接时方向敏感堵转检测也能正常锁存，避免正反馈飞车。
func TestSpeedReversedEncoderTriggersStall(t *testing.T) {
	cfg := speedTestConfig()
	cfg.StallPWM = 10
	cfg.StallCycles = 3
	s := NewSpeedState(cfg)
	s.SetTarget(50, 50)
	for i := 0; i < 3; i++ {
		s.Update(-80, -80) // 方向与正转指令相反
	}
	if !s.Locked() {
		t.Fatal("reversed encoder did not trigger directional stall lockout")
	}
}

// TestSpeedNoReversePluggingOnOvershoot 验证大超调时只降 PWM 至 0 滑行，绝不反向反接制动。
func TestSpeedNoReversePluggingOnOvershoot(t *testing.T) {
	cfg := speedTestConfig()
	cfg.MaxPulsesL, cfg.MaxPulsesR = 420, 420
	cfg.Kp = 500
	cfg.Ki = 0
	cfg.SlewLimit = 100
	s := NewSpeedState(cfg)
	s.SetTarget(50, -50)
	l, r := s.Update(400, -400) // 远超 setpoint(±210)
	if l < 0 {
		t.Fatalf("forward overshoot produced reverse plugging PWM=%d", l)
	}
	if r > 0 {
		t.Fatalf("reverse overshoot produced forward plugging PWM=%d", r)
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
	// 第二拍：仍无反向反馈（e=-50），增量 P 保持 corr=-50，输出到达 -100；
	// 关键是方向已反转为负，不再受换向前正向历史影响。
	if l, _ := s.Update(0, 0); l != -100 {
		t.Fatalf("reverse steady: got %d, want -100", l)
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
