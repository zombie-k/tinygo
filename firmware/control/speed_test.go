package control

import "testing"

func TestSpeedLoopPermilleDecoupledFromMaxPulses(t *testing.T) {
	// 两辆不同减速比/编码器线数的车（MaxPulses=200 vs 600），相同百分比速度误差应产生完全一致的 PWM 修正。
	cfgA := SpeedConfig{
		Enabled:      true,
		MaxPulsesL:   200,
		MaxPulsesR:   200,
		EncoderSignL: 1,
		EncoderSignR: 1,
		MinPWM:       5,
		Kp:           600,
		Ki:           100,
		Kd:           0,
		SlewLimit:    100,
		StallPWM:     60,
		StallCycles:  20,
	}
	cfgB := cfgA
	cfgB.MaxPulsesL = 600
	cfgB.MaxPulsesR = 600

	sA := NewSpeedState(cfgA)
	sB := NewSpeedState(cfgB)
	sA.SetTarget(50, 50)
	sB.SetTarget(50, 50)

	// 实测转速均为目标的一半（25% 满速：A=50 脉冲，B=150 脉冲 -> 均为 250‰）
	pAL, pAR := sA.Update(50, 50)
	pBL, pBR := sB.Update(150, 150)
	if pAL != pBL || pAR != pBR {
		t.Fatalf("speed loop coupled to MaxPulses: A=(%d,%d) != B=(%d,%d)", pAL, pAR, pBL, pBR)
	}
	if pAL <= 50 {
		t.Fatalf("expected positive feedback correction above feedforward 50, got %d", pAL)
	}
}

func TestSpeedLoopFixed50msRampAndStall(t *testing.T) {
	cfg := Config{
		DefaultMode: MODE_OFFBOARD,
		Caps:        CAP_OFFBOARD | CAP_ENCODERS,
		MaxLevel:    90,
		Speed: SpeedConfig{
			Enabled:      false, // 开环也必须遵守固定 50ms 斜坡，不能 10ms 快 5 倍
			SlewLimit:    20,
			MinPWM:       5,
			MaxPulsesL:   400,
			MaxPulsesR:   400,
			EncoderSignL: 1,
			EncoderSignR: 1,
			StallPWM:     60,
			StallCycles:  3,
		},
		LinkTimeoutMs: 500,
	}
	st := NewState(&cfg)
	st.Mode = MODE_OFFBOARD
	Arm(&st)

	in := Inputs{
		Host: HostInput{DriveSet: true, Throttle: 80, LastDriveMs: 0, HasDriveMs: true},
	}
	// 非 50ms 拍（SpeedTick=false）：PWM 不推进
	f := Update(&st, &in, &cfg, 10)
	if f.PWML != 0 || f.PWMR != 0 {
		t.Fatalf("non-50ms tick ramped open-loop PWM to (%d,%d), want (0,0)", f.PWML, f.PWMR)
	}
	// 第 1 个 50ms 拍：斜坡推进 +20
	in.SpeedTick = true
	f = Update(&st, &in, &cfg, 50)
	if f.PWML != 20 || f.PWMR != 20 {
		t.Fatalf("first 50ms tick PWM = (%d,%d), want (20,20)", f.PWML, f.PWMR)
	}

	// 开启闭环测试堵转锁存 FAILSAFE_STALL
	st.Speed.SetEnabled(true)
	st.Speed.cfg.SlewLimit = 100
	st.Speed.cfg.StallCycles = 3
	in.EncValid = true
	in.EncDeltaL, in.EncDeltaR = 0, 0
	for i := uint32(1); i <= 4; i++ {
		now := 100 + i*50
		in.Host.LastDriveMs = now
		f = Update(&st, &in, &cfg, now)
	}
	if !st.Failsafe || st.Reason != FAILSAFE_STALL || st.Armed {
		t.Fatalf("expected FAILSAFE_STALL disarmed, got armed=%v fs=%v reason=%v", st.Armed, st.Failsafe, st.Reason)
	}
	if f.PWML != 0 || f.PWMR != 0 {
		t.Fatalf("expected 0 PWM on stall, got (%d,%d)", f.PWML, f.PWMR)
	}
}
