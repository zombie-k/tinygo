package control

import "testing"

// speedLinkConfig 返回一个可进入 Offboard 的测试配置：差速混控、速度环开启，
// 其余控制参数取能产生确定输出的最小值。
func speedLinkConfig() Config {
	return Config{
		DefaultMode:   MODE_OFFBOARD,
		Chassis:       CHASSIS_ARCADE,
		AllowLink:     true,
		MaxLevel:      100,
		Speed:         speedTestConfig(),
		LinkTimeoutMs: 500,
	}
}

// armedLinkState 构造一个已武装的 Link 状态；LinkStartMs 设为 0，调用方用
// nowMs=0 更新不会触发链路超时。
func armedLinkState(c Config) State {
	st := NewState(c)
	st.Armed = true
	st.HostOK = true
	st.LinkStartMs = 0
	return st
}

// TestUpdateAppliesClosedLoopPWM 验证控制层在 EncValid 时推进速度环，并把
// 结果放进 DriveFrame.PWML/PWMR；闭环关闭时 PWM 直接等于轮速目标。
func TestUpdateAppliesClosedLoopPWM(t *testing.T) {
	c := speedLinkConfig()
	st := armedLinkState(c)
	in := Inputs{
		Host:      HostInput{WheelSet: true, Left: 50, Right: 50},
		EncValid:  true,
		EncDeltaL: 50, // 恰好等于 setpoint（50% × 100 / 100）
		EncDeltaR: 50,
	}
	f := Update(&st, in, c, 0)
	if f.Left != 50 || f.Right != 50 {
		t.Fatalf("targets = (%d,%d), want (50,50)", f.Left, f.Right)
	}
	if f.PWML != 50 || f.PWMR != 50 {
		t.Fatalf("closed-loop PWM = (%d,%d), want (50,50)", f.PWML, f.PWMR)
	}

	// 非采样 tick：不推进速度环，保持上一周期 PWM。
	in.EncValid = false
	in.EncDeltaL, in.EncDeltaR = 0, 0
	f = Update(&st, in, c, 10)
	if f.PWML != 50 || f.PWMR != 50 {
		t.Fatalf("held PWM = (%d,%d), want (50,50)", f.PWML, f.PWMR)
	}

	// 关闭闭环：目标直通。
	st.Speed.SetEnabled(false)
	in.EncValid = true
	f = Update(&st, in, c, 20)
	if f.PWML != 50 || f.PWMR != 50 {
		t.Fatalf("open-loop PWM = (%d,%d), want (50,50)", f.PWML, f.PWMR)
	}
}

// TestUpdateSafetyZeroesPWM 验证未武装/故障时即使目标非零、编码器有样本，
// 速度环输出也被安全门清零，避免停车状态仍驱动电机。
func TestUpdateSafetyZeroesPWM(t *testing.T) {
	c := speedLinkConfig()
	st := NewState(c) // 未武装
	in := Inputs{
		Host:     HostInput{WheelSet: true, Left: 80, Right: 80},
		EncValid: true,
	}
	// 未武装时 updateLink 仍会给出目标，但 ApplySafety 必须清零。
	f := Update(&st, in, c, 0)
	if f.Left != 0 || f.Right != 0 || f.PWML != 0 || f.PWMR != 0 {
		t.Fatalf("unsafe frame leaked motion: %+v", f)
	}
	if st.Armed {
		t.Fatal("unarmed state must not arm")
	}
}

// TestUpdateStallLatchesFailsafe 验证堵转锁存后控制层撤销武装、置
// FAILSAFE_STALL，并清零 PWM/轮速。StallCycles=1 时第二次无脉冲样本触发。
func TestUpdateStallLatchesFailsafe(t *testing.T) {
	c := speedLinkConfig()
	// 关闭 PID 修正，让输出等于前馈目标 50，便于精确断言首拍 PWM。
	c.Speed.Kp, c.Speed.Ki, c.Speed.Kd = 0, 0, 0
	c.Speed.StallPWM = 10
	c.Speed.StallCycles = 2
	st := armedLinkState(c)
	in := Inputs{
		Host:     HostInput{WheelSet: true, Left: 50, Right: 50},
		EncValid: true,
	}
	// 第一拍：PWM=50，堵转计数 1 < 2，不锁存。
	f := Update(&st, in, c, 0)
	if st.Failsafe || !st.Armed {
		t.Fatalf("stall latched too early: %+v", st.Safety)
	}
	if f.PWML != 50 {
		t.Fatalf("first PWM = %d, want 50", f.PWML)
	}
	// 第二拍：计数 2 >= 2，锁存并撤销武装。
	f = Update(&st, in, c, 10)
	if !st.Failsafe || st.Armed || st.Reason != FAILSAFE_STALL {
		t.Fatalf("stall not latched: armed=%v failsafe=%v reason=%v", st.Armed, st.Failsafe, st.Reason)
	}
	if f.PWML != 0 || f.PWMR != 0 || f.Left != 0 || f.Right != 0 {
		t.Fatalf("stall frame not zeroed: %+v", f)
	}
}
