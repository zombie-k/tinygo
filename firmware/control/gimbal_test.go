package control

import "testing"

func testGimbalCfg() GimbalConfig {
	return GimbalConfig{
		Pitch: ServoConfig{
			MinPulseUs: AngleToPulseUs(55),
			MaxPulseUs: AngleToPulseUs(125),
			TrimUs:     -33, // -3°
		},
		Yaw: ServoConfig{
			MinPulseUs: AngleToPulseUs(30),
			MaxPulseUs: AngleToPulseUs(150),
			TrimUs:     44, // +4°
		},
		SlewDegPerTick:  1,
		ManualStepTicks: 2,
	}
}

func TestGimbalSlewAndTrim(t *testing.T) {
	cfg := testGimbalCfg()
	g := NewGimbalState(cfg)

	g.SetTargetPitch(170, cfg)
	g.SetTargetYaw(10, cfg)
	if g.TargetPitch != 125 || g.TargetYaw != 30 {
		t.Fatalf("clamped targets = (%d,%d), want (125,30)", g.TargetPitch, g.TargetYaw)
	}

	pOut, yOut := g.Step(cfg)
	if g.CurPitch != 91 || g.CurYaw != 89 || pOut != 1478 || yOut != 1533 ||
		PulseUsToAngle(pOut) != 88 || PulseUsToAngle(yOut) != 93 {
		t.Fatalf("step 1 got cur=(%d,%d) out=(%d,%d) deg=(%d,%d), want cur=(91,89) out=(1478,1533) deg=(88,93)",
			g.CurPitch, g.CurYaw, pOut, yOut, PulseUsToAngle(pOut), PulseUsToAngle(yOut))
	}

	for i := 0; i < 80; i++ {
		pOut, yOut = g.Step(cfg)
	}
	if g.CurPitch != 125 || g.CurYaw != 30 || pOut != 1856 || yOut != 877 ||
		PulseUsToAngle(pOut) != 122 || PulseUsToAngle(yOut) != 34 {
		t.Fatalf("settled got cur=(%d,%d) out=(%d,%d) deg=(%d,%d)",
			g.CurPitch, g.CurYaw, pOut, yOut, PulseUsToAngle(pOut), PulseUsToAngle(yOut))
	}

	g.Center(cfg)
	_, _ = g.Step(cfg)
	if g.CurPitch != 124 || g.CurYaw != 31 {
		t.Fatalf("center must slew smoothly, got cur=(%d,%d)", g.CurPitch, g.CurYaw)
	}
}

func TestGimbalManualPS2Control(t *testing.T) {
	cfg := testGimbalCfg()
	g := NewGimbalState(cfg)

	// 1. 按下 Up + Right 首拍立即步进 1°
	g.UpdateManual(BTN_PAD_UP|BTN_PAD_RIGHT, BTN_PAD_UP|BTN_PAD_RIGHT, cfg)
	if g.TargetPitch != 89 || g.TargetYaw != 91 {
		t.Fatalf("first press got (%d,%d), want (89,91)", g.TargetPitch, g.TargetYaw)
	}

	// 2. 持续按住第 1 拍分频跳过，第 2 拍再步进 1°
	g.UpdateManual(BTN_PAD_UP|BTN_PAD_RIGHT, 0, cfg)
	if g.TargetPitch != 89 || g.TargetYaw != 91 {
		t.Fatalf("divider tick 1 should hold, got (%d,%d)", g.TargetPitch, g.TargetYaw)
	}
	g.UpdateManual(BTN_PAD_UP|BTN_PAD_RIGHT, 0, cfg)
	if g.TargetPitch != 88 || g.TargetYaw != 92 {
		t.Fatalf("divider tick 2 got (%d,%d), want (88,92)", g.TargetPitch, g.TargetYaw)
	}

	// 3. 松开按键后不得覆盖上位机设置的目标角；R3（实机无此按键）保持安全 no-op
	g.SetTargetYaw(120, cfg)
	g.UpdateManual(BTN_R3, BTN_R3, cfg)
	if g.TargetYaw != 120 {
		t.Fatalf("R3 must be no-op, overwrote yaw: %d", g.TargetYaw)
	}

	// 4. 按下 Circle 一键回中 90°
	g.UpdateManual(BTN_CIRCLE, BTN_CIRCLE, cfg)
	if g.TargetPitch != 90 || g.TargetYaw != 90 {
		t.Fatalf("circle center got (%d,%d), want (90,90)", g.TargetPitch, g.TargetYaw)
	}
}

func TestGimbalInvertHardwareOutput(t *testing.T) {
	cfg := testGimbalCfg()
	cfg.Pitch.TrimUs = 0
	cfg.Yaw.TrimUs = 0
	cfg.Yaw.Invert = true
	g := NewGimbalState(cfg)

	g.SetTargetYaw(110, cfg)
	var yOut uint16
	for i := 0; i < 25; i++ {
		_, yOut = g.Step(cfg)
	}
	wantUs := AngleToPulseUs(70)
	if g.CurYaw != 110 || yOut != wantUs || PulseUsToAngle(yOut) != 70 {
		t.Fatalf("inverted yaw got cur=%d out=%d(%d°), want cur=110 out=%d(70°)",
			g.CurYaw, yOut, PulseUsToAngle(yOut), wantUs)
	}
}

func TestGimbalCustomCenter(t *testing.T) {
	cfg := testGimbalCfg()
	cfg.Pitch.MidPulseUs = AngleToPulseUs(80)
	cfg.Yaw.MidPulseUs = AngleToPulseUs(90)
	cfg.Pitch.TrimUs = 0
	cfg.Yaw.TrimUs = 0

	g := NewGimbalState(cfg)
	if g.CurPitch != 80 || g.TargetPitch != 80 || g.CurYaw != 90 || g.TargetYaw != 90 {
		t.Fatalf("init custom center got cur=(%d,%d) target=(%d,%d), want (80,90)",
			g.CurPitch, g.CurYaw, g.TargetPitch, g.TargetYaw)
	}

	g.SetTargetPitch(110, cfg)
	g.SetTargetYaw(120, cfg)
	for i := 0; i < 40; i++ {
		g.Step(cfg)
	}

	g.UpdateManual(BTN_CIRCLE, BTN_CIRCLE, cfg)
	if g.TargetPitch != 80 || g.TargetYaw != 90 {
		t.Fatalf("circle custom center got (%d,%d), want (80,90)", g.TargetPitch, g.TargetYaw)
	}
	for i := 0; i < 40; i++ {
		g.Step(cfg)
	}
	if g.CurPitch != 80 || g.CurYaw != 90 {
		t.Fatalf("settled custom center got (%d,%d), want (80,90)", g.CurPitch, g.CurYaw)
	}
}

// 验证 P0-4 修复：云台手动十字键在 10ms 拍（无需 Attempted）正常步进，且 SELECT 同拍严格压过十字键并回中。
func TestGimbalInUpdateRateAndSelectPriority(t *testing.T) {
	cfg := Config{
		DefaultMode: MODE_RC,
		Caps:        CAP_GIMBAL | CAP_OFFBOARD,
		MaxLevel:    90,
		Gimbal: GimbalConfig{
			Pitch:           ServoConfig{MinPulseUs: AngleToPulseUs(15), MidPulseUs: AngleToPulseUs(80), MaxPulseUs: AngleToPulseUs(175)},
			Yaw:             ServoConfig{MinPulseUs: AngleToPulseUs(10), MidPulseUs: AngleToPulseUs(90), MaxPulseUs: AngleToPulseUs(170)},
			SlewDegPerTick:  2,
			ManualStepTicks: 1,
		},
	}
	st := NewState(cfg)

	// 1. 连续 5 个 10ms 拍按住 Up（仅第 1 拍 Attempted=true，后 4 拍 Attempted=false）：应每拍步进 1°
	for i := 0; i < 5; i++ {
		in := Inputs{
			PS2: PS2Input{
				Attempted: i == 0,
				Present:   true,
				Buttons:   BTN_PAD_UP,
				Pressed:   0,
			},
		}
		if i == 0 {
			in.PS2.Pressed = BTN_PAD_UP
		}
		f := Update(&st, in, cfg, int64(i*10))
		if f.GimbalPitchUs == 0 || f.GimbalYawUs == 0 {
			t.Fatalf("gimbal output missing: %+v", f)
		}
	}
	if st.Gimbal.TargetPitch != 75 {
		t.Fatalf("10ms manual stepping failed: targetPitch=%d, want 75", st.Gimbal.TargetPitch)
	}

	// 2. 同拍按住 SELECT + Up：SELECT 急停必须压过十字键并将目标回中至 (80, 90)
	f := Update(&st, Inputs{
		PS2: PS2Input{Present: true, Buttons: BTN_SELECT | BTN_PAD_UP},
	}, cfg, 50)
	if f.Flags&FLAG_STOPPED == 0 {
		t.Fatalf("expected FLAG_STOPPED: %08b", f.Flags)
	}
	if st.Gimbal.TargetPitch != 80 || st.Gimbal.TargetYaw != 90 {
		t.Fatalf("SELECT must override D-Pad and center gimbal, got (%d,%d)", st.Gimbal.TargetPitch, st.Gimbal.TargetYaw)
	}
}

// 验证 AkeMan 双能力共存（CAP_STEER_SERVO | CAP_GIMBAL | CAP_SONAR_SERVO | CAP_AUTO_AVOID）：
//   - ch0 转向、ch1 声呐、ch2/ch3 云台在 RC 下各自独立；
//   - ○ 键（FLAG_CENTER_PERIPH）与 SELECT 急停均能正确回中，无同拍竞态；
//   - MODE_AUTO_AVOID 声呐扫描时前轮回中、云台保持居中且不干扰 ch1 扫描角。
func TestSteerServoAndGimbalCoexistence(t *testing.T) {
	cfg := Config{
		DefaultMode:     MODE_RC,
		DefaultSteer:    STEER_ACKERMANN,
		Caps:            CAP_STEER_SERVO | CAP_GIMBAL | CAP_SONAR_SERVO | CAP_AUTO_AVOID | CAP_IMU | CAP_IR | CAP_LINE | CAP_ENCODERS | CAP_OFFBOARD,
		MaxLevel:        90,
		SteeringGainPct: 100,
		Avoid: AvoidConfig{
			ObstacleDistThresholdMM: 350,
			ScanSettleMs:            250,
		},
		Gimbal: GimbalConfig{
			Pitch:           ServoConfig{MinPulseUs: AngleToPulseUs(15), MidPulseUs: AngleToPulseUs(80), MaxPulseUs: AngleToPulseUs(175)},
			Yaw:             ServoConfig{MinPulseUs: AngleToPulseUs(10), MidPulseUs: AngleToPulseUs(90), MaxPulseUs: AngleToPulseUs(170)},
			SlewDegPerTick:  2,
			ManualStepTicks: 1,
		},
	}
	st := NewState(cfg)
	Arm(&st)
	st.Level = 50

	// 1. RC 武装：LX 控 ch0 转向，RX 控 ch1 声呐，十字键控 ch2/ch3 云台，三者互不覆盖
	f := Update(&st, Inputs{
		PS2: PS2Input{
			Present: true,
			LX:      60,
			LY:      50,
			RX:      -100, // 左推 -> 180°
			Buttons: BTN_PAD_DOWN | BTN_PAD_RIGHT,
			Pressed: BTN_PAD_DOWN | BTN_PAD_RIGHT,
		},
	}, cfg, 10)
	if f.Steering != 60 || f.SonarAngle != 180 || st.Gimbal.TargetPitch != 81 || st.Gimbal.TargetYaw != 91 {
		t.Fatalf("independent channels broken: steer=%d sonar=%d gimbal=(%d,%d)",
			f.Steering, f.SonarAngle, st.Gimbal.TargetPitch, st.Gimbal.TargetYaw)
	}

	// 2. ○ 键回中：置 FLAG_CENTER_PERIPH、声呐回 90°、云台回中 (80,90)
	f = Update(&st, Inputs{
		PS2: PS2Input{
			Present: true,
			RX:      100,
			Buttons: BTN_CIRCLE | BTN_PAD_DOWN,
			Pressed: BTN_CIRCLE,
		},
	}, cfg, 20)
	if f.Flags&FLAG_CENTER_PERIPH == 0 || f.SonarAngle != SONAR_CENTER_DEG ||
		st.Gimbal.TargetPitch != 80 || st.Gimbal.TargetYaw != 90 {
		t.Fatalf("circle center broken: flags=%08b sonar=%d gimbal=(%d,%d)",
			f.Flags, f.SonarAngle, st.Gimbal.TargetPitch, st.Gimbal.TargetYaw)
	}

	// 3. SELECT 急停：压过一切输入，前轮转向归零、声呐 90°、云台回中
	st.Gimbal.SetTargetPitch(120, cfg.Gimbal)
	st.Gimbal.SetTargetYaw(130, cfg.Gimbal)
	f = Update(&st, Inputs{
		PS2: PS2Input{Present: true, LX: 80, RX: -100, Buttons: BTN_SELECT | BTN_PAD_UP},
	}, cfg, 30)
	if f.Flags&FLAG_STOPPED == 0 || f.Steering != 0 || f.SonarAngle != SONAR_CENTER_DEG ||
		st.Gimbal.TargetPitch != 80 || st.Gimbal.TargetYaw != 90 {
		t.Fatalf("select stop broken: flags=%08b steer=%d sonar=%d gimbal=(%d,%d)",
			f.Flags, f.Steering, f.SonarAngle, st.Gimbal.TargetPitch, st.Gimbal.TargetYaw)
	}

	// 4. MODE_AUTO_AVOID 声呐扫描：ch1 扫向 180°，ch0 前轮回中 (Steering=0)，ch2/ch3 云台保持居中
	SetMode(&st, cfg, MODE_AUTO_AVOID, 40)
	Arm(&st)
	st.Level = 50
	st.Gimbal.SetTargetPitch(120, cfg.Gimbal)
	// 障碍触发 Stopping -> 100ms 后进 ScanSet(180°)
	_ = Update(&st, Inputs{SonarMM: 200, SonarValid: true}, cfg, 50)
	f = Update(&st, Inputs{SonarMM: 200, SonarValid: true}, cfg, 160)
	if f.Flags&FLAG_AVOIDING == 0 || f.Steering != 0 || f.SonarAngle != 180 ||
		st.Gimbal.TargetPitch != 80 || st.Gimbal.TargetYaw != 90 {
		t.Fatalf("auto avoid coexistence broken: flags=%08b steer=%d sonar=%d gimbal=(%d,%d)",
			f.Flags, f.Steering, f.SonarAngle, st.Gimbal.TargetPitch, st.Gimbal.TargetYaw)
	}
}
