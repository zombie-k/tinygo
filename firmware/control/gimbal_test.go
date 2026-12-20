package control

import "testing"

func testGimbalCfg() GimbalConfig {
	return GimbalConfig{
		PitchMin:        55,
		PitchMax:        125,
		PitchTrim:       -3,
		YawMin:          30,
		YawMax:          150,
		YawTrim:         4,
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
	if g.CurPitch != 91 || g.CurYaw != 89 || pOut != 88 || yOut != 93 {
		t.Fatalf("step 1 got cur=(%d,%d) out=(%d,%d), want cur=(91,89) out=(88,93)",
			g.CurPitch, g.CurYaw, pOut, yOut)
	}

	for i := 0; i < 80; i++ {
		pOut, yOut = g.Step(cfg)
	}
	if g.CurPitch != 125 || g.CurYaw != 30 || pOut != 122 || yOut != 34 {
		t.Fatalf("settled got cur=(%d,%d) out=(%d,%d)", g.CurPitch, g.CurYaw, pOut, yOut)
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
	cfg.PitchTrim = 0
	cfg.YawTrim = 0
	cfg.YawInvert = true
	g := NewGimbalState(cfg)

	g.SetTargetYaw(110, cfg)
	var yOut int
	for i := 0; i < 25; i++ {
		_, yOut = g.Step(cfg)
	}
	if g.CurYaw != 110 || yOut != 70 {
		t.Fatalf("inverted yaw got cur=%d out=%d, want cur=110 out=70", g.CurYaw, yOut)
	}
}

func TestGimbalCustomCenter(t *testing.T) {
	cfg := testGimbalCfg()
	cfg.PitchCenter = 80
	cfg.YawCenter = 90
	cfg.PitchTrim = 0
	cfg.YawTrim = 0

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
			PitchMin:        15,
			PitchMax:        175,
			PitchCenter:     80,
			YawMin:          10,
			YawMax:          170,
			YawCenter:       90,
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
		if f.GimbalPitch < 0 || f.GimbalYaw < 0 {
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
