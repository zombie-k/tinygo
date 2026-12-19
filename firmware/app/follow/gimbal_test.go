package main

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/control"
)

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
	g := NewGimbal(cfg)

	// 设置超界目标角，应先被机械限位夹紧到 125 / 30
	g.SetTargetPitch(170, cfg)
	g.SetTargetYaw(10, cfg)
	if g.TargetPitch != 125 || g.TargetYaw != 30 {
		t.Fatalf("clamped targets = (%d,%d), want (125,30)", g.TargetPitch, g.TargetYaw)
	}

	// 单拍最多移动 1°，输出叠加 Trim（Pitch -3, Yaw +4）
	pOut, yOut := g.Step(cfg)
	if g.CurPitch != 91 || g.CurYaw != 89 || pOut != 88 || yOut != 93 {
		t.Fatalf("step 1 got cur=(%d,%d) out=(%d,%d), want cur=(91,89) out=(88,93)",
			g.CurPitch, g.CurYaw, pOut, yOut)
	}

	// 推进 80 拍后应到达目标端点并稳定
	for i := 0; i < 80; i++ {
		pOut, yOut = g.Step(cfg)
	}
	if g.CurPitch != 125 || g.CurYaw != 30 || pOut != 122 || yOut != 34 {
		t.Fatalf("settled got cur=(%d,%d) out=(%d,%d)", g.CurPitch, g.CurYaw, pOut, yOut)
	}

	// Center() 回中时不得瞬间跳变回 90°，必须每拍平滑靠近
	g.Center(cfg)
	pOut, yOut = g.Step(cfg)
	if g.CurPitch != 124 || g.CurYaw != 31 {
		t.Fatalf("center must slew smoothly, got cur=(%d,%d)", g.CurPitch, g.CurYaw)
	}
	_ = pOut
	_ = yOut
}

func TestGimbalManualPS2Control(t *testing.T) {
	cfg := testGimbalCfg()
	g := NewGimbal(cfg)

	// 1. 按下 Up + Right 首拍立即步进 1°
	g.UpdateManual(control.BTN_PAD_UP|control.BTN_PAD_RIGHT, control.BTN_PAD_UP|control.BTN_PAD_RIGHT, cfg)
	if g.TargetPitch != 89 || g.TargetYaw != 91 {
		t.Fatalf("first press got (%d,%d), want (89,91)", g.TargetPitch, g.TargetYaw)
	}

	// 2. 持续按住第 1 拍分频跳过，第 2 拍再步进 1°
	g.UpdateManual(control.BTN_PAD_UP|control.BTN_PAD_RIGHT, 0, cfg)
	if g.TargetPitch != 89 || g.TargetYaw != 91 {
		t.Fatalf("divider tick 1 should hold, got (%d,%d)", g.TargetPitch, g.TargetYaw)
	}
	g.UpdateManual(control.BTN_PAD_UP|control.BTN_PAD_RIGHT, 0, cfg)
	if g.TargetPitch != 88 || g.TargetYaw != 92 {
		t.Fatalf("divider tick 2 got (%d,%d), want (88,92)", g.TargetPitch, g.TargetYaw)
	}

	// 3. 松开按键后不得覆盖上位机设置的目标角
	g.SetTargetYaw(120, cfg)
	g.UpdateManual(0, 0, cfg)
	if g.TargetYaw != 120 {
		t.Fatalf("idle manual overwrote host target: %d", g.TargetYaw)
	}

	// 4. 按下 Circle 一键回中 90°
	g.UpdateManual(control.BTN_CIRCLE, control.BTN_CIRCLE, cfg)
	if g.TargetPitch != 90 || g.TargetYaw != 90 {
		t.Fatalf("circle center got (%d,%d), want (90,90)", g.TargetPitch, g.TargetYaw)
	}
}

func TestGimbalInvertHardwareOutput(t *testing.T) {
	cfg := testGimbalCfg()
	cfg.PitchTrim = 0
	cfg.YawTrim = 0
	cfg.YawInvert = true
	g := NewGimbal(cfg)

	// 逻辑目标向右转到 110°（>90°），倒装舵机物理输出应减小到 180 - 110 = 70°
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

	g := NewGimbal(cfg)
	if g.CurPitch != 80 || g.TargetPitch != 80 || g.CurYaw != 90 || g.TargetYaw != 90 {
		t.Fatalf("init custom center got cur=(%d,%d) target=(%d,%d), want (80,90)",
			g.CurPitch, g.CurYaw, g.TargetPitch, g.TargetYaw)
	}

	g.SetTargetPitch(110, cfg)
	g.SetTargetYaw(120, cfg)
	for i := 0; i < 40; i++ {
		g.Step(cfg)
	}

	g.UpdateManual(control.BTN_CIRCLE, control.BTN_CIRCLE, cfg)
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
