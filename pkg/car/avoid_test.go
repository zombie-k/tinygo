package car

import "testing"

// testAvoidConfig 返回一套固定、便于推算的避障测试参数。
func testAvoidConfig() AvoidConfig {
	return AvoidConfig{
		ThresholdMM:          350,
		ScanAngles:           [4]int{180, 135, 45, 0},
		SettleMs:             300,
		MeasureTimeoutMs:     150,
		Prefer45HysteresisMM: 100,
		ArcThrottle:          60,
		TankSpeed:            50,
		Turn45Ms:             2500,
		Turn90Ms:             3000,
		Turn180Ms:            4000,
		YawToleranceCenti:    500,
		CooldownMs:           300,
		SettleAfterTurnMs:    300,
		UseYaw:               true,
		TurnMode:             TurnArc,
	}
}

// TestChooseDirection 验证 45° 回差优先、全堵时 180° 兜底，以及红外
// 遮挡会把对应一侧的两个方向距离清零。
func TestChooseDirection(t *testing.T) {
	cfg := testAvoidConfig()
	cases := []struct {
		name       string
		dists      [4]int32
		irL, irR   bool
		wantLeft   bool
		wantTarget int32
	}{
		{"left45_preferred", [4]int32{1000, 900, 200, 200}, false, false, true, 4500},
		{"left90_when_45_far", [4]int32{1000, 800, 200, 200}, false, false, true, 9000},
		{"right45_preferred", [4]int32{100, 100, 800, 900}, false, false, false, 4500},
		{"right90_when_45_far", [4]int32{100, 100, 200, 1000}, false, false, false, 9000},
		{"all_blocked", [4]int32{0, 0, 0, 0}, false, false, true, 18000},
		{"ir_left_blocks_left", [4]int32{1000, 1000, 500, 500}, true, false, false, 4500},
		{"both_ir_blocked", [4]int32{1000, 1000, 1000, 1000}, true, true, true, 18000},
	}
	for _, tc := range cases {
		got := ChooseDirection(tc.dists, tc.irL, tc.irR, cfg)
		if got.TurnLeft != tc.wantLeft || got.TargetCentiDeg != tc.wantTarget {
			t.Fatalf("%s: got left=%v target=%d, want left=%v target=%d",
				tc.name, got.TurnLeft, got.TargetCentiDeg, tc.wantLeft, tc.wantTarget)
		}
	}
}

// TestAvoidIdleAndTrigger 验证空闲时直行输出 BaseThrottle、舵机回中，
// 距离跌破阈值后立即进入 Stop 并清零输出。
func TestAvoidIdleAndTrigger(t *testing.T) {
	a := NewAvoider(testAvoidConfig())
	out := a.Update(AvoidInput{NowMs: 0, DistanceMM: 500, BaseThrottle: 50})
	if out.State != AvoidIdle || out.Throttle != 50 || out.SonarAngle != 90 {
		t.Fatalf("idle: %+v", out)
	}
	out = a.Update(AvoidInput{NowMs: 20, DistanceMM: 300, BaseThrottle: 50})
	if out.State != AvoidStop || out.Throttle != 0 || out.Turn != 0 {
		t.Fatalf("trigger: %+v", out)
	}
}

// driveUntilTurn 是测试辅助函数：用红外触发避障，再以 20ms 周期推进
// 状态机（每 50ms 递增 SampleSeq，可选喂入有效距离），直到进入 Turn。
func driveUntilTurn(t *testing.T, a *Avoider, feedDist bool) (AvoidOutput, int64, uint32) {
	t.Helper()
	now := int64(0)
	seq := uint32(0)
	a.Update(AvoidInput{NowMs: 0, IRLeft: true})
	for i := 0; i < 600; i++ {
		now += 20
		var d int32 = -1
		if now%50 == 0 {
			seq++
			if feedDist {
				d = 1000
			}
		}
		out := a.Update(AvoidInput{
			NowMs: now, DistanceMM: d, SampleSeq: seq,
			IRLeft: true, YawCentiDeg: 0,
		})
		if out.State == AvoidTurn {
			return out, now, seq
		}
	}
	t.Fatal("avoid state machine did not reach Turn")
	return AvoidOutput{}, 0, 0
}

// TestAvoidScanAndArcTurn 验证完整流程：红外触发、四方向扫描、弧线右转、
// 偏航到位后停车稳定、冷却结束置 Done 并恢复直行。
func TestAvoidScanAndArcTurn(t *testing.T) {
	cfg := testAvoidConfig()
	a := NewAvoider(cfg)
	out, now, seq := driveUntilTurn(t, a, true)
	if out.TurnLeft {
		t.Fatalf("IR left should choose right turn: %+v", out)
	}
	if out.Throttle != cfg.ArcThrottle || out.Turn != 100 {
		t.Fatalf("arc turn output: throttle=%d turn=%d", out.Throttle, out.Turn)
	}

	now += 20
	out = a.Update(AvoidInput{NowMs: now, SampleSeq: seq, YawCentiDeg: 4000, HasIMU: true})
	if out.State != AvoidSettleAfterTurn {
		t.Fatalf("yaw reached: want SettleAfterTurn, got %v", out.State)
	}
	now += cfg.SettleAfterTurnMs
	out = a.Update(AvoidInput{NowMs: now, SampleSeq: seq})
	if out.State != AvoidCooldown {
		t.Fatalf("want Cooldown, got %v", out.State)
	}
	now += cfg.CooldownMs
	out = a.Update(AvoidInput{NowMs: now, SampleSeq: seq, BaseThrottle: 50})
	if out.State != AvoidIdle || !out.Done || out.Throttle != 50 {
		t.Fatalf("cooldown done: %+v", out)
	}
}

// TestAvoidTurnTimeoutWithoutIMU 验证无 IMU 时忽略偏航，改由 Turn45Ms
// 时长兜底结束转向。
func TestAvoidTurnTimeoutWithoutIMU(t *testing.T) {
	cfg := testAvoidConfig()
	a := NewAvoider(cfg)
	out, now, seq := driveUntilTurn(t, a, true)
	if out.State != AvoidTurn {
		t.Fatalf("want Turn, got %v", out.State)
	}

	// 无 IMU 时即使偏航值变化也不得以偏航结束转向，须由时长兜底。
	now += cfg.Turn45Ms + 100
	out = a.Update(AvoidInput{NowMs: now, SampleSeq: seq, YawCentiDeg: 0, HasIMU: false})
	if out.State != AvoidSettleAfterTurn {
		t.Fatalf("time fallback: want SettleAfterTurn, got %v", out.State)
	}
}

// TestAvoidMeasureTimeout 验证测距无新样本时会超时并按无遮挡处理，
// 状态机仍能走完四个方向进入 Turn。
func TestAvoidMeasureTimeout(t *testing.T) {
	a := NewAvoider(testAvoidConfig())
	out, _, _ := driveUntilTurn(t, a, false)
	if out.State != AvoidTurn {
		t.Fatalf("timeout path did not reach Turn: %+v", out)
	}
}

// TestAvoidTankMode 验证 Tank 模式下转向驱动交给 app：状态机输出的
// Throttle/Turn 均为 0，只通过 TurnLeft 表达方向。
func TestAvoidTankMode(t *testing.T) {
	cfg := testAvoidConfig()
	cfg.TurnMode = TurnTank
	a := NewAvoider(cfg)
	out, _, _ := driveUntilTurn(t, a, true)
	if out.State != AvoidTurn || out.TurnLeft {
		t.Fatalf("tank decide: %+v", out)
	}
	if out.Throttle != 0 || out.Turn != 0 {
		t.Fatalf("tank mode should leave drive to app: %+v", out)
	}
}

// TestAvoidReset 验证 Reset 会中止进行中的流程并回到 Idle。
func TestAvoidReset(t *testing.T) {
	a := NewAvoider(testAvoidConfig())
	a.Update(AvoidInput{NowMs: 0, IRLeft: true})
	a.Reset()
	if a.State() != AvoidIdle {
		t.Fatalf("after reset: %v", a.State())
	}
}
