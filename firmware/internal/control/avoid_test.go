package control

import "testing"

// Brief Step 1 tests, verbatim.

func TestAvoidScanAndTurn(t *testing.T) {
	cfg := Config{ObstacleDistThresholdMM: 350, ScanSettleMs: 250, AvoidCooldownMs: 300, TankTurnSpeedPct: 50, AvoidTurnMode: AvoidTurnTank, Turn45TimeoutMs: 2500, Turn90TimeoutMs: 3000, Turn180TimeoutMs: 4000}
	var st AvoidState
	in := AvoidInput{NowMs: 0, DistMM: 200, DistValid: true, Armed: true, CruiseThrottle: 50, Config: cfg}
	out := UpdateAvoid(&st, in)
	if st.Phase != AvoidStopping || out.Avoiding != true {
		t.Fatalf("phase=%d out=%+v", st.Phase, out)
	}
	in.NowMs = 100
	in.DistValid = false
	out = UpdateAvoid(&st, in)
	if st.Phase != AvoidScanSet || out.SonarAngle != 180 {
		t.Fatalf("phase=%d angle=%d", st.Phase, out.SonarAngle)
	}
	in.NowMs = 350
	UpdateAvoid(&st, in) // ScanSet -> ScanSettle
	if st.Phase != AvoidScanSettle {
		t.Fatalf("phase=%d", st.Phase)
	}
	in.NowMs = 600
	UpdateAvoid(&st, in) // ScanSettle -> ScanSample
	if st.Dists[0] != 999 {
		t.Fatalf("dist=%d", st.Dists[0])
	}
}

func TestAvoidTurnTimeFallback(t *testing.T) {
	cfg := Config{AvoidTurnMode: AvoidTurnTank, TankTurnSpeedPct: 50, Turn90TimeoutMs: 3000, AvoidCooldownMs: 300}
	st := AvoidState{Phase: AvoidTurn, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, PhaseStartMs: 0}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 3001, Armed: true, IMUOK: false, Config: cfg})
	if out.Left != 0 || out.Right != 0 {
		t.Fatalf("should stop at timeout: %+v", out)
	}
	if st.Phase != AvoidCooldown {
		t.Fatalf("phase=%d", st.Phase)
	}
}

func TestAvoidDisarmStopsTurn(t *testing.T) {
	st := AvoidState{Phase: AvoidTurn, PhaseStartMs: 0}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: false, Config: Config{}})
	if st.Phase != AvoidIdle || out.Left != 0 || out.Right != 0 {
		t.Fatalf("phase=%d out=%+v", st.Phase, out)
	}
}

// Additional avoidance coverage.

func avoidTestConfig() Config {
	return Config{
		ObstacleDistThresholdMM:   350,
		ScanSettleMs:              250,
		AvoidCooldownMs:           300,
		AvoidPrefer45HysteresisMM: 100,
		AvoidTurnMode:             AvoidTurnTank,
		TankTurnSpeedPct:          50,
		ArcTurnThrottlePct:        60,
		Turn45TimeoutMs:           2500,
		Turn90TimeoutMs:           3000,
		Turn180TimeoutMs:          4000,
		TurnToleranceCentiDeg:     500,
		YawSign:                   1,
	}
}

func TestAvoidIdleCruiseAndTrigger(t *testing.T) {
	cfg := avoidTestConfig()

	var st AvoidState
	out := UpdateAvoid(&st, AvoidInput{NowMs: 0, DistMM: 500, DistValid: true, Armed: true, CruiseThrottle: 40, Config: cfg})
	if out.Avoiding || out.Throttle != 40 || out.Left != 40 || out.Right != 40 || out.SonarAngle != 90 {
		t.Fatalf("idle out=%+v", out)
	}
	if st.Phase != AvoidIdle {
		t.Fatalf("idle phase=%d", st.Phase)
	}

	// Distance equal to the threshold is still passable.
	var eq AvoidState
	UpdateAvoid(&eq, AvoidInput{NowMs: 0, DistMM: 350, DistValid: true, Armed: true, Config: cfg})
	if eq.Phase != AvoidIdle {
		t.Fatalf("threshold phase=%d", eq.Phase)
	}

	// An invalid reading never triggers.
	var bad AvoidState
	UpdateAvoid(&bad, AvoidInput{NowMs: 0, DistMM: 10, DistValid: false, Armed: true, Config: cfg})
	if bad.Phase != AvoidIdle {
		t.Fatalf("invalid phase=%d", bad.Phase)
	}

	// Either IR sees an obstacle even when the sonar is quiet.
	var ir AvoidState
	UpdateAvoid(&ir, AvoidInput{NowMs: 0, DistValid: false, IRLeft: true, Armed: true, Config: cfg})
	if ir.Phase != AvoidStopping {
		t.Fatalf("ir phase=%d", ir.Phase)
	}
}

func TestAvoidScanSequenceAndChooseStraight(t *testing.T) {
	cfg := avoidTestConfig()
	dists := [4]int32{300, 400, 600, 800} // best is right-90 (index 3)
	st := AvoidState{Phase: AvoidStopping}
	in := AvoidInput{Armed: true, CruiseThrottle: 50, Config: cfg}

	var angles []int16
	var last int16 = -1
	var now int64
	for now = 0; now <= 5000 && st.Phase != AvoidTurn; now += 10 {
		idx := st.AngleIndex
		if idx >= len(dists) {
			idx = len(dists) - 1
		}
		in.NowMs = now
		in.DistMM = dists[idx]
		in.DistValid = true
		out := UpdateAvoid(&st, in)
		if out.SonarAngle != last {
			angles = append(angles, out.SonarAngle)
			last = out.SonarAngle
		}
	}
	if st.Phase != AvoidTurn {
		t.Fatalf("scan did not finish: phase=%d now=%d", st.Phase, now)
	}
	wantAngles := []int16{90, 180, 135, 45, 0, 90}
	if len(angles) != len(wantAngles) {
		t.Fatalf("angles=%v", angles)
	}
	for i := range wantAngles {
		if angles[i] != wantAngles[i] {
			t.Fatalf("angles=%v want %v", angles, wantAngles)
		}
	}
	if st.Dists != dists {
		t.Fatalf("dists=%v", st.Dists)
	}
	if st.TurnLeft || st.TargetCentiDeg != 9000 || st.TurnTimeoutMs != 3000 {
		t.Fatalf("turn=%+v", st)
	}
}

func TestAvoidChooseIRFusion(t *testing.T) {
	cfg := avoidTestConfig()

	// Left IR blocks both left scan sectors: turn right-45.
	left := AvoidState{Phase: AvoidChoose, Dists: [4]int32{999, 999, 999, 999}}
	UpdateAvoid(&left, AvoidInput{NowMs: 0, Armed: true, IRLeft: true, Config: cfg})
	if left.Phase != AvoidTurn || left.TurnLeft || left.TargetCentiDeg != 4500 || left.TurnTimeoutMs != 2500 {
		t.Fatalf("left ir: %+v", left)
	}

	// Right IR blocks both right scan sectors: turn left-90.
	right := AvoidState{Phase: AvoidChoose, Dists: [4]int32{999, 800, 999, 999}}
	UpdateAvoid(&right, AvoidInput{NowMs: 0, Armed: true, IRRight: true, Config: cfg})
	if right.Phase != AvoidTurn || !right.TurnLeft || right.TargetCentiDeg != 9000 || right.TurnTimeoutMs != 3000 {
		t.Fatalf("right ir: %+v", right)
	}

	// The fused left-90 sector is only marginally better than left-45, so
	// the normal 45-degree preference still applies.
	pref := AvoidState{Phase: AvoidChoose, Dists: [4]int32{999, 950, 999, 999}}
	UpdateAvoid(&pref, AvoidInput{NowMs: 0, Armed: true, IRRight: true, Config: cfg})
	if pref.Phase != AvoidTurn || !pref.TurnLeft || pref.TargetCentiDeg != 4500 {
		t.Fatalf("right ir prefer45: %+v", pref)
	}

	// Both IR blocked: every sector is zero, so the 180-degree rule applies.
	both := AvoidState{Phase: AvoidChoose, Dists: [4]int32{999, 999, 999, 999}}
	UpdateAvoid(&both, AvoidInput{NowMs: 0, Armed: true, IRLeft: true, IRRight: true, Config: cfg})
	if both.Phase != AvoidTurn || !both.TurnLeft || both.TargetCentiDeg != 18000 || both.TurnTimeoutMs != 4000 {
		t.Fatalf("both ir: %+v", both)
	}
}

func TestAvoidChoosePrefers45(t *testing.T) {
	cfg := avoidTestConfig()

	// Left-90 is best but left-45 is within the hysteresis: prefer 45.
	pref := AvoidState{Phase: AvoidChoose, Dists: [4]int32{500, 450, 100, 100}}
	UpdateAvoid(&pref, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if pref.Phase != AvoidTurn || !pref.TurnLeft || pref.TargetCentiDeg != 4500 {
		t.Fatalf("prefer45: %+v", pref)
	}

	// The 45-degree neighbour is farther than the hysteresis: keep 90.
	keep := AvoidState{Phase: AvoidChoose, Dists: [4]int32{500, 350, 100, 100}}
	UpdateAvoid(&keep, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if keep.Phase != AvoidTurn || !keep.TurnLeft || keep.TargetCentiDeg != 9000 {
		t.Fatalf("keep90: %+v", keep)
	}

	// Mirror image on the right side.
	right := AvoidState{Phase: AvoidChoose, Dists: [4]int32{100, 100, 450, 500}}
	UpdateAvoid(&right, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if right.Phase != AvoidTurn || right.TurnLeft || right.TargetCentiDeg != 4500 {
		t.Fatalf("right45: %+v", right)
	}
}

func TestAvoidAllBlockedTurns180(t *testing.T) {
	cfg := avoidTestConfig()

	st := AvoidState{Phase: AvoidChoose, Dists: [4]int32{100, 100, 100, 100}}
	UpdateAvoid(&st, AvoidInput{NowMs: 0, Armed: true, Config: cfg})
	if st.Phase != AvoidTurn || !st.TurnLeft || st.TargetCentiDeg != 18000 || st.TurnTimeoutMs != 4000 {
		t.Fatalf("default left: %+v", st)
	}

	// Only the right IR participates: turn right instead.
	ir := AvoidState{Phase: AvoidChoose, Dists: [4]int32{100, 100, 100, 100}}
	UpdateAvoid(&ir, AvoidInput{NowMs: 0, Armed: true, IRRight: true, Config: cfg})
	if ir.Phase != AvoidTurn || ir.TurnLeft || ir.TargetCentiDeg != 18000 || ir.TurnTimeoutMs != 4000 {
		t.Fatalf("right only: %+v", ir)
	}
}

func TestAvoidTankTurnOutput(t *testing.T) {
	cfg := avoidTestConfig()
	st := AvoidState{Phase: AvoidTurn, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if !out.Avoiding || out.Throttle != 0 || out.Turn != 0 || out.Steering != 0 {
		t.Fatalf("tank out=%+v", out)
	}
	if out.Left != -50 || out.Right != 50 {
		t.Fatalf("tank wheels l=%d r=%d", out.Left, out.Right)
	}

	st = AvoidState{Phase: AvoidTurn, TurnLeft: false, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if out.Left != 50 || out.Right != -50 {
		t.Fatalf("tank right wheels l=%d r=%d", out.Left, out.Right)
	}
}

func TestAvoidArcTurnOutput(t *testing.T) {
	cfg := avoidTestConfig()
	cfg.AvoidTurnMode = AvoidTurnArc

	st := AvoidState{Phase: AvoidTurn, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if out.Throttle != 60 || out.Turn != -100 || out.Steering != -100 || out.Left != 0 || out.Right != 60 {
		t.Fatalf("arc left out=%+v", out)
	}

	st = AvoidState{Phase: AvoidTurn, TurnLeft: false, TargetCentiDeg: 9000, TurnTimeoutMs: 3000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: true, Config: cfg})
	if out.Throttle != 60 || out.Turn != 100 || out.Steering != 100 || out.Left != 60 || out.Right != 0 {
		t.Fatalf("arc right out=%+v", out)
	}
}

func TestAvoidYawEndsTurn(t *testing.T) {
	cfg := avoidTestConfig()

	// Left turn with yaw increasing clockwise: -8500 centi-deg reaches the
	// 9000 target minus the 500 centi-deg tolerance.
	st := AvoidState{Phase: AvoidTurn, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, StartYaw: 1000}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 100, Armed: true, IMUOK: true, YawCentiDeg: 1000 - 8500, Config: cfg})
	if st.Phase != AvoidCooldown || out.Left != 0 || out.Right != 0 {
		t.Fatalf("yaw done phase=%d out=%+v", st.Phase, out)
	}

	// Not yet at the target: keep turning.
	st = AvoidState{Phase: AvoidTurn, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, StartYaw: 1000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 100, Armed: true, IMUOK: true, YawCentiDeg: 1000 - 4000, Config: cfg})
	if st.Phase != AvoidTurn || out.Left != -50 || out.Right != 50 {
		t.Fatalf("yaw mid phase=%d out=%+v", st.Phase, out)
	}

	// A negative YawSign flips the direction convention for a right turn.
	cfg.YawSign = -1
	st = AvoidState{Phase: AvoidTurn, TurnLeft: false, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, StartYaw: 1000}
	out = UpdateAvoid(&st, AvoidInput{NowMs: 100, Armed: true, IMUOK: true, YawCentiDeg: 1000 - 9000, Config: cfg})
	if st.Phase != AvoidCooldown || out.Left != 0 || out.Right != 0 {
		t.Fatalf("yaw inverted phase=%d out=%+v", st.Phase, out)
	}
}

func TestAvoidCooldownReturnsToIdle(t *testing.T) {
	cfg := avoidTestConfig()
	st := AvoidState{Phase: AvoidCooldown, CooldownStartMs: 1000, PhaseStartMs: 1000}

	out := UpdateAvoid(&st, AvoidInput{NowMs: 1299, Armed: true, CruiseThrottle: 40, Config: cfg})
	if st.Phase != AvoidCooldown || !out.Avoiding || out.Left != 0 || out.Right != 0 {
		t.Fatalf("cooldown phase=%d out=%+v", st.Phase, out)
	}

	out = UpdateAvoid(&st, AvoidInput{NowMs: 1300, Armed: true, DistMM: 999, DistValid: true, CruiseThrottle: 40, Config: cfg})
	if st.Phase != AvoidIdle || out.Avoiding || out.Left != 0 || out.Right != 0 {
		t.Fatalf("cooldown end phase=%d out=%+v", st.Phase, out)
	}

	out = UpdateAvoid(&st, AvoidInput{NowMs: 1310, Armed: true, DistMM: 999, DistValid: true, CruiseThrottle: 40, Config: cfg})
	if st.Phase != AvoidIdle || out.Avoiding || out.Throttle != 40 || out.Left != 40 || out.Right != 40 {
		t.Fatalf("resume phase=%d out=%+v", st.Phase, out)
	}
}

func TestAvoidDisarmResetsEverything(t *testing.T) {
	st := AvoidState{
		Phase:          AvoidTurn,
		AngleIndex:     3,
		Dists:          [4]int32{1, 2, 3, 4},
		TurnLeft:       true,
		TargetCentiDeg: 18000,
		TurnTimeoutMs:  4000,
		PhaseStartMs:   10,
		StartYaw:       1234,
	}
	out := UpdateAvoid(&st, AvoidInput{NowMs: 20, Armed: false, Config: avoidTestConfig()})
	if st != (AvoidState{}) || out.Avoiding || out.Throttle != 0 || out.Turn != 0 ||
		out.Left != 0 || out.Right != 0 || out.Steering != 0 {
		t.Fatalf("disarm state=%+v out=%+v", st, out)
	}
	if out.SonarAngle != sonarCenterDeg {
		t.Fatalf("disarm sonar=%d", out.SonarAngle)
	}
}

func TestResetAvoid(t *testing.T) {
	st := AvoidState{Phase: AvoidCooldown, CooldownStartMs: 50}
	ResetAvoid(&st)
	if st != (AvoidState{}) {
		t.Fatalf("reset=%+v", st)
	}
}
