package control

import "testing"

func TestAvoidScanSettleAlignsWithMutePlusThreeSonarPeriods(t *testing.T) {
	cfg := AvoidConfig{
		ObstacleDistThresholdMM: 350,
		SonarValidWindowMs:      200,
		SonarPeriodMs:           60,
		SonarMuteBaseMs:         20,
		SonarMuteMsPerDeg:       2,
		SonarMuteMaxMs:          220,
		ScanSettleMs:            250,
		CooldownMs:              300,
		TankTurnSpeedPct:        45,
		Turn45TimeoutMs:         1500,
		Turn90TimeoutMs:         2000,
		Turn180TimeoutMs:        3000,
		TurnToleranceCentiDeg:   150,
		YawSign:                 1,
	}
	// 90° -> 180° 跨角 90°：muteMs = 20 + 90*2 = 200ms；3*60 = 180ms -> 须至少等待 380ms（而非旧 250ms）
	if got := avoidScanSettleWaitMs(&cfg, 90, 180); got != 380 {
		t.Fatalf("avoidScanSettleWaitMs(90->180) = %d, want 380", got)
	}
	// 180° -> 135° 跨角 45°：muteMs = 20 + 45*2 = 110ms；+180ms = 290ms
	if got := avoidScanSettleWaitMs(&cfg, 180, 135); got != 290 {
		t.Fatalf("avoidScanSettleWaitMs(180->135) = %d, want 290", got)
	}
	// 验证状态机在 370ms 时仍停留 AVOID_SCAN_SETTLE，到 380ms 才采样推进
	var st AvoidState
	ResetAvoid(&st)
	in := AvoidInput{
		NowMs: 0, DistMM: 200, DistValid: true, Armed: true, CruiseThrottle: 50, Config: &cfg,
	}
	UpdateAvoid(&st, in) // Idle -> Stopping
	in.NowMs = 100
	UpdateAvoid(&st, in) // Stopping -> ScanSet (0: 180°)
	in.NowMs = 110
	UpdateAvoid(&st, in) // ScanSet -> ScanSettle (SettleWaitMs=380)
	if st.Phase != AVOID_SCAN_SETTLE || st.SettleWaitMs != 380 {
		t.Fatalf("expected AVOID_SCAN_SETTLE wait=380, got phase=%v wait=%d", st.Phase, st.SettleWaitMs)
	}
	in.DistMM = 800
	in.NowMs = 110 + 370
	UpdateAvoid(&st, in)
	if st.Phase != AVOID_SCAN_SETTLE {
		t.Fatalf("sampled too early at 370ms: phase=%v", st.Phase)
	}
	in.NowMs = 110 + 380
	UpdateAvoid(&st, in)
	if st.Phase != AVOID_SCAN_SAMPLE || st.Dists[0] != 800 {
		t.Fatalf("expected sample at 380ms: phase=%v dist0=%d", st.Phase, st.Dists[0])
	}
}

func TestControlHotPathZeroAllocs(t *testing.T) {
	cfg := testCarConfig(1)
	cfg.Speed.Enabled = true
	st := NewState(&cfg)
	st.Level = 50
	Arm(&st)

	var tick uint32
	in := Inputs{
		PS2:         PS2Input{Attempted: true, Present: true, LY: 60, LX: 25, RX: -30},
		Line:        [5]bool{false, true, true, false, false},
		SonarMM:     900,
		SonarValid:  true,
		IMUOK:       true,
		YawCentiDeg: 120,
		EncDeltaL:   150,
		EncDeltaR:   150,
	}

	modes := []Mode{MODE_RC, MODE_AUTO_LINE, MODE_AUTO_AVOID, MODE_OFFBOARD}
	for _, m := range modes {
		SetMode(&st, &cfg, m, tick*10)
		Arm(&st)
		st.Level = 50
		in.Host = HostInput{DriveSet: true, Throttle: 40, Turn: 15, LastDriveMs: tick * 10, HasDriveMs: true}
		allocs := testing.AllocsPerRun(200, func() {
			tick++
			now := tick * 10
			in.NowMs = now
			in.EncValid = tick%5 == 0
			in.SpeedTick = in.EncValid
			in.Host.LastDriveMs = now
			_ = UpdateWithCaps(&st, &in, &cfg, cfg.Caps, now)
		})
		if allocs != 0 {
			t.Fatalf("mode=%v hot path allocs = %v, want 0", m, allocs)
		}
	}

	// 闭环 TurnAngle 热路径零分配验证
	SetMode(&st, &cfg, MODE_OFFBOARD, tick*10)
	Arm(&st)
	startNow := tick * 10
	in.Host = HostInput{
		LastDriveMs: startNow,
		HasDriveMs:  true,
		Maneuver: ManeuverReq{
			Kind:          MANEUVER_KIND_TURN_ANGLE,
			DeltaCentiDeg: 9000,
			MaxSpeedPct:   45,
			TimeoutMs:     5000,
		},
	}
	UpdateWithCaps(&st, &in, &cfg, cfg.Caps, startNow)
	in.Host.Maneuver = ManeuverReq{}
	allocs := testing.AllocsPerRun(100, func() {
		tick++
		now := tick * 10
		in.NowMs = now
		in.Host.LastDriveMs = now
		in.YawCentiDeg += 20
		_ = UpdateWithCaps(&st, &in, &cfg, cfg.Caps, now)
	})
	if allocs != 0 {
		t.Fatalf("TurnAngle hot path allocs = %v, want 0", allocs)
	}
}
