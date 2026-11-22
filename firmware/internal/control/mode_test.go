package control

import "testing"

// Brief Step 1 tests, verbatim.

func TestManualLevelAndTurn(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, SteeringGainPct: 100, IRThrottleLimit: 30, Servo: ServoConfig{}}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, RY: 90, LX: 100, LY: 0}, NowMs: 0}
	st.Level = 50
	f := Update(&st, in, cfg, 0)
	if f.Throttle != 45 || f.Turn != 100 {
		t.Fatalf("throttle=%d turn=%d", f.Throttle, f.Turn)
	}
}

func TestTrackerLineLeftTurnsLeft(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, TrackerKp: 300, TrackerKd: 0, TrackerLostLineMs: 200, LostLinePolicy: LostLineSearchThenStop}
	st := NewState(cfg)
	st.Mode = ModeTracker
	st.Armed = true
	st.Level = 50
	in := Inputs{NowMs: 0, Line: [5]bool{true, false, false, false, false}, PS2: PS2Input{Attempted: true, Present: true}}
	f := Update(&st, in, cfg, 0)
	if f.Turn >= 0 {
		t.Fatalf("turn=%d", f.Turn)
	}
}

func TestSafetyGate(t *testing.T) {
	st := NewState(Config{MaxLevel: 90})
	f := ApplySafety(&st, DriveFrame{Left: 80, Right: 80, Throttle: 80, Steering: 50})
	if f.Left != 0 || f.Right != 0 || f.Throttle != 0 || f.Steering != 0 {
		t.Fatalf("%+v", f)
	}
}

// Brief Step 3 tests, verbatim.

func TestUpdateSafetyPS2LossStopsTracker(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.Mode = ModeTracker
	st.Armed = true
	st.PS2EverConnected = true
	st.Level = 50
	in := Inputs{NowMs: 0, PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		Update(&st, in, cfg, int64(i*50))
	}
	f := Update(&st, Inputs{NowMs: 200, Line: [5]bool{true, false, false, false, false}, PS2: PS2Input{Attempted: true, Present: false}}, cfg, 200)
	if st.Armed || f.Left != 0 || f.Right != 0 {
		t.Fatalf("armed=%v frame=%+v", st.Armed, f)
	}
}

func TestUpdateSELECTStops(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{NowMs: 0, PS2: PS2Input{Attempted: true, Present: true, Buttons: 0x0001}}
	Update(&st, in, cfg, 0)
	if st.Armed {
		t.Fatal("SELECT should disarm")
	}
}

// Manual mode.

func TestManualGainAndIRClamp(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, SteeringGainPct: 50, IRThrottleLimit: 30}
	st := NewState(cfg)
	st.Armed = true
	st.Level = 90

	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, RY: 90, LX: 100, LY: -90}, IRLeft: true}
	f := Update(&st, in, cfg, 0)
	if f.Throttle != 30 {
		t.Fatalf("IR must clamp forward throttle to 30, got %d", f.Throttle)
	}
	if f.Turn != 50 {
		t.Fatalf("turn=%d, want LX*SteeringGainPct/100=50", f.Turn)
	}
	if f.Steering != 50 {
		t.Fatalf("steering=%d, want 50", f.Steering)
	}
	if f.SonarAngle != 9 {
		t.Fatalf("sonar angle=%d, want 9 for LY=-90", f.SonarAngle)
	}
	if f.Flags&FlagObstacle == 0 {
		t.Fatal("IR trigger should set FlagObstacle")
	}

	// Reverse is not limited by the front IR sensors.
	in.IRLeft = false
	in.IRRight = true
	in.PS2.RY = -90
	in.PS2.LX = 0
	f = Update(&st, in, cfg, 10)
	if f.Throttle != -81 {
		t.Fatalf("reverse throttle=%d, want -81", f.Throttle)
	}
}

func TestManualSonarAngleMapping(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, SteeringGainPct: 100}
	cases := []struct {
		ly   int16
		want int16
	}{
		{-100, 0},
		{-90, 9},
		{0, 90},
		{90, 171},
		{100, 180},
	}
	for _, c := range cases {
		st := NewState(cfg)
		st.Armed = true
		in := Inputs{PS2: PS2Input{Attempted: true, Present: true, LY: c.ly}}
		f := Update(&st, in, cfg, 0)
		if f.SonarAngle != c.want {
			t.Errorf("LY=%d angle=%d, want %d", c.ly, f.SonarAngle, c.want)
		}
	}
}

// Tracker mode.

func TestTrackerLostLineSearchThenStop(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, TrackerKp: 300, TrackerLostLineMs: 200, LostLinePolicy: LostLineSearchThenStop}
	st := NewState(cfg)
	st.Mode = ModeTracker
	st.Armed = true
	st.Level = 50
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 25 || f.Left != 25 || f.Right != 25 {
		t.Fatalf("search should run at level/2: %+v", f)
	}
	if st.Line.Active || f.Flags&FlagLineActive != 0 {
		t.Fatalf("lost line must not be active: %+v", st.Line)
	}
	if f.SonarAngle != 90 {
		t.Fatalf("tracker sonar angle=%d, want 90", f.SonarAngle)
	}

	f = Update(&st, in, cfg, 250)
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 || f.Turn != 0 || f.Steering != 0 {
		t.Fatalf("lost line past window must stop: %+v", f)
	}
	if !st.Armed || st.Failsafe {
		t.Fatalf("tracker stop must not disarm: %+v", st.Safety)
	}

	// Seeing the line again recovers.
	in.Line = [5]bool{false, false, true, false, false}
	f = Update(&st, in, cfg, 260)
	if f.Throttle != 50 || f.Left != 50 || f.Right != 50 {
		t.Fatalf("recovery throttle=%d wheels=%d/%d", f.Throttle, f.Left, f.Right)
	}
	if f.Flags&FlagLineActive == 0 {
		t.Fatal("active line should set FlagLineActive")
	}
}

func TestTrackerLostLineContinue(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, TrackerKp: 300, TrackerLostLineMs: 200, LostLinePolicy: LostLineContinue}
	st := NewState(cfg)
	st.Mode = ModeTracker
	st.Armed = true
	st.Level = 50
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	Update(&st, in, cfg, 0)
	f := Update(&st, in, cfg, 250)
	if f.Throttle != 25 || f.Left != 25 {
		t.Fatalf("continue policy must keep searching: %+v", f)
	}
}

func TestTrackerLostLineStopIsImmediate(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, TrackerKp: 300, TrackerLostLineMs: 200, LostLinePolicy: LostLineStop}
	st := NewState(cfg)
	st.Mode = ModeTracker
	st.Armed = true
	st.Level = 50
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 {
		t.Fatalf("stop policy must stop as soon as the line is lost: %+v", f)
	}
}

// Auto mode.

func TestAutoCruiseAndAvoid(t *testing.T) {
	cfg := Config{
		Chassis: ChassisAckermann, MaxLevel: 90, AllowAuto: true,
		ObstacleDistThresholdMM: 350, ScanSettleMs: 250, AvoidCooldownMs: 300,
		TankTurnSpeedPct: 50, AvoidTurnMode: AvoidTurnTank,
		Turn45TimeoutMs: 2500, Turn90TimeoutMs: 3000, Turn180TimeoutMs: 4000,
		TurnToleranceCentiDeg: 500,
	}
	st := NewState(cfg)
	st.Mode = ModeAuto
	st.Armed = true
	st.Level = 60
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 60 || f.Left != 60 || f.Right != 60 {
		t.Fatalf("auto cruise should run at level: %+v", f)
	}
	if f.SonarAngle != 90 {
		t.Fatalf("auto idle sonar angle=%d, want 90", f.SonarAngle)
	}
	if f.Flags&FlagAvoiding != 0 || f.Flags&FlagObstacle != 0 {
		t.Fatalf("unexpected flags %08b", f.Flags)
	}

	in.IRLeft = true
	f = Update(&st, in, cfg, 10)
	if st.Avoid.Phase != AvoidStopping {
		t.Fatalf("IR must trigger avoidance, phase=%d", st.Avoid.Phase)
	}
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 {
		t.Fatalf("avoidance must own the wheels: %+v", f)
	}
	if f.Flags&FlagAvoiding == 0 || f.Flags&FlagObstacle == 0 {
		t.Fatalf("flags=%08b, want avoiding+obstacle", f.Flags)
	}
	if f.SonarAngle != 90 {
		t.Fatalf("stopping sonar angle=%d, want 90", f.SonarAngle)
	}
}

func TestAutoDisarmedStops(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, AllowAuto: true, ObstacleDistThresholdMM: 350}
	st := NewState(cfg)
	st.Mode = ModeAuto
	st.Level = 60 // deliberately not armed
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	f := Update(&st, in, cfg, 0)
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 {
		t.Fatalf("disarmed auto must stop: %+v", f)
	}
	if st.Avoid.Phase != AvoidIdle {
		t.Fatalf("disarmed auto must reset the FSM, phase=%d", st.Avoid.Phase)
	}
}

func TestUpdateAutoDisarmOnPS2Loss(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, AllowAuto: true, StopOnLinkLoss: true, ObstacleDistThresholdMM: 350}
	st := NewState(cfg)
	st.Mode = ModeAuto
	st.Armed = true
	st.PS2EverConnected = true
	st.Level = 50
	bad := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		Update(&st, bad, cfg, int64(i*50))
	}
	f := Update(&st, Inputs{NowMs: 200, IRLeft: true, PS2: PS2Input{Attempted: true, Present: false}}, cfg, 200)
	if st.Armed || !st.Failsafe || st.Reason != FailsafePS2Lost {
		t.Fatalf("auto PS2 loss state=%+v", st.Safety)
	}
	if f.Throttle != 0 || f.Left != 0 || f.Right != 0 || f.Turn != 0 || f.Steering != 0 {
		t.Fatalf("auto PS2 loss must stop: %+v", f)
	}
	if st.Avoid.Phase != AvoidIdle {
		t.Fatalf("auto PS2 loss must reset the FSM, phase=%d", st.Avoid.Phase)
	}
}

// Link mode.

func TestLinkDriveAndWheel(t *testing.T) {
	cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = ModeLink
	st.Armed = true

	in := Inputs{Host: HostInput{DriveSet: true, Throttle: 50, Turn: 10}}
	f := Update(&st, in, cfg, 0)
	if f.Throttle != 50 || f.Turn != 10 || f.Steering != 10 {
		t.Fatalf("link drive: %+v", f)
	}
	if f.Left != 50 || f.Right != 45 {
		t.Fatalf("link drive wheels=%d/%d, want 50/45", f.Left, f.Right)
	}
	if f.SonarAngle != -1 {
		t.Fatalf("link sonar angle=%d, want -1 (no change)", f.SonarAngle)
	}

	in.Host = HostInput{WheelSet: true, Left: 20, Right: -20}
	f = Update(&st, in, cfg, 10)
	if f.Left != 20 || f.Right != -20 || f.Throttle != 0 || f.Turn != 0 {
		t.Fatalf("link wheel: %+v", f)
	}

	in.Host = HostInput{}
	f = Update(&st, in, cfg, 20)
	if f.Throttle != 0 || f.Turn != 0 || f.Left != 0 || f.Right != 0 || f.Steering != 0 {
		t.Fatalf("link without a command must stop: %+v", f)
	}
}

func TestLinkStartIgnored(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = ModeLink
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BtnStart}}
	Update(&st, in, cfg, 0)
	if st.Mode != ModeLink || !st.Armed {
		t.Fatalf("START must be ignored in Link: mode=%d armed=%v", st.Mode, st.Armed)
	}
}

func TestLinkModeKeyExits(t *testing.T) {
	cases := []struct {
		name      string
		key       uint16
		allowAuto bool
		want      Mode
	}{
		{"L1 to manual", BtnL1, false, ModeManual},
		{"L2 to tracker", BtnL2, false, ModeTracker},
		{"square to auto", BtnSquare, true, ModeAuto},
		{"square without auto falls back", BtnSquare, false, ModeManual},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			cfg := Config{MaxLevel: 90, AllowAuto: c.allowAuto}
			st := NewState(cfg)
			st.Mode = ModeLink
			st.Armed = true
			st.LinkStartMs = 0
			in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: c.key}}
			Update(&st, in, cfg, 0)
			if st.Mode != c.want || st.Armed {
				t.Fatalf("mode=%d armed=%v, want mode=%d disarmed", st.Mode, st.Armed, c.want)
			}
		})
	}
}

func TestLinkSelectExitsAndStops(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = ModeLink
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Buttons: BtnSelect}}
	f := Update(&st, in, cfg, 0)
	if st.Mode != ModeManual {
		t.Fatalf("SELECT must exit Link, mode=%d", st.Mode)
	}
	if st.Armed || !st.Failsafe || st.Reason != FailsafeDisarmed {
		t.Fatalf("SELECT must latch Disarmed: %+v", st.Safety)
	}
	if f.Left != 0 || f.Right != 0 || f.Throttle != 0 {
		t.Fatalf("SELECT frame not stopped: %+v", f)
	}
}

// Buttons, mode arbitration, and level.

func TestStartClearsFailsafeAndArms(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	reasons := []FailsafeReason{FailsafeDisarmed, FailsafePS2Lost, FailsafeLinkLost, FailsafeProtocol}
	for _, reason := range reasons {
		st := NewState(cfg)
		st.Failsafe = true
		st.Reason = reason
		// Attempted=false isolates the START rule from UpdateSafety, which is
		// allowed to clear PS2Lost on a successful read by itself.
		in := Inputs{PS2: PS2Input{Present: true, Pressed: BtnStart}}
		Update(&st, in, cfg, 0)
		if !st.Armed || st.Failsafe || st.Reason != FailsafeNone {
			t.Fatalf("reason %d: START did not arm/clear: %+v", reason, st.Safety)
		}
	}
}

func TestStartTogglesOff(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BtnStart}}
	Update(&st, in, cfg, 0)
	if st.Armed {
		t.Fatal("START while armed should disarm")
	}
}

func TestModeSwitchDisarms(t *testing.T) {
	cases := []struct {
		name string
		from Mode
		key  uint16
		want Mode
	}{
		{"manual to tracker", ModeManual, BtnL2, ModeTracker},
		{"tracker to manual", ModeTracker, BtnL1, ModeManual},
		{"manual to auto", ModeManual, BtnSquare, ModeAuto},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			cfg := Config{MaxLevel: 90, AllowAuto: true}
			st := NewState(cfg)
			st.Mode = c.from
			st.Armed = true
			st.Level = 50
			in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: c.key}}
			f := Update(&st, in, cfg, 0)
			if st.Mode != c.want {
				t.Fatalf("mode=%d, want %d", st.Mode, c.want)
			}
			if st.Armed {
				t.Fatal("mode switch must disarm")
			}
			if f.Flags&FlagModeChanged == 0 {
				t.Fatalf("mode change flag missing: %08b", f.Flags)
			}
			if f.Throttle != 0 || f.Left != 0 || f.Right != 0 || f.Steering != 0 {
				t.Fatalf("safety gate must zero the switch tick: %+v", f)
			}
		})
	}
}

func TestModeSwitchWinsOverSimultaneousStart(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BtnStart | BtnL2}}
	Update(&st, in, cfg, 0)
	if st.Mode != ModeTracker || st.Armed {
		t.Fatalf("mode=%d armed=%v; switch must win and leave the car disarmed", st.Mode, st.Armed)
	}
}

func TestSquareRequiresAllowAuto(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true, Pressed: BtnSquare}}
	Update(&st, in, cfg, 0)
	if st.Mode != ModeManual {
		t.Fatalf("Square without AllowAuto changed mode to %d", st.Mode)
	}
	if !st.Armed {
		t.Fatal("ignored Square must not disarm")
	}
}

func TestLevelButtons(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}

	press := func(key uint16, nowMs int64) {
		in.PS2.Pressed = key
		Update(&st, in, cfg, nowMs)
		in.PS2.Pressed = 0
	}

	press(BtnTriangle, 0)
	if st.Level != 10 {
		t.Fatalf("level=%d, want 10", st.Level)
	}
	press(BtnTriangle, 10)
	if st.Level != 20 {
		t.Fatalf("level=%d, want 20", st.Level)
	}
	press(BtnCross, 20)
	if st.Level != 10 {
		t.Fatalf("level=%d, want 10", st.Level)
	}
	press(BtnR1, 30)
	if st.Level != 0 {
		t.Fatalf("level=%d, want 0 after R1", st.Level)
	}

	st.Level = 90
	press(BtnTriangle, 40)
	if st.Level != 90 {
		t.Fatalf("level=%d, want clamp at MaxLevel 90", st.Level)
	}
	press(BtnCross, 50)
	if st.Level != 80 {
		t.Fatalf("level=%d, want 80", st.Level)
	}
	press(BtnR2, 60)
	if st.Level != 0 {
		t.Fatalf("level=%d, want 0 after R2", st.Level)
	}
}

func TestUnknownModeFallsBackToManual(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Mode = Mode(9)
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	f := Update(&st, in, cfg, 0)
	if st.Mode != ModeManual || st.Armed {
		t.Fatalf("mode=%d armed=%v", st.Mode, st.Armed)
	}
	if f.Mode != ModeManual || f.Flags&FlagModeChanged == 0 {
		t.Fatalf("frame mode=%d flags=%08b", f.Mode, f.Flags)
	}
}
