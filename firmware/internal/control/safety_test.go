package control

import "testing"

// Brief Step 3 tests, verbatim.

func TestPS2LossDisarms(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Armed = true
	in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, in, cfg, int64(i*50))
	}
	if st.Armed || !st.Safety.Failsafe || st.Safety.Reason != FailsafePS2Lost {
		t.Fatalf("state=%+v", st.Safety)
	}
}

func TestBootNoPS2IsNotFailsafe(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, in, cfg, int64(i*50))
	}
	if st.Safety.Failsafe || st.Armed {
		t.Fatalf("state=%+v", st.Safety)
	}
}

func TestHostAllows(t *testing.T) {
	st := NewState(Config{MaxLevel: 90})
	if !HostAllows(&st, PermRead) || !HostAllows(&st, PermStop) {
		t.Fatal("read/stop")
	}
	if HostAllows(&st, PermDrive) {
		t.Fatal("drive disarmed")
	}
	st.Armed = true
	if HostAllows(&st, PermTune) {
		t.Fatal("tune armed")
	}
	st.Mode = ModeLink
	if !HostAllows(&st, PermDrive) || !HostAllows(&st, PermTune) {
		t.Fatal("link")
	}
}

// Additional safety/permission coverage.

func TestPS2SuccessMarksConnectedAndResetsCount(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	bad := Inputs{PS2: PS2Input{Attempted: true}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, bad, cfg, int64(i*50))
	}
	if st.Failsafe || st.PS2EverConnected {
		t.Fatalf("boot no-PS2 state=%+v", st.Safety)
	}

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 200)
	if !st.PS2EverConnected || !st.PS2OK || st.PS2FailCount != 0 {
		t.Fatalf("after success state=%+v count=%d", st.Safety, st.PS2FailCount)
	}
}

func TestPS2SuccessClearsLostButKeepsDisarmed(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Armed = true
	bad := Inputs{PS2: PS2Input{Attempted: true}}
	for i := 0; i < 3; i++ {
		UpdateSafety(&st, bad, cfg, int64(i*50))
	}
	if !st.Failsafe || st.Armed {
		t.Fatalf("state=%+v", st.Safety)
	}

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 200)
	if st.Failsafe || st.Reason != FailsafeNone {
		t.Fatalf("failsafe not cleared: %+v", st.Safety)
	}
	if st.Armed {
		t.Fatal("PS2 recovery must not auto-arm")
	}
}

func TestPS2SuccessKeepsOtherFailsafe(t *testing.T) {
	cfg := Config{MaxLevel: 90}
	st := NewState(cfg)
	st.Failsafe = true
	st.Reason = FailsafeDisarmed

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 0)
	if !st.Failsafe || st.Reason != FailsafeDisarmed {
		t.Fatalf("non-PS2 failsafe cleared: %+v", st.Safety)
	}
}

func TestPS2TwoFailuresThenSuccessDoesNotLatch(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Armed = true
	bad := Inputs{PS2: PS2Input{Attempted: true}}
	UpdateSafety(&st, bad, cfg, 0)
	UpdateSafety(&st, bad, cfg, 50)
	if st.Failsafe {
		t.Fatalf("latched too early: %+v", st.Safety)
	}

	good := Inputs{PS2: PS2Input{Attempted: true, Present: true}}
	UpdateSafety(&st, good, cfg, 100)
	if st.Failsafe || st.PS2FailCount != 0 || !st.Armed {
		t.Fatalf("state=%+v count=%d", st.Safety, st.PS2FailCount)
	}
}

func TestLinkIgnoresPS2(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true, AllowLink: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	st.PS2EverConnected = true
	SetMode(&st, cfg, ModeLink, 0)
	st.Armed = true

	in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
	for i := 1; i <= 3; i++ {
		UpdateSafety(&st, in, cfg, int64(i*50))
	}
	if st.Mode != ModeLink || !st.Armed || st.Failsafe {
		t.Fatalf("link state=%+v", st.Safety)
	}
	if st.PS2FailCount != 0 {
		t.Fatalf("PS2 failures counted in Link: %d", st.PS2FailCount)
	}
}

func TestLinkTimeoutStopsAndExits(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true, AllowLink: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	st.PID = NewPID(1000, 1000, 0, 100000)
	SetMode(&st, cfg, ModeLink, 1000)
	st.Armed = true
	st.PID.ComputeError(100)
	st.Line = LineState{LastError: 200, Lost: true, LostSinceMs: 5, Active: true}
	st.Avoid = AvoidState{Phase: AvoidTurn, AngleIndex: 2}

	in := Inputs{Host: HostInput{LastDriveMs: 0}}
	UpdateSafety(&st, in, cfg, 1400) // 400ms since LinkStartMs
	if st.Mode != ModeLink || !st.Armed || st.Failsafe {
		t.Fatalf("premature timeout: mode=%d state=%+v", st.Mode, st.Safety)
	}

	UpdateSafety(&st, in, cfg, 1600) // 600ms since LinkStartMs
	if st.Mode != ModeManual || st.Armed || !st.Failsafe || st.Reason != FailsafeLinkLost {
		t.Fatalf("timeout mode=%d state=%+v", st.Mode, st.Safety)
	}
	if st.Line != (LineState{}) || st.Avoid != (AvoidState{}) {
		t.Fatalf("tracker/avoid not reset: %+v %+v", st.Line, st.Avoid)
	}
	if got := st.PID.ComputeError(0); got != 0 {
		t.Fatalf("PID not reset: %d", got)
	}
}

func TestLinkTimeoutUsesHostOrLinkStart(t *testing.T) {
	cfg := Config{MaxLevel: 90, StopOnLinkLoss: true, AllowLink: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	SetMode(&st, cfg, ModeLink, 0)
	st.Armed = true

	in := Inputs{Host: HostInput{LastDriveMs: 300}}
	UpdateSafety(&st, in, cfg, 700) // 400ms since host drive
	if st.Mode != ModeLink || !st.Armed {
		t.Fatalf("premature timeout: mode=%d state=%+v", st.Mode, st.Safety)
	}

	UpdateSafety(&st, in, cfg, 900) // 600ms since host drive
	if st.Mode != ModeManual || st.Armed || st.Reason != FailsafeLinkLost {
		t.Fatalf("timeout mode=%d state=%+v", st.Mode, st.Safety)
	}
}

func TestStop(t *testing.T) {
	cfg := Config{MaxLevel: 90, AllowLink: true, LinkTimeoutMs: 500}
	st := NewState(cfg)
	st.Mode = ModeTracker
	st.Armed = true

	Stop(&st, 123)
	if st.Armed || !st.Failsafe || st.Reason != FailsafeDisarmed {
		t.Fatalf("state=%+v", st.Safety)
	}
	if st.Mode != ModeTracker {
		t.Fatalf("mode changed to %d", st.Mode)
	}

	link := NewState(cfg)
	SetMode(&link, cfg, ModeLink, 100)
	link.Armed = true
	Stop(&link, 200)
	if link.Mode != ModeLink || link.Armed || !link.Failsafe {
		t.Fatalf("link stop mode=%d state=%+v", link.Mode, link.Safety)
	}
	// Stop in Link refreshes the link-loss grace window so the host can send
	// SetReady again.
	UpdateSafety(&link, Inputs{Host: HostInput{LastDriveMs: 0}}, cfg, 650)
	if link.Mode != ModeLink || link.Reason != FailsafeDisarmed {
		t.Fatalf("stop grace lost: mode=%d state=%+v", link.Mode, link.Safety)
	}
}

func TestSetModeResetsAndFallsBack(t *testing.T) {
	cfg := Config{MaxLevel: 90} // AllowAuto and AllowLink are false
	st := NewState(cfg)
	st.Mode = ModeTracker
	st.Armed = true
	st.PID = NewPID(1000, 1000, 0, 100000)
	st.PID.ComputeError(100)
	st.Line = LineState{LastError: 200, Lost: true, LostSinceMs: 5, Active: true}
	st.Avoid = AvoidState{Phase: AvoidTurn, AngleIndex: 2}

	SetMode(&st, cfg, ModeAuto, 100)
	if st.Mode != ModeManual {
		t.Fatalf("disallowed auto mode=%d", st.Mode)
	}
	if st.Armed {
		t.Fatal("SetMode must disarm")
	}
	if st.Line != (LineState{}) || st.Avoid != (AvoidState{}) {
		t.Fatalf("line/avoid not reset: %+v %+v", st.Line, st.Avoid)
	}
	if got := st.PID.ComputeError(0); got != 0 {
		t.Fatalf("PID not reset: %d", got)
	}

	cfg.AllowAuto = true
	SetMode(&st, cfg, ModeAuto, 100)
	if st.Mode != ModeAuto {
		t.Fatalf("allowed auto mode=%d", st.Mode)
	}

	failsafe := NewState(cfg)
	failsafe.Failsafe = true
	failsafe.Reason = FailsafePS2Lost
	SetMode(&failsafe, cfg, ModeLink, 100)
	if failsafe.Mode != ModeManual {
		t.Fatalf("disallowed link mode=%d", failsafe.Mode)
	}
	if !failsafe.Failsafe || failsafe.Reason != FailsafePS2Lost {
		t.Fatalf("fallback cleared failsafe: %+v", failsafe.Safety)
	}

	SetMode(&st, cfg, Mode(99), 100)
	if st.Mode != ModeManual {
		t.Fatalf("invalid mode=%d", st.Mode)
	}
}

func TestSetModeLinkEntryAndExit(t *testing.T) {
	cfg := Config{MaxLevel: 90, AllowLink: true}
	st := NewState(cfg)
	st.PS2EverConnected = true
	st.Failsafe = true
	st.Reason = FailsafePS2Lost
	st.Armed = true
	st.PS2FailCount = 3

	SetMode(&st, cfg, ModeLink, 1000)
	if st.Mode != ModeLink {
		t.Fatalf("mode=%d", st.Mode)
	}
	if st.Armed {
		t.Fatal("entering Link must stay disarmed")
	}
	if st.Failsafe || st.Reason != FailsafeNone {
		t.Fatalf("failsafe not cleared: %+v", st.Safety)
	}
	if st.LinkStartMs != 1000 {
		t.Fatalf("LinkStartMs=%d", st.LinkStartMs)
	}
	if st.PS2FailCount != 0 {
		t.Fatalf("PS2FailCount=%d", st.PS2FailCount)
	}

	st.Armed = true
	SetMode(&st, cfg, ModeTracker, 2000)
	if st.Mode != ModeTracker || st.Armed {
		t.Fatalf("exit link mode=%d armed=%v", st.Mode, st.Armed)
	}
}

func TestHostAllowsTable(t *testing.T) {
	cfg := Config{MaxLevel: 90}

	st := NewState(cfg)
	if !HostAllows(&st, PermTune) {
		t.Fatal("tune disarmed non-Link should be allowed")
	}

	st.Armed = true
	if !HostAllows(&st, PermRead) || !HostAllows(&st, PermStop) {
		t.Fatal("read/stop must always be allowed")
	}
	if HostAllows(&st, PermTune) {
		t.Fatal("tune armed non-Link must be rejected")
	}
	if HostAllows(&st, PermDrive) {
		t.Fatal("drive outside Link must be rejected")
	}

	st.Failsafe = true
	if !HostAllows(&st, PermRead) || !HostAllows(&st, PermStop) {
		t.Fatal("failsafe must not block read/stop")
	}

	st.Mode = ModeLink
	if !HostAllows(&st, PermDrive) || !HostAllows(&st, PermTune) {
		t.Fatal("Link must allow drive and tune")
	}

	if HostAllows(&st, HostPermission(99)) {
		t.Fatal("unknown permission must be rejected")
	}
}

func TestApplySafety(t *testing.T) {
	st := NewState(Config{MaxLevel: 90})
	f := DriveFrame{
		Mode:       ModeTracker,
		Throttle:   50,
		Turn:       20,
		Left:       40,
		Right:      60,
		Steering:   30,
		SonarAngle: 135,
		Flags:      FlagLineActive,
	}
	want := DriveFrame{Mode: ModeTracker, SonarAngle: 90, Flags: FlagLineActive}

	if got := ApplySafety(&st, f); got != want {
		t.Fatalf("disarmed got %+v", got)
	}

	st.Armed = true
	if got := ApplySafety(&st, f); got != f {
		t.Fatalf("armed got %+v", got)
	}

	st.Failsafe = true
	if got := ApplySafety(&st, f); got != want {
		t.Fatalf("failsafe got %+v", got)
	}
}
