package control

// PS2 button masks. Buttons/Pressed in PS2Input use the receiver's raw
// 16-bit button map; a set bit means the button is down (the driver's
// Button/ButtonPressed accessors already invert the active-low wire format).
const (
	BtnSelect   uint16 = 0x0001
	BtnStart    uint16 = 0x0008
	BtnL2       uint16 = 0x0100
	BtnR2       uint16 = 0x0200
	BtnL1       uint16 = 0x0400
	BtnR1       uint16 = 0x0800
	BtnTriangle uint16 = 0x1000
	BtnCross    uint16 = 0x4000
	BtnSquare   uint16 = 0x8000
)

// levelStep is the level increment per Triangle/Cross press.
const levelStep int16 = 10

// Update is the pure controller's single entry point for one 10ms tick. nowMs
// is the authoritative timestamp (Inputs.NowMs is kept for callers that only
// carry a snapshot).
//
// Order is deliberately fixed: the safety state machine runs first, then PS2
// buttons/mode/level are applied, then the active mode produces a frame, and
// finally the frame passes through ApplySafety. No mode can bypass the gate.
func Update(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	prevMode := st.Mode
	UpdateSafety(st, in, cfg, nowMs)

	// A receiver that is not present has no meaningful button state.
	if in.PS2.Present {
		handleButtons(st, in, cfg, nowMs)
	}

	var f DriveFrame
	switch st.Mode {
	case ModeTracker:
		f = updateTracker(st, in, cfg, nowMs)
	case ModeAuto:
		f = updateAuto(st, in, cfg, nowMs)
	case ModeLink:
		f = updateLink(in, cfg)
	case ModeManual:
		f = updateManual(st, in, cfg)
	default:
		// Corrupt or unknown mode: fall back to Manual and disarm.
		SetMode(st, cfg, ModeManual, nowMs)
		f = updateManual(st, in, cfg)
	}

	f.Mode = st.Mode
	if st.Mode != prevMode {
		f.Flags |= FlagModeChanged
	}
	return ApplySafety(st, f)
}

// handleButtons applies one PS2 sample. SELECT is level-triggered and wins
// over every other button: it is the emergency stop and, in Link, also leaves
// Link. All other buttons are edge-triggered through Pressed, so holding a key
// acts once (Pressed must be a one-tick pulse; see PS2Input).
func handleButtons(st *State, in Inputs, cfg Config, nowMs int64) {
	if in.PS2.Buttons&BtnSelect != 0 {
		Stop(st, nowMs)
		if st.Mode == ModeLink {
			// Emergency stop leaves Link directly. Stop kept the link up;
			// SetMode now drops it, and the operator must re-arm with START.
			SetMode(st, cfg, ModeManual, nowMs)
		}
		return
	}

	if st.Mode == ModeLink {
		// START is ignored: the host owns arming in Link. A mode key leaves
		// Link and disarms via SetMode; an unsupported mode (Auto without
		// AllowAuto) falls back to Manual inside SetMode.
		switch {
		case in.PS2.Pressed&BtnL1 != 0:
			SetMode(st, cfg, ModeManual, nowMs)
		case in.PS2.Pressed&BtnL2 != 0:
			SetMode(st, cfg, ModeTracker, nowMs)
		case in.PS2.Pressed&BtnSquare != 0:
			SetMode(st, cfg, ModeAuto, nowMs)
		}
		return
	}

	if in.PS2.Pressed&BtnStart != 0 {
		if st.Armed {
			st.Armed = false
		} else {
			// Arming is the operator's acknowledgement of the safety state:
			// clear every latched reason, including PS2Lost and LinkLost.
			st.Armed = true
			st.Failsafe = false
			st.Reason = FailsafeNone
		}
	}

	// Mode keys run after START so a simultaneous switch always wins and
	// leaves the car disarmed. SetMode stops the per-mode controllers, so the
	// operator must press START again after any switch.
	switch {
	case in.PS2.Pressed&BtnL1 != 0:
		SetMode(st, cfg, ModeManual, nowMs)
	case in.PS2.Pressed&BtnL2 != 0:
		SetMode(st, cfg, ModeTracker, nowMs)
	case in.PS2.Pressed&BtnSquare != 0 && cfg.AllowAuto:
		SetMode(st, cfg, ModeAuto, nowMs)
	}

	switch {
	case in.PS2.Pressed&BtnTriangle != 0:
		stepLevel(st, cfg, levelStep)
	case in.PS2.Pressed&BtnCross != 0:
		stepLevel(st, cfg, -levelStep)
	case in.PS2.Pressed&(BtnR1|BtnR2) != 0:
		st.Level = 0
	}
}

// updateTracker runs one line-tracking tick. While the line is visible the car
// runs at the operator level; during the lost-line search window the throttle
// halves so the car can reacquire gently. Past TrackerLostLineMs the
// LostLinePolicy decides: SearchThenStop stops, Continue keeps searching, and
// Stop stops as soon as the line disappears. The sonar servo stays centered.
func updateTracker(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	f := DriveFrame{SonarAngle: sonarCenterDeg}
	err, active, lostMs := UpdateLine(&st.Line, in.Line, cfg.LineOrder, nowMs)
	if active {
		f.Flags |= FlagLineActive
	}

	if !active {
		stop := cfg.LostLinePolicy == LostLineStop
		if !stop && lostMs > cfg.TrackerLostLineMs {
			stop = cfg.LostLinePolicy != LostLineContinue
		}
		if stop {
			return f
		}
	}

	throttle := st.Level
	if !active {
		// Searching with the last known direction held: slow down.
		throttle = st.Level / 2
	}

	turn := TrackerTurn(err, st.Level, &st.PID, cfg)
	f.Throttle = Clamp100(int32(throttle))
	f.Turn = turn
	f.Steering = turn
	f.Left, f.Right = mixWheels(cfg.Chassis, f.Throttle, f.Turn)
	return f
}

// updateAuto runs one automatic-avoidance tick. The FSM receives the current
// arm state directly (a disarmed car resets it) and the operator level as the
// cruise throttle; the frame only reports what the FSM asks for.
func updateAuto(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	out := UpdateAvoid(&st.Avoid, AvoidInput{
		NowMs:          nowMs,
		DistMM:         in.SonarMM,
		DistValid:      in.SonarValid,
		IRLeft:         in.IRLeft,
		IRRight:        in.IRRight,
		YawCentiDeg:    in.YawCentiDeg,
		IMUOK:          in.IMUOK,
		Armed:          st.Armed,
		CruiseThrottle: st.Level,
		Config:         cfg,
	})

	f := DriveFrame{
		Throttle:   out.Throttle,
		Turn:       out.Turn,
		Left:       out.Left,
		Right:      out.Right,
		Steering:   out.Steering,
		SonarAngle: out.SonarAngle,
	}
	if out.Avoiding {
		f.Flags |= FlagAvoiding
	}
	if obstacleDetected(in, cfg) {
		f.Flags |= FlagObstacle
	}
	return f
}

// stepLevel clamps the manual speed level to [0, MaxLevel].
func stepLevel(st *State, cfg Config, delta int16) {
	level := st.Level + delta
	if level > cfg.MaxLevel {
		level = cfg.MaxLevel
	}
	if level < 0 {
		level = 0
	}
	st.Level = level
}

// mixWheels applies the chassis' drive mixing. Unknown chassis kinds use the
// Ackermann (inner-wheel slow-down) mix, the safer of the two.
func mixWheels(kind ChassisKind, throttle, turn int16) (left, right int16) {
	if kind == ChassisArcade {
		return ArcadeMix(throttle, turn)
	}
	return AckermannMix(throttle, turn)
}

// obstacleDetected reports the sensor condition shown as FlagObstacle: either
// front IR sensor sees something, or the latest sonar reading is inside the
// avoidance threshold.
func obstacleDetected(in Inputs, cfg Config) bool {
	if in.IRLeft || in.IRRight {
		return true
	}
	return in.SonarValid && in.SonarMM >= 0 && in.SonarMM < cfg.ObstacleDistThresholdMM
}
