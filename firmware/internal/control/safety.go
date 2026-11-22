package control

const (
	// ps2FailLimit is the number of consecutive failed PS2 reads that marks a
	// previously working receiver as lost (~150ms at the 50ms read cadence).
	ps2FailLimit = 3
	// sonarCenterDeg is the safe straight-ahead sonar servo angle.
	sonarCenterDeg int16 = 90
)

// UpdateSafety advances the safety state machine for one tick.
//
// In Link mode the PS2 receiver is ignored entirely: the host is the only
// control source and may drive without a PS2 present. The link is considered
// lost once LinkTimeoutMs has elapsed since the later of the last drive
// command and the moment Link was entered.
//
// Outside Link mode every attempted PS2 read updates the failure count. A
// successful read clears the count and a latched PS2-lost failsafe, marks the
// receiver as having been connected, but never re-arms the car. Three
// consecutive failures on a receiver that has worked before latch
// FailsafePS2Lost; with StopOnLinkLoss (the default) the car is also disarmed.
// A receiver that has never produced a frame is "not connected", which is not
// a failsafe at boot.
func UpdateSafety(st *State, in Inputs, cfg Config, nowMs int64) {
	if st.Mode == ModeLink {
		last := in.Host.LastDriveMs
		if st.LinkStartMs > last {
			last = st.LinkStartMs
		}
		if cfg.LinkTimeoutMs > 0 && nowMs-last > cfg.LinkTimeoutMs {
			st.HostOK = false
			st.Armed = false
			st.Failsafe = true
			st.Reason = FailsafeLinkLost
			// A timed-out host loses control: leave Link and reset the
			// per-mode controllers so a re-entry starts clean.
			st.Mode = ModeManual
			st.LinkStartMs = 0
			st.PID.Reset()
			st.Line = LineState{}
			st.Avoid = AvoidState{}
			return
		}
		st.HostOK = true
		return
	}

	if !in.PS2.Attempted {
		return
	}

	if in.PS2.Present {
		st.PS2EverConnected = true
		st.PS2OK = true
		st.PS2FailCount = 0
		if st.Failsafe && st.Reason == FailsafePS2Lost {
			st.Failsafe = false
			st.Reason = FailsafeNone
		}
		return
	}

	if st.PS2FailCount < ps2FailLimit {
		st.PS2FailCount++
	}
	if st.PS2EverConnected && st.PS2FailCount >= ps2FailLimit {
		st.PS2OK = false
		st.Failsafe = true
		st.Reason = FailsafePS2Lost
		if cfg.StopOnLinkLoss {
			st.Armed = false
		}
	}
}

// Stop is the emergency stop: it always disarms and latches FailsafeDisarmed.
// The mode is left alone so an emergency stop inside Link keeps the link up;
// the link-loss clock is restarted to give the host time to re-arm with
// SetReady(true). The operator must arm again explicitly.
func Stop(st *State, nowMs int64) {
	st.Armed = false
	st.Failsafe = true
	st.Reason = FailsafeDisarmed
	if st.Mode == ModeLink {
		st.LinkStartMs = nowMs
		st.HostOK = true
	}
}

// SetMode switches the operating mode with the safety resets common to every
// switch: disarm, clear the tracker PID history, and reset line/avoidance
// memory. Invalid modes and modes the car does not support fall back to
// Manual. Entering Link clears the PS2-lost failsafe and starts the link-loss
// grace window, but keeps the car disarmed until the host sends SetReady(true).
// Leaving Link always leaves the car disarmed.
func SetMode(st *State, cfg Config, mode Mode, nowMs int64) {
	if mode > ModeLink ||
		(mode == ModeAuto && !cfg.AllowAuto) ||
		(mode == ModeLink && !cfg.AllowLink) {
		mode = ModeManual
	}

	wasLink := st.Mode == ModeLink
	enteringLink := mode == ModeLink

	st.Mode = mode
	st.Armed = false
	st.PID.Reset()
	st.Line = LineState{}
	st.Avoid = AvoidState{}

	switch {
	case enteringLink:
		st.PS2FailCount = 0
		st.Failsafe = false
		st.Reason = FailsafeNone
		st.LinkStartMs = nowMs
		st.HostOK = true
	case wasLink:
		st.HostOK = false
		st.LinkStartMs = 0
	}
}

// HostAllows reports whether the host may execute a command requiring the
// given permission (design §10.4). Reads and stops are always allowed. Tuning
// actuators and parameters is allowed only while disarmed or while in Link.
// Driving is allowed only in Link; the command handler additionally requires
// the car to be armed.
func HostAllows(st *State, p HostPermission) bool {
	switch p {
	case PermRead, PermStop:
		return true
	case PermTune:
		return !st.Armed || st.Mode == ModeLink
	case PermDrive:
		return st.Mode == ModeLink
	default:
		return false
	}
}

// ApplySafety is the final actuator gate. Unless the car is armed and free of
// a latched failsafe, every motion output is zeroed and the sonar servo is
// sent to its center position. Mode and flags are preserved for display.
func ApplySafety(st *State, f DriveFrame) DriveFrame {
	if st.Armed && !st.Failsafe {
		return f
	}
	f.Throttle = 0
	f.Turn = 0
	f.Left = 0
	f.Right = 0
	f.Steering = 0
	f.SonarAngle = sonarCenterDeg
	return f
}
