package control

const (
	// avoidStoppingMs is how long the car brakes before the scan starts, so
	// the sonar's first reading is not polluted by the car's own motion.
	avoidStoppingMs int64 = 100
	// avoidInvalidDistanceMM is recorded for a scan sector without a valid
	// echo. It is larger than any real reading, so a missing echo never makes
	// a blocked direction look attractive.
	avoidInvalidDistanceMM int32 = 999

	// avoidTarget45CentiDeg / avoidTarget90CentiDeg / avoidTarget180CentiDeg
	// are the yaw targets in hundredths of a degree.
	avoidTarget45CentiDeg  int32 = 4500
	avoidTarget90CentiDeg  int32 = 9000
	avoidTarget180CentiDeg int32 = 18000
)

// avoidScanAngles are the sonar servo angles in scan order: left 90, left 45,
// right 45, right 90. The servo's straight-ahead angle is 90.
var avoidScanAngles = [4]int16{180, 135, 45, 0}

// AvoidInput is the complete, hardware-independent snapshot for one avoidance
// tick. DistValid reports whether DistMM is fresh enough to be trusted (the
// caller applies SonarValidWindowMs); the FSM treats every invalid sample as
// 999mm.
type AvoidInput struct {
	NowMs          int64
	DistMM         int32
	DistValid      bool
	IRLeft         bool
	IRRight        bool
	YawCentiDeg    int32
	IMUOK          bool
	Armed          bool
	CruiseThrottle int16
	Config         Config
}

// AvoidOutput is one avoidance tick's actuator command. Avoiding is false only
// while the FSM is Idle and passing control back to the Auto cruise logic;
// Left/Right are the final wheel speeds.
type AvoidOutput struct {
	Throttle   int16
	Turn       int16
	Left       int16
	Right      int16
	Steering   int16
	SonarAngle int16
	Avoiding   bool
}

// ResetAvoid returns the avoidance FSM to Idle and clears all scan/turn memory.
func ResetAvoid(st *AvoidState) {
	*st = AvoidState{}
}

// UpdateAvoid advances the non-blocking obstacle-avoidance FSM by one tick.
//
// The sequence is Idle -> Stopping (100ms) -> for each of the four scan angles
// ScanSet -> ScanSettle (ScanSettleMs) -> ScanSample -> Choose -> Turn ->
// Cooldown (AvoidCooldownMs) -> Idle. While Idle the car cruises at
// CruiseThrottle; every other phase owns the wheels.
//
// The function is pure: time comes only from in.NowMs. Disarming resets the
// FSM and returns zero motion immediately, even in the middle of a tank turn.
func UpdateAvoid(st *AvoidState, in AvoidInput) AvoidOutput {
	cfg := in.Config

	// Never keep turning without an armed operator. ApplySafety is the final
	// gate, but the FSM must already be stopped here so a re-arm starts clean.
	if !in.Armed {
		ResetAvoid(st)
		return AvoidOutput{SonarAngle: sonarCenterDeg}
	}

	out := AvoidOutput{SonarAngle: sonarCenterDeg}

	switch st.Phase {
	case AvoidIdle:
		if avoidTriggered(in, cfg) {
			st.Phase = AvoidStopping
			st.PhaseStartMs = in.NowMs
			st.AngleIndex = 0
			st.Dists = [4]int32{}
			out.Avoiding = true
			break
		}
		// No obstacle: hand cruise control back to the caller.
		cruise := Clamp100(int32(in.CruiseThrottle))
		out.Throttle = cruise
		out.Left = cruise
		out.Right = cruise

	case AvoidStopping:
		out.Avoiding = true
		if in.NowMs-st.PhaseStartMs >= avoidStoppingMs {
			st.Phase = AvoidScanSet
			st.AngleIndex = 0
			st.PhaseStartMs = in.NowMs
			out.SonarAngle = avoidScanAngles[0]
		}

	case AvoidScanSet:
		// The angle was commanded when this phase was entered; this tick only
		// starts the settle window, so the servo gets the full ScanSettleMs.
		out.Avoiding = true
		out.SonarAngle = avoidScanAngle(st.AngleIndex)
		st.Phase = AvoidScanSettle
		st.PhaseStartMs = in.NowMs

	case AvoidScanSettle:
		out.Avoiding = true
		idx := avoidScanIndex(st)
		out.SonarAngle = avoidScanAngles[idx]
		if in.NowMs-st.PhaseStartMs >= cfg.ScanSettleMs {
			// The reading is taken when the servo has settled; entering
			// ScanSample and recording in the same tick keeps the phase
			// observable to callers while the next tick advances the index.
			st.Dists[idx] = avoidSample(in)
			st.Phase = AvoidScanSample
			st.PhaseStartMs = in.NowMs
		}

	case AvoidScanSample:
		out.Avoiding = true
		st.AngleIndex = avoidScanIndexValue(st.AngleIndex) + 1
		st.PhaseStartMs = in.NowMs
		if st.AngleIndex < len(avoidScanAngles) {
			st.Phase = AvoidScanSet
			out.SonarAngle = avoidScanAngles[st.AngleIndex]
		} else {
			st.Phase = AvoidChoose
			out.SonarAngle = sonarCenterDeg
		}

	case AvoidChoose:
		out.Avoiding = true
		out.SonarAngle = sonarCenterDeg
		avoidChoose(st, in, cfg)

	case AvoidTurn:
		out.Avoiding = true
		out.SonarAngle = sonarCenterDeg
		if avoidTurnDone(st, in, cfg) {
			// Brake on the tick the turn finishes; the cooldown below lets
			// the sonar settle before Idle may trigger again.
			st.Phase = AvoidCooldown
			st.PhaseStartMs = in.NowMs
			st.CooldownStartMs = in.NowMs
			break
		}
		avoidDriveTurn(st, &out, cfg)

	case AvoidCooldown:
		out.SonarAngle = sonarCenterDeg
		if in.NowMs-st.CooldownStartMs >= cfg.AvoidCooldownMs {
			ResetAvoid(st)
			break
		}
		out.Avoiding = true

	default:
		// A corrupted phase must not leave the wheels driven.
		ResetAvoid(st)
	}

	return out
}

// avoidTriggered reports whether the Auto mode must start an avoidance
// maneuver: a fresh sonar reading below the threshold, or either front IR
// sensor seeing an obstacle.
func avoidTriggered(in AvoidInput, cfg Config) bool {
	if in.IRLeft || in.IRRight {
		return true
	}
	return in.DistValid && in.DistMM >= 0 && in.DistMM < cfg.ObstacleDistThresholdMM
}

// avoidScanAngle returns the servo angle for a scan index, defensively
// clamping a corrupted index back to the first sector.
func avoidScanAngle(idx int) int16 {
	return avoidScanAngles[avoidScanIndexValue(idx)]
}

// avoidScanIndex clamps st.AngleIndex in place so a corrupted state can never
// index past the four scan sectors.
func avoidScanIndex(st *AvoidState) int {
	st.AngleIndex = avoidScanIndexValue(st.AngleIndex)
	return st.AngleIndex
}

func avoidScanIndexValue(idx int) int {
	if idx < 0 || idx >= len(avoidScanAngles) {
		return 0
	}
	return idx
}

// avoidSample turns one sonar reading into a stored scan distance.
func avoidSample(in AvoidInput) int32 {
	if !in.DistValid || in.DistMM < 0 {
		return avoidInvalidDistanceMM
	}
	return in.DistMM
}

// avoidChoose fuses the IR sensors into the scan result, picks the least
// blocked direction, and arms the turn phase.
func avoidChoose(st *AvoidState, in AvoidInput, cfg Config) {
	dists := &st.Dists
	// An IR trigger vetoes its whole side of the scan: the sonar cone may
	// have missed a low or narrow obstacle the IR sees. The fused zeroes stay
	// in the scan state so telemetry shows why a side was rejected.
	if in.IRLeft {
		dists[0] = 0
		dists[1] = 0
	}
	if in.IRRight {
		dists[2] = 0
		dists[3] = 0
	}

	best := 0
	for i := 1; i < len(dists); i++ {
		if dists[i] > dists[best] {
			best = i
		}
	}

	st.StartYaw = in.YawCentiDeg
	st.PhaseStartMs = in.NowMs
	st.Phase = AvoidTurn

	// Every sector is blocked: turn around. Left is the default; if the right
	// IR is the only obstacle sensor that fired, turn right instead.
	if dists[best] < cfg.ObstacleDistThresholdMM {
		st.TurnLeft = !(in.IRRight && !in.IRLeft)
		st.TargetCentiDeg = avoidTarget180CentiDeg
		st.TurnTimeoutMs = cfg.Turn180TimeoutMs
		return
	}

	// Prefer the 45-degree sector when it is almost as clear as the best 90
	// degree sector: a shorter turn overshoots less and re-centers faster.
	switch best {
	case 0:
		if dists[1] >= dists[0]-cfg.AvoidPrefer45HysteresisMM {
			best = 1
		}
	case 3:
		if dists[2] >= dists[3]-cfg.AvoidPrefer45HysteresisMM {
			best = 2
		}
	}

	st.TurnLeft = best <= 1
	switch best {
	case 1, 2:
		st.TargetCentiDeg = avoidTarget45CentiDeg
		st.TurnTimeoutMs = cfg.Turn45TimeoutMs
	default:
		st.TargetCentiDeg = avoidTarget90CentiDeg
		st.TurnTimeoutMs = cfg.Turn90TimeoutMs
	}
}

// avoidTurnDone reports whether the turn has reached its yaw target (when the
// IMU is healthy) or its time fallback. The time fallback must still end the
// turn with IMUOK=false, otherwise a missing MPU would spin forever. YawSign=0
// effectively disables the yaw check and leaves only the timeout.
func avoidTurnDone(st *AvoidState, in AvoidInput, cfg Config) bool {
	if in.IMUOK && cfg.YawSign != 0 {
		delta := (in.YawCentiDeg - st.StartYaw) * cfg.YawSign
		tolerance := cfg.TurnToleranceCentiDeg
		if tolerance < 0 {
			tolerance = 0
		}
		reach := st.TargetCentiDeg - tolerance
		if reach < 0 {
			reach = 0
		}
		if st.TurnLeft {
			if delta <= -reach {
				return true
			}
		} else if delta >= reach {
			return true
		}
	}
	return in.NowMs-st.PhaseStartMs >= st.TurnTimeoutMs
}

// avoidDriveTurn fills the wheel/steering command for the active turn. Tank
// mode spins in place with the steering servo centered; Arc mode steers the
// front wheels and drives an Ackermann mix.
func avoidDriveTurn(st *AvoidState, out *AvoidOutput, cfg Config) {
	if cfg.AvoidTurnMode == AvoidTurnArc {
		turn := int16(100)
		if st.TurnLeft {
			turn = -100
		}
		out.Throttle = Clamp100(int32(cfg.ArcTurnThrottlePct))
		out.Turn = turn
		out.Steering = turn
		out.Left, out.Right = AckermannMix(cfg.ArcTurnThrottlePct, turn)
		return
	}

	// Tank turn (the default): front wheels stay centered and the wheels
	// counter-rotate.
	out.Throttle = 0
	out.Turn = 0
	out.Steering = 0
	out.Left, out.Right = TankMix(cfg.TankTurnSpeedPct, st.TurnLeft)
}
