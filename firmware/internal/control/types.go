// Package control is the pure control core shared by the AkeMan and Arcade
// firmwares. It must not import machine, drivers, or time; callers inject time
// as milliseconds. Everything here is host-testable.
package control

// Mode is the top-level operating mode.
type Mode uint8

const (
	ModeManual Mode = iota
	ModeTracker
	ModeAuto
	ModeLink
)

// ChassisKind selects the drive mixing used by the car.
type ChassisKind uint8

const (
	ChassisAckermann ChassisKind = iota
	ChassisArcade
)

// LineOrder describes where Tracking1 physically sits in the 5-way array.
type LineOrder uint8

const (
	LineTracking1Leftmost LineOrder = iota
	LineTracking1Rightmost
)

// LostLinePolicy decides what happens after the line has been lost.
type LostLinePolicy uint8

const (
	LostLineSearchThenStop LostLinePolicy = iota
	LostLineContinue
	LostLineStop
)

// AvoidTurnMode selects how an automatic-avoidance turn is executed.
type AvoidTurnMode uint8

const (
	AvoidTurnTank AvoidTurnMode = iota
	AvoidTurnArc
)

// FailsafeReason records why the car was disarmed or stopped.
type FailsafeReason uint8

const (
	FailsafeNone FailsafeReason = iota
	FailsafeDisarmed
	FailsafePS2Lost
	FailsafeLinkLost
	FailsafeModeChange
	FailsafeProtocol
)

// ServoConfig holds steering-servo pulse calibration in nanoseconds.
type ServoConfig struct {
	MinPulseNs int32
	MidPulseNs int32
	MaxPulseNs int32
	TrimNs     int32
}

// Config holds the per-car tuning parameters. Values are supplied by each
// firmware's config.go; the control package never guesses defaults.
type Config struct {
	DefaultMode      Mode
	Chassis          ChassisKind
	AllowAuto        bool
	AllowLink        bool
	HasSteeringServo bool
	HasIMU           bool

	MaxLevel        int16
	SteeringGainPct int16
	Servo           ServoConfig
	IRThrottleLimit int16

	ObstacleDistThresholdMM   int32
	SonarValidWindowMs        int64
	ScanSettleMs              int64
	AvoidCooldownMs           int64
	AvoidPrefer45HysteresisMM int32
	AvoidTurnMode             AvoidTurnMode
	TankTurnSpeedPct          int16
	ArcTurnThrottlePct        int16
	Turn45TimeoutMs           int64
	Turn90TimeoutMs           int64
	Turn180TimeoutMs          int64
	TurnToleranceCentiDeg     int32
	YawSign                   int32

	TrackerKp          int32
	TrackerKi          int32
	TrackerKd          int32
	TrackerMaxIntegral int32
	TrackerLostLineMs  int64
	LostLinePolicy     LostLinePolicy
	LineOrder          LineOrder

	StopOnLinkLoss bool
	LinkTimeoutMs  int64
}

// Safety is the latched safety gate. Armed is the operator's intent; Failsafe
// latches a stop reason until it is explicitly cleared and the car re-armed.
type Safety struct {
	Armed    bool
	Failsafe bool
	Reason   FailsafeReason
	PS2OK    bool
	HostOK   bool
}

// PS2Input is one sample of the PS2 receiver. Buttons holds the buttons
// currently down and Pressed the ones that went down since the previous
// sample, both as logical active-high masks using the Btn* constants. Pressed
// is edge data and must be a one-tick pulse: the hardware layer clears it on
// ticks that did not read a new frame.
//
// Stick values are already normalized: RY is forward-positive (the driver's
// raw Y axis is inverted by the hardware), LX is right-positive, both nominally
// in [-100, 100]. LY drives the sonar servo in Manual.
type PS2Input struct {
	Attempted bool
	Present   bool
	LX, LY    int16
	RX, RY    int16
	Buttons   uint16
	Pressed   uint16
}

// HostInput is the latest drive command received over the UART link. In Link
// mode the comm handler latches the last accepted Drive/Wheel command and
// replays it every tick, so DriveSet/WheelSet may describe a latched command
// rather than a frame received on this tick.
type HostInput struct {
	DriveSet    bool
	Throttle    int16
	Turn        int16
	WheelSet    bool
	Left, Right int16
	LastDriveMs int64
}

// Inputs is the complete, hardware-independent snapshot for one 10ms tick.
type Inputs struct {
	NowMs       int64
	PS2         PS2Input
	IRLeft      bool
	IRRight     bool
	Line        [5]bool
	SonarMM     int32
	SonarValid  bool
	YawCentiDeg int32
	IMUOK       bool
	EncLeft     int32
	EncRight    int32
	Host        HostInput
}

// FrameFlags annotate a DriveFrame for display and telemetry.
type FrameFlags uint8

const (
	FlagAvoiding FrameFlags = 1 << iota
	FlagLineActive
	FlagObstacle
	FlagModeChanged
)

// DriveFrame is the hardware-independent output of one control tick.
// Throttle/Turn are the driver's intent; Left/Right are the final wheel speeds.
type DriveFrame struct {
	Mode       Mode
	Throttle   int16
	Turn       int16
	Left       int16
	Right      int16
	Steering   int16
	SonarAngle int16
	Flags      FrameFlags
}

// LineState is the tracker's memory across ticks.
type LineState struct {
	LastError   int32
	LostSinceMs int64
	Lost        bool
	Active      bool
}

// AvoidPhase is the automatic-avoidance finite-state machine phase.
type AvoidPhase uint8

const (
	AvoidIdle AvoidPhase = iota
	AvoidStopping
	AvoidScanSet
	AvoidScanSettle
	AvoidScanSample
	AvoidChoose
	AvoidTurn
	AvoidCooldown
)

// AvoidState is the avoidance FSM's memory across ticks.
type AvoidState struct {
	Phase           AvoidPhase
	AngleIndex      int
	Dists           [4]int32
	TurnLeft        bool
	TargetCentiDeg  int32
	TurnTimeoutMs   int64
	PhaseStartMs    int64
	StartYaw        int32
	CooldownStartMs int64
}

// State is the complete controller state. Safety is embedded so callers can
// use st.Armed and st.Failsafe directly.
type State struct {
	Mode  Mode
	Level int16
	Safety
	PID              PID
	Line             LineState
	Avoid            AvoidState
	PS2FailCount     uint8
	PS2EverConnected bool
	TelemetryEnabled bool
	LinkStartMs      int64
}

// NewState builds the initial controller state: disarmed, level 0, avoidance
// idle, telemetry on, and the tracker PID loaded from cfg.
func NewState(cfg Config) State {
	return State{
		Mode:             cfg.DefaultMode,
		PID:              NewPID(cfg.TrackerKp, cfg.TrackerKi, cfg.TrackerKd, cfg.TrackerMaxIntegral),
		TelemetryEnabled: true,
	}
}

// HostPermission is the access level granted to a host command.
type HostPermission uint8

const (
	PermRead HostPermission = iota
	PermStop
	PermTune
	PermDrive
)
