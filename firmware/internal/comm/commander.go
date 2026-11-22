// Package comm turns decoded protocol request frames into replies and deferred
// actions for the car firmware. HandleBatch is the only entry point: it
// applies host commands to a control.State exclusively through the control
// package's API (SetMode, Stop, SetPID, HostAllows) and reports everything the
// application must execute after applying the drive frame (steering servo,
// sonar servo, IMU yaw reset) as fixed-size Actions.
//
// The package is pure: it does not import machine, time, or unsafe, and
// HandleBatch makes no heap allocations. Time is injected as nowMs.
//
// Permission policy (design §10.4) lives in this file, but the state-changing
// decisions themselves are delegated to control.HostAllows and the control
// functions so the table is not duplicated in two places.
package comm

import (
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// ActionKind identifies one hardware request the application must execute.
type ActionKind uint8

const (
	ActionNone ActionKind = iota
	ActionSetLevel
	ActionSetPID
	ActionSteeringAngle
	ActionSteeringPulse
	ActionSteeringCenter
	ActionSonarAngle
	ActionResetYaw
)

// Action is one deferred hardware request. The meaning of A, B, and C depends
// on Kind and is documented here once:
//
//	ActionSetLevel       A = level percent (already clamped)
//	ActionSetPID         A = Kp, B = Ki, C = Kd (gains scaled by 1000)
//	ActionSteeringAngle  A = angle in degrees, 0..180
//	ActionSteeringPulse  A = pulse width in nanoseconds, converted from the
//	                     wire's microsecond payload (wire us × 1000)
//	ActionSteeringCenter no arguments
//	ActionSonarAngle     A = angle in degrees, 0..180
//	ActionResetYaw       no arguments
//
// The application executes actions after it has applied the drive frame, so a
// host-commanded servo position wins over the disarmed safety center.
type Action struct {
	Kind    ActionKind
	A, B, C int32
}

// Reply is one response frame. Valid is false for unused slots.
type Reply struct {
	Valid bool
	Frame protocol.Frame
}

// maxBatch bounds the number of requests processed, replies produced, and
// actions produced in one call. The application drains at most this many
// mailbox frames per tick, so fixed arrays can never overflow.
const maxBatch = 4

// Batch is the result of one HandleBatch call.
//
// Host is the input snapshot the application must pass to control.Update on
// every tick, including ticks that produced no frames. Its LastDriveMs always
// carries the handler's latest accepted drive timestamp. While the car is
// armed in Link, DriveSet/WheelSet and the values are filled from the latched
// drive command on every batch (see Handler), so a 20Hz host produces
// continuous motion instead of 10ms pulses separated by 40ms stops. A later
// Stop, SetReady, mode switch or Link exit clears the latch, so a pre-stop
// drive cannot survive into the re-armed state. Without the persisted
// timestamp control.UpdateSafety would see a stale link grace and declare
// LinkLost on idle batches.
type Batch struct {
	Replies [maxBatch]Reply
	ReplyN  int
	Actions [maxBatch]Action
	ActionN int
	Host    control.HostInput
}

// latchedDrive is the last accepted drive command, replayed on every batch
// while the car stays armed in Link. wheel distinguishes a SetWheel pair
// (left/right) from a SetDrive throttle/turn command.
type latchedDrive struct {
	set      bool
	wheel    bool
	throttle int16
	turn     int16
	left     int16
	right    int16
}

// Handler keeps the link-liveness timestamp and the latched Link drive across
// batches. It is not safe to use from multiple goroutines; the application
// calls HandleBatch from its single control loop.
type Handler struct {
	lastDriveMs int64
	drive       latchedDrive
}

// NewHandler returns a handler with no drive history.
func NewHandler() *Handler {
	return &Handler{}
}

// HandleBatch processes up to four request frames and returns their replies,
// actions, and the host input snapshot for this tick. Non-request frames are
// ignored.
//
// Permission table (design §10.4):
//
//	System.Stop, Chassis.Stop    always accepted; Stop always disarms
//	System.Ping/Status/SetTelemetry, Sonar.Read, Tracker.Read, IMU.ReadYaw
//	                             always accepted
//	SetReady(true)               only in Link; arms and clears LinkLost/Failsafe
//	Drive/Wheel                  only in Link and armed
//	SetPID/SetLevel/Steering/Sonar.SetServo/IMU.ResetYaw
//	                             only while disarmed or in Link
//	SetMode(0/1/2)               only while disarmed outside Link; in Link the
//	                             switch is accepted and always disarms
//	SetMode(Link)                requires cfg.AllowLink
//	SetMode(Auto)                requires cfg.AllowAuto
//	System.Reset                 not implemented (ResultUnsupported)
//
// A well-formed Drive or Wheel frame refreshes the link-liveness timestamp
// even when permission rejects the command, so an active host keeps Link
// alive while it waits to arm. SetMode(Link) and SetReady(true) also refresh
// it, giving the host a full LinkTimeoutMs grace window on entry.
//
// While the car is armed in Link the last accepted Drive or Wheel command is
// latched and replayed into Batch.Host on every call, including calls with no
// frames. The latch is cleared by Stop, SetReady, a mode switch, leaving Link
// (including the Link-timeout exit performed by control.UpdateSafety, which
// the handler observes as Mode != Link or !Armed on the next call) and by the
// caller's 500ms LinkTimeoutMs deadline. A rejected drive never updates it.
func (h *Handler) HandleBatch(frames []protocol.Frame, st *control.State, cfg control.Config, nowMs int64) Batch {
	// Outside the armed Link state a latched drive is meaningless: the safety
	// gate would refuse it, and replaying it after a later re-arm would be a
	// stale-command hazard.
	if st.Mode != control.ModeLink || !st.Armed {
		h.clearLatchedDrive()
	}

	var b Batch
	for i := 0; i < len(frames) && i < maxBatch; i++ {
		f := frames[i]
		if f.Type != protocol.TypeReq {
			continue
		}
		h.dispatch(&b, f, st, cfg, nowMs)
	}
	b.Host.LastDriveMs = h.lastDriveMs
	h.replayLatchedDrive(&b, st)
	return b
}

// replayLatchedDrive fills the host snapshot with the latched command. It only
// runs while the car is armed in Link; with no latched command the drive flags
// stay false.
func (h *Handler) replayLatchedDrive(b *Batch, st *control.State) {
	if !h.drive.set || st.Mode != control.ModeLink || !st.Armed {
		return
	}
	if h.drive.wheel {
		b.Host.WheelSet = true
		b.Host.Left, b.Host.Right = h.drive.left, h.drive.right
		b.Host.DriveSet = false
		b.Host.Throttle, b.Host.Turn = 0, 0
		return
	}
	b.Host.DriveSet = true
	b.Host.Throttle, b.Host.Turn = h.drive.throttle, h.drive.turn
	b.Host.WheelSet = false
	b.Host.Left, b.Host.Right = 0, 0
}

// latchDrive records one accepted throttle/turn command.
func (h *Handler) latchDrive(throttle, turn int16) {
	h.drive = latchedDrive{set: true, throttle: throttle, turn: turn}
}

// latchWheel records one accepted left/right command.
func (h *Handler) latchWheel(left, right int16) {
	h.drive = latchedDrive{set: true, wheel: true, left: left, right: right}
}

// clearLatchedDrive forgets the last accepted drive command.
func (h *Handler) clearLatchedDrive() {
	h.drive = latchedDrive{}
}

// dispatch routes one request to its device handler.
func (h *Handler) dispatch(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Dev {
	case protocol.DevSystem:
		h.system(b, f, st, cfg, nowMs)
	case protocol.DevChassis:
		h.chassis(b, f, st, cfg, nowMs)
	case protocol.DevSteering:
		h.steering(b, f, st)
	case protocol.DevSonar:
		h.sonar(b, f, st)
	case protocol.DevTracker:
		if f.Cmd != protocol.CmdTrackerRead {
			b.reply(f, protocol.ResultUnknownCmd)
			return
		}
		b.reply(f, protocol.ResultOK)
	case protocol.DevIMU:
		h.imu(b, f, st)
	default:
		b.reply(f, protocol.ResultUnknownCmd)
	}
}

// system handles DevSystem commands.
func (h *Handler) system(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Cmd {
	case protocol.CmdSystemStop:
		// Emergency stop: always accepted. Inside Link it keeps the link up
		// and restarts its grace clock so the host can SetReady(true) again.
		// Any drive or deferred action accepted earlier in this batch is
		// discarded: the stop must be the car's last word for this tick.
		control.Stop(st, nowMs)
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.ResultOK)
	case protocol.CmdSystemPing:
		b.reply(f, protocol.ResultOK)
	case protocol.CmdSystemStatus:
		b.status(f, st)
	case protocol.CmdSystemSetMode:
		h.setMode(b, f, st, cfg, nowMs)
	case protocol.CmdSystemSetReady:
		h.setReady(b, f, st, nowMs)
	case protocol.CmdSystemSetTelemetry:
		if f.Len < 1 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		switch f.Payload[0] {
		case 0:
			st.TelemetryEnabled = false
		case 1:
			st.TelemetryEnabled = true
		default:
			b.reply(f, protocol.ResultBadParam)
			return
		}
		b.reply(f, protocol.ResultOK)
	case protocol.CmdSystemReset:
		// No soft reset in this firmware version.
		b.reply(f, protocol.ResultUnsupported)
	default:
		b.reply(f, protocol.ResultUnknownCmd)
	}
}

// setMode applies System.SetMode with the permission table. Support checks run
// before the disarm check so an unsupported mode is reported as such rather
// than as "busy". Entering Link refreshes the link-liveness timestamp; the
// control layer still leaves the car disarmed until SetReady(true).
func (h *Handler) setMode(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	if f.Len < 1 {
		b.reply(f, protocol.ResultBadParam)
		return
	}
	mode := control.Mode(f.Payload[0])
	if mode > control.ModeLink {
		b.reply(f, protocol.ResultBadParam)
		return
	}
	if mode == control.ModeAuto && !cfg.AllowAuto {
		b.reply(f, protocol.ResultUnsupported)
		return
	}
	if mode == control.ModeLink {
		if !cfg.AllowLink {
			b.reply(f, protocol.ResultUnsupported)
			return
		}
		control.SetMode(st, cfg, mode, nowMs)
		h.lastDriveMs = nowMs
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.ResultOK)
		return
	}
	// Leaving Link is always safe: the switch disarms. Outside Link a mode
	// switch would silently drop an armed car, so it requires a disarm first.
	if st.Mode != control.ModeLink && st.Armed {
		b.reply(f, protocol.ResultBusy)
		return
	}
	control.SetMode(st, cfg, mode, nowMs)
	b.clearHostDrive()
	b.clearActions()
	h.clearLatchedDrive()
	b.reply(f, protocol.ResultOK)
}

// setReady applies System.SetReady. Arming is a host privilege granted only
// inside Link; it clears every latched reason (including LinkLost) and starts
// the grace window. SetReady(false) is an orderly disarm and is accepted
// anywhere; Stop is the latching emergency path.
func (h *Handler) setReady(b *Batch, f protocol.Frame, st *control.State, nowMs int64) {
	if f.Len < 1 {
		b.reply(f, protocol.ResultBadParam)
		return
	}
	switch f.Payload[0] {
	case 1:
		if st.Mode != control.ModeLink {
			b.reply(f, protocol.ResultNotArmed)
			return
		}
		st.Armed = true
		st.Failsafe = false
		st.Reason = control.FailsafeNone
		st.HostOK = true
		h.lastDriveMs = nowMs
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.ResultOK)
	case 0:
		st.Armed = false
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.ResultOK)
	default:
		b.reply(f, protocol.ResultBadParam)
	}
}

// status builds the System.GetStatus reply. Payload layout:
//
//	[0] result (ResultOK)
//	[1] mode
//	[2] armed (0/1)
//	[3] level
//	[4] flags
//
// Flags reuse the telemetry bit assignment where State alone can answer it:
// bit0 armed, bit1 PS2 OK, bit2 avoiding, bit5 line active, bit6 Link,
// bit7 failsafe. Bits 3 (obstacle) and 4 (IMU) depend on live inputs and are
// left zero here; telemetry events carry them.
func (b *Batch) status(req protocol.Frame, st *control.State) {
	var p [5]byte
	p[0] = protocol.ResultOK
	p[1] = byte(st.Mode)
	if st.Armed {
		p[2] = 1
	}
	p[3] = byte(st.Level)
	p[4] = statusFlags(st)
	b.addReply(protocol.NewFrame(protocol.TypeRsp, req.Dev, req.Cmd, req.Seq, p[:]))
}

func statusFlags(st *control.State) uint8 {
	var flags uint8
	if st.Armed {
		flags |= 1 << 0
	}
	if st.PS2OK {
		flags |= 1 << 1
	}
	if st.Avoid.Phase != control.AvoidIdle {
		flags |= 1 << 2
	}
	if st.Line.Active {
		flags |= 1 << 5
	}
	if st.Mode == control.ModeLink {
		flags |= 1 << 6
	}
	if st.Failsafe {
		flags |= 1 << 7
	}
	return flags
}

// chassis handles DevChassis commands.
func (h *Handler) chassis(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Cmd {
	case protocol.CmdChassisStop:
		// A chassis stop is the same safety stop as System.Stop.
		control.Stop(st, nowMs)
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.ResultOK)
	case protocol.CmdChassisDrive:
		if f.Len < 2 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		// A live host is a live link: refresh the grace timestamp even when
		// the permission check below rejects the command.
		h.lastDriveMs = nowMs
		if !control.HostAllows(st, control.PermDrive) {
			b.reply(f, protocol.ResultUnsupported)
			return
		}
		if !st.Armed {
			b.reply(f, protocol.ResultNotArmed)
			return
		}
		throttle := int16(int8(f.Payload[0]))
		turn := int16(int8(f.Payload[1]))
		b.Host.DriveSet = true
		b.Host.Throttle = throttle
		b.Host.Turn = turn
		// The last drive command in a batch wins: a drive clears any wheel
		// pair accepted earlier in the same batch.
		b.Host.WheelSet = false
		b.Host.Left, b.Host.Right = 0, 0
		h.latchDrive(throttle, turn)
		b.reply(f, protocol.ResultOK)
	case protocol.CmdChassisWheel:
		if f.Len < 2 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		h.lastDriveMs = nowMs
		if !control.HostAllows(st, control.PermDrive) {
			b.reply(f, protocol.ResultUnsupported)
			return
		}
		if !st.Armed {
			b.reply(f, protocol.ResultNotArmed)
			return
		}
		left := int16(int8(f.Payload[0]))
		right := int16(int8(f.Payload[1]))
		b.Host.WheelSet = true
		b.Host.Left = left
		b.Host.Right = right
		b.Host.DriveSet = false
		b.Host.Throttle, b.Host.Turn = 0, 0
		h.latchWheel(left, right)
		b.reply(f, protocol.ResultOK)
	case protocol.CmdChassisSetPID:
		if f.Len < 6 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		if !control.HostAllows(st, control.PermTune) {
			b.reply(f, protocol.ResultBusy)
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		kd := int32(be16(f.Payload[4:6]))
		control.SetPID(&st.PID, kp, ki, kd)
		b.addAction(Action{Kind: ActionSetPID, A: kp, B: ki, C: kd})
		b.reply(f, protocol.ResultOK)
	case protocol.CmdChassisSetLevel:
		if f.Len < 1 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		if !control.HostAllows(st, control.PermTune) {
			b.reply(f, protocol.ResultBusy)
			return
		}
		level := int16(f.Payload[0])
		if level > cfg.MaxLevel {
			level = cfg.MaxLevel
		}
		if level < 0 {
			level = 0
		}
		st.Level = level
		b.addAction(Action{Kind: ActionSetLevel, A: int32(level)})
		b.reply(f, protocol.ResultOK)
	default:
		b.reply(f, protocol.ResultUnknownCmd)
	}
}

// steering handles DevSteering commands. These move an actuator, so they obey
// the tuning permission: only while disarmed or in Link.
func (h *Handler) steering(b *Batch, f protocol.Frame, st *control.State) {
	switch f.Cmd {
	case protocol.CmdSteeringAngle:
		if f.Len < 1 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		if !control.HostAllows(st, control.PermTune) {
			b.reply(f, protocol.ResultBusy)
			return
		}
		angle := f.Payload[0]
		if angle > 180 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		b.addAction(Action{Kind: ActionSteeringAngle, A: int32(angle)})
		b.reply(f, protocol.ResultOK)
	case protocol.CmdSteeringPulse:
		if f.Len < 2 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		if !control.HostAllows(st, control.PermTune) {
			b.reply(f, protocol.ResultBusy)
			return
		}
		pulse := uint16(f.Payload[0])<<8 | uint16(f.Payload[1])
		// The wire carries microseconds; actions carry nanoseconds so the app
		// can pass A straight to the nanosecond-based servo pulse writer.
		b.addAction(Action{Kind: ActionSteeringPulse, A: int32(pulse) * 1000})
		b.reply(f, protocol.ResultOK)
	case protocol.CmdSteeringCenter:
		if !control.HostAllows(st, control.PermTune) {
			b.reply(f, protocol.ResultBusy)
			return
		}
		b.addAction(Action{Kind: ActionSteeringCenter})
		b.reply(f, protocol.ResultOK)
	default:
		b.reply(f, protocol.ResultUnknownCmd)
	}
}

// sonar handles DevSonar commands. Read is always allowed; moving the servo
// obeys the tuning permission.
func (h *Handler) sonar(b *Batch, f protocol.Frame, st *control.State) {
	switch f.Cmd {
	case protocol.CmdSonarRead:
		b.reply(f, protocol.ResultOK)
	case protocol.CmdSonarSetServo:
		if f.Len < 1 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		if !control.HostAllows(st, control.PermTune) {
			b.reply(f, protocol.ResultBusy)
			return
		}
		angle := f.Payload[0]
		if angle > 180 {
			b.reply(f, protocol.ResultBadParam)
			return
		}
		b.addAction(Action{Kind: ActionSonarAngle, A: int32(angle)})
		b.reply(f, protocol.ResultOK)
	default:
		b.reply(f, protocol.ResultUnknownCmd)
	}
}

// imu handles DevIMU commands. Read is always allowed; resetting yaw is a
// tuning action.
func (h *Handler) imu(b *Batch, f protocol.Frame, st *control.State) {
	switch f.Cmd {
	case protocol.CmdIMUReadYaw:
		b.reply(f, protocol.ResultOK)
	case protocol.CmdIMUResetYaw:
		if !control.HostAllows(st, control.PermTune) {
			b.reply(f, protocol.ResultBusy)
			return
		}
		b.addAction(Action{Kind: ActionResetYaw})
		b.reply(f, protocol.ResultOK)
	default:
		b.reply(f, protocol.ResultUnknownCmd)
	}
}

// reply adds a response frame with the result code as its only payload byte.
// The request's Dev, Cmd, and Seq are echoed.
func (b *Batch) reply(req protocol.Frame, result uint8) {
	var p [1]byte
	p[0] = result
	b.addReply(protocol.NewFrame(protocol.TypeRsp, req.Dev, req.Cmd, req.Seq, p[:]))
}

func (b *Batch) addReply(f protocol.Frame) {
	if b.ReplyN >= len(b.Replies) {
		return
	}
	b.Replies[b.ReplyN] = Reply{Valid: true, Frame: f}
	b.ReplyN++
}

func (b *Batch) addAction(a Action) {
	if b.ActionN >= len(b.Actions) {
		return
	}
	b.Actions[b.ActionN] = a
	b.ActionN++
}

// clearHostDrive discards the drive command accepted earlier in this batch. A
// stop or a mode/arm transition invalidates any drive frame that preceded it;
// a drive frame later in the same batch may set the fields again (the last
// accepted command wins). LastDriveMs is owned by the handler and untouched.
func (b *Batch) clearHostDrive() {
	b.Host.DriveSet = false
	b.Host.WheelSet = false
	b.Host.Throttle, b.Host.Turn = 0, 0
	b.Host.Left, b.Host.Right = 0, 0
}

// clearActions discards every queued action accepted earlier in this batch.
// Stop and mode/arm transitions call it because the application executes
// actions after ApplyDrive: without this, [SteeringAngle, Stop] would move the
// servo after the safety centre (or re-latch a persistent host override) even
// though the batch ended disarmed. Actions received after the transition are
// appended normally, so [Stop, SteeringAngle] still supports disarmed tuning.
func (b *Batch) clearActions() {
	b.ActionN = 0
}

// be16 decodes a big-endian signed 16-bit value.
func be16(p []byte) int16 {
	return int16(uint16(p[0])<<8 | uint16(p[1]))
}
