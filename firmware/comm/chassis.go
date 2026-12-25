package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func (h *Handler) chassis(
	b *Batch,
	f *protocol.Frame,
	st *control.State,
	cfg *control.Config,
	caps control.Caps,
	nowMs uint32,
) {
	switch f.Cmd {
	case protocol.CMD_CHASSIS_STOP:
		h.execStop(b, f, st, nowMs)
	case protocol.CMD_CHASSIS_DRIVE:
		throttle, turn, ok := h.requireDrive(b, f, st, nowMs)
		if !ok {
			return
		}
		b.Host.Maneuver = control.ManeuverReq{}
		h.latchDrive(throttle, turn)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_WHEEL:
		left, right, ok := h.requireDrive(b, f, st, nowMs)
		if !ok {
			return
		}
		b.Host.Maneuver = control.ManeuverReq{}
		h.latchWheel(left, right)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_LINE_PID:
		if !b.requireTune(f, 6, caps&control.CAP_LINE != 0) {
			return
		}
		kp, ki, kd, ok := parsePIDGains(b, f)
		if !ok {
			return
		}
		control.SetPID(&st.PID, kp, ki, kd)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_LEVEL:
		if !b.requireTune(f, 1, true) {
			return
		}
		level := int16(f.Payload[0])
		if level > cfg.MaxLevel {
			level = cfg.MaxLevel
		}
		st.Level = level
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_SPEED_PID:
		if !b.requireTune(f, 6, caps&control.CAP_ENCODERS != 0) {
			return
		}
		kp, ki, kd, ok := parsePIDGains(b, f)
		if !ok {
			return
		}
		st.Speed.SetPID(kp, ki, kd)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_CLOSED_LOOP:
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !b.requireTune(f, 1, f.Payload[0] != 1 || caps&control.CAP_ENCODERS != 0) {
			return
		}
		switch f.Payload[0] {
		case 0:
			st.Speed.SetEnabled(false)
		case 1:
			st.Speed.SetEnabled(true)
		default:
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_MAX_PULSES:
		if !b.requireTune(f, 4, caps&control.CAP_ENCODERS != 0) {
			return
		}
		left := uint16(f.Payload[0])<<8 | uint16(f.Payload[1])
		right := uint16(f.Payload[2])<<8 | uint16(f.Payload[3])
		if left == 0 || right == 0 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		st.Speed.SetMaxPulses(int32(left), int32(right))
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_HEADING_PID:
		if !b.requireTune(f, 6, caps&control.CAP_IMU != 0) {
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		db := int32(be16(f.Payload[4:6]))
		if kp < 0 || kp > MAX_HEADING_GAIN || ki < 0 || ki > MAX_HEADING_GAIN || db < 0 || db > MAX_HEADING_DEADBAND_CDEG {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		st.SetHeadingHold(kp, ki, db)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_STEER_STRATEGY:
		if !b.requireTune(f, 1, caps&control.CAP_STEER_SERVO != 0) {
			return
		}
		var steer control.SteerStrategy
		switch f.Payload[0] {
		case 0:
			steer = control.STEER_ARCADE
		case 1:
			steer = control.STEER_ACKERMANN
		default:
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if st.Armed && (st.Maneuver.IsRunning() || st.Speed.Moving() ||
			(h.drive.DriveSet && (h.drive.Throttle != 0 || h.drive.Turn != 0)) ||
			(h.drive.WheelSet && (h.drive.Left != 0 || h.drive.Right != 0))) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		st.Steer = steer
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_TURN_ANGLE:
		h.turnAngle(b, f, st, caps, nowMs)
	case protocol.CMD_CHASSIS_DRIVE_DIST:
		h.driveDist(b, f, st, caps, nowMs)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func (h *Handler) turnAngle(
	b *Batch,
	f *protocol.Frame,
	st *control.State,
	caps control.Caps,
	nowMs uint32,
) {
	deltaCdeg, maxSpeedPct, timeoutMs, ok := protocol.DecodeTurnAngle(f.Payload[:f.Len])
	if !ok || maxSpeedPct == 0 || maxSpeedPct > 100 || timeoutMs == 0 {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return
	}
	h.touchHeartbeat(nowMs)
	if caps&control.CAP_IMU == 0 || !control.HostAllows(st, control.PERM_DRIVE) {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return
	}
	if !st.Armed {
		b.reply(f, protocol.RESULT_NOT_ARMED)
		return
	}
	if b.Stop || b.stateChanged || !st.IMUOK {
		b.reply(f, protocol.RESULT_BUSY)
		return
	}
	h.clearLatchedDrive()
	b.Host.Maneuver = control.ManeuverReq{
		Kind:          control.MANEUVER_KIND_TURN_ANGLE,
		DeltaCentiDeg: deltaCdeg,
		MaxSpeedPct:   maxSpeedPct,
		TimeoutMs:     timeoutMs,
	}
	b.reply(f, protocol.RESULT_OK)
}

func (h *Handler) driveDist(
	b *Batch,
	f *protocol.Frame,
	st *control.State,
	caps control.Caps,
	nowMs uint32,
) {
	distPulses, maxSpeedPct, flags, timeoutMs, ok := protocol.DecodeDriveDist(f.Payload[:f.Len])
	if !ok || maxSpeedPct == 0 || maxSpeedPct > 100 || timeoutMs == 0 {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return
	}
	holdHeading := flags&protocol.DRIVE_DIST_HOLD_HEADING != 0
	h.touchHeartbeat(nowMs)
	if caps&control.CAP_ENCODERS == 0 || (holdHeading && caps&control.CAP_IMU == 0) ||
		!control.HostAllows(st, control.PERM_DRIVE) {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return
	}
	if !st.Armed {
		b.reply(f, protocol.RESULT_NOT_ARMED)
		return
	}
	if b.Stop || b.stateChanged {
		b.reply(f, protocol.RESULT_BUSY)
		return
	}
	h.clearLatchedDrive()
	b.Host.Maneuver = control.ManeuverReq{
		Kind:        control.MANEUVER_KIND_DRIVE_DIST,
		DistPulses:  distPulses,
		MaxSpeedPct: maxSpeedPct,
		HoldHeading: holdHeading,
		TimeoutMs:   timeoutMs,
	}
	b.reply(f, protocol.RESULT_OK)
}

func (h *Handler) requireDrive(b *Batch, f *protocol.Frame, st *control.State, nowMs uint32) (int16, int16, bool) {
	if f.Len < 2 {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return 0, 0, false
	}
	h.touchHeartbeat(nowMs)
	if !control.HostAllows(st, control.PERM_DRIVE) {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return 0, 0, false
	}
	if !st.Armed {
		b.reply(f, protocol.RESULT_NOT_ARMED)
		return 0, 0, false
	}
	if b.Stop || b.stateChanged {
		b.reply(f, protocol.RESULT_BUSY)
		return 0, 0, false
	}
	return int16(int8(f.Payload[0])), int16(int8(f.Payload[1])), true
}

func parsePIDGains(b *Batch, f *protocol.Frame) (kp, ki, kd int32, ok bool) {
	kp = int32(be16(f.Payload[0:2]))
	ki = int32(be16(f.Payload[2:4]))
	kd = int32(be16(f.Payload[4:6]))
	if kp < MIN_PID_GAIN || kp > MAX_PID_GAIN ||
		ki < MIN_PID_GAIN || ki > MAX_PID_GAIN ||
		kd < MIN_PID_GAIN || kd > MAX_PID_GAIN {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return 0, 0, 0, false
	}
	return kp, ki, kd, true
}

func be16(p []byte) int16 {
	return int16(uint16(p[0])<<8 | uint16(p[1]))
}
