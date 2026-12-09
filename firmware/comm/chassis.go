package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// chassis 处理 DEV_CHASSIS 命令：停车、驾驶、直控轮速、PID、速度环与速度档。
func (h *Handler) chassis(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Cmd {
	case protocol.CMD_CHASSIS_STOP:
		control.Stop(st, nowMs)
		b.Stop = true
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_DRIVE:
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		h.lastDriveMs = nowMs
		if !control.HostAllows(st, control.PERM_DRIVE) {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !st.Armed {
			b.reply(f, protocol.RESULT_NOT_ARMED)
			return
		}
		throttle := int16(int8(f.Payload[0]))
		turn := int16(int8(f.Payload[1]))
		b.Host.DriveSet = true
		b.Host.Throttle = throttle
		b.Host.Turn = turn
		b.Host.WheelSet = false
		b.Host.Left, b.Host.Right = 0, 0
		h.latchDrive(throttle, turn)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_WHEEL:
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		h.lastDriveMs = nowMs
		if !control.HostAllows(st, control.PERM_DRIVE) {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !st.Armed {
			b.reply(f, protocol.RESULT_NOT_ARMED)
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
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_PID:
		if f.Len < 6 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		kd := int32(be16(f.Payload[4:6]))
		if kp < MIN_PID_GAIN || kp > MAX_PID_GAIN ||
			ki < MIN_PID_GAIN || ki > MAX_PID_GAIN ||
			kd < MIN_PID_GAIN || kd > MAX_PID_GAIN {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		control.SetPID(&st.PID, kp, ki, kd)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_LEVEL:
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		level := int16(f.Payload[0])
		if level > cfg.MaxLevel {
			level = cfg.MaxLevel
		}
		st.Level = level
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_SPEED_PID:
		if f.Len < 6 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasEncoders {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		kd := int32(be16(f.Payload[4:6]))
		if kp < MIN_PID_GAIN || kp > MAX_PID_GAIN ||
			ki < MIN_PID_GAIN || ki > MAX_PID_GAIN ||
			kd < MIN_PID_GAIN || kd > MAX_PID_GAIN {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		st.Speed.SetPID(kp, ki, kd)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_CLOSED_LOOP:
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if f.Payload[0] == 1 && !cfg.HasEncoders {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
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
	case protocol.CMD_CHASSIS_SET_HEADING_PI:
		if f.Len < 6 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasIMU {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		db := int32(be16(f.Payload[4:6]))
		if kp < 0 || kp > MAX_PID_GAIN || ki < 0 || ki > MAX_PID_GAIN || db < 0 || db > 2000 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		st.SetHeadingHold(kp, ki, db)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_MAX_PULSES:
		if f.Len < 4 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasEncoders {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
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
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func be16(p []byte) int16 {
	return int16(uint16(p[0])<<8 | uint16(p[1]))
}
