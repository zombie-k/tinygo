package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// steering 处理 DEV_STEERING 命令（前轮转向与二维云台）。
func (h *Handler) steering(b *Batch, f protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_STEERING_ANGLE:
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasSteeringServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		angle := f.Payload[0]
		if angle > 180 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.addAction(Action{Kind: ACTION_STEERING_ANGLE, A: int32(angle)})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_PULSE:
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasSteeringServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		pulse := int32(uint16(f.Payload[0])<<8 | uint16(f.Payload[1]))
		minUS := cfg.Servo.MinPulseNs / 1000
		maxUS := cfg.Servo.MaxPulseNs / 1000
		if pulse < minUS {
			pulse = minUS
		}
		if pulse > maxUS {
			pulse = maxUS
		}
		b.addAction(Action{Kind: ACTION_STEERING_PULSE, A: pulse * 1000})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_CENTER:
		if !cfg.HasSteeringServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		b.addAction(Action{Kind: ACTION_STEERING_CENTER})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_GIMBAL:
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasGimbal {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		pitch, yaw := f.Payload[0], f.Payload[1]
		if pitch > 180 || yaw > 180 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.addAction(Action{Kind: ACTION_GIMBAL_ANGLE, A: int32(pitch), B: int32(yaw)})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// sonar 处理 DEV_SONAR 命令。
func (h *Handler) sonar(b *Batch, f protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_SONAR_READ:
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_SONAR_SET_SERVO:
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasSonarServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		angle := f.Payload[0]
		if angle > 180 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.addAction(Action{Kind: ACTION_SONAR_ANGLE, A: int32(angle)})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// imu 处理 DEV_IMU 命令。
func (h *Handler) imu(b *Batch, f protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_IMU_READ_YAW:
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_IMU_RESET_YAW:
		if !cfg.HasIMU {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		b.addAction(Action{Kind: ACTION_RESET_YAW})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}
