package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// steering 处理 DEV_STEERING 命令（前轮转向与二维云台）。
func (h *Handler) steering(b *Batch, f *protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_STEERING_ANGLE:
		if !b.requireTune(f, 1, cfg.HasSteeringServo, st) {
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
		if !b.requireTune(f, 2, cfg.HasSteeringServo, st) {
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
		if !b.requireTune(f, 0, cfg.HasSteeringServo, st) {
			return
		}
		b.addAction(Action{Kind: ACTION_STEERING_CENTER})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_GIMBAL:
		if !b.requireTune(f, 2, cfg.HasGimbal, st) {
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
func (h *Handler) sonar(b *Batch, f *protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_SONAR_READ:
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_SONAR_SET_SERVO:
		if !b.requireTune(f, 1, cfg.HasSonarServo, st) {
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
func (h *Handler) imu(b *Batch, f *protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_IMU_READ_YAW:
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_IMU_RESET_YAW:
		if !b.requireTune(f, 0, cfg.HasIMU, st) {
			return
		}
		b.addAction(Action{Kind: ACTION_RESET_YAW})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}
