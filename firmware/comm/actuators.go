package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func (b *Batch) handleAngle(f *protocol.Frame, supported bool, kind ActionKind) {
	if !b.requireAction(f, 1, supported) {
		return
	}
	angle := f.Payload[0]
	if angle > 180 {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return
	}
	b.addAction(Action{Kind: kind, A: int32(angle)})
	b.reply(f, protocol.RESULT_OK)
}

func (b *Batch) handlePulse(f *protocol.Frame, supported bool, minUs, maxUs uint16, kind ActionKind) {
	if !b.requireAction(f, 2, supported) {
		return
	}
	pulse := uint16(f.Payload[0])<<8 | uint16(f.Payload[1])
	if pulse < minUs {
		pulse = minUs
	} else if pulse > maxUs {
		pulse = maxUs
	}
	b.addAction(Action{Kind: kind, A: int32(pulse)})
	b.reply(f, protocol.RESULT_OK)
}

func (h *Handler) steering(b *Batch, f *protocol.Frame, cfg *control.Config, caps control.Caps) {
	hasSteer := caps&control.CAP_STEER_SERVO != 0
	switch f.Cmd {
	case protocol.CMD_STEERING_SET_ANGLE:
		b.handleAngle(f, hasSteer, ACTION_STEERING_ANGLE)
	case protocol.CMD_STEERING_SET_PULSE:
		if !hasSteer {
			b.requireAction(f, 2, false)
			return
		}
		minUs, maxUs := cfg.SteerServo.Bounds()
		b.handlePulse(f, true, minUs, maxUs, ACTION_STEERING_PULSE)
	case protocol.CMD_STEERING_CENTER:
		if !b.requireAction(f, 0, hasSteer) {
			return
		}
		b.addAction(Action{Kind: ACTION_STEERING_CENTER})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_SET_GIMBAL:
		if !b.requireAction(f, 2, caps&control.CAP_GIMBAL != 0) {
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

func (h *Handler) sonar(b *Batch, f *protocol.Frame, cfg *control.Config, caps control.Caps) {
	hasSonar := caps&control.CAP_SONAR_SERVO != 0
	switch f.Cmd {
	case protocol.CMD_SONAR_SET_SERVO:
		b.handleAngle(f, hasSonar, ACTION_SONAR_ANGLE)
	case protocol.CMD_SONAR_SET_PULSE:
		if !hasSonar {
			b.requireAction(f, 2, false)
			return
		}
		minUs, maxUs := cfg.SonarServo.Bounds()
		b.handlePulse(f, true, minUs, maxUs, ACTION_SONAR_PULSE)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func (h *Handler) imu(b *Batch, f *protocol.Frame, caps control.Caps) {
	switch f.Cmd {
	case protocol.CMD_IMU_RESET_YAW:
		if !b.requireAction(f, 0, caps&control.CAP_IMU != 0) {
			return
		}
		b.addAction(Action{Kind: ACTION_RESET_YAW})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}
