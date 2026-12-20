package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// handleAngle 处理 1B 角度（0..180°）类 PERM_TUNE 舵机命令。
func (b *Batch) handleAngle(f *protocol.Frame, st *control.State, supported bool, kind ActionKind) {
	if !b.requireAction(f, 1, supported, st) {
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

// handlePulse 处理 2B 大端微秒脉宽类 PERM_TUNE 舵机命令，夹紧到 [minUS, maxUS] 后转 ns。
func (b *Batch) handlePulse(f *protocol.Frame, st *control.State, supported bool, minUS, maxUS int32, kind ActionKind) {
	if !b.requireAction(f, 2, supported, st) {
		return
	}
	pulse := int32(uint16(f.Payload[0])<<8 | uint16(f.Payload[1]))
	if pulse < minUS {
		pulse = minUS
	} else if pulse > maxUS {
		pulse = maxUS
	}
	b.addAction(Action{Kind: kind, A: pulse * 1000})
	b.reply(f, protocol.RESULT_OK)
}

// steering 处理 DEV_STEERING 命令：
//   - CMD_STEERING_ANGLE / CMD_STEERING_PULSE / CMD_STEERING_CENTER 严格对应 ch0 前轮转向舵机（仅 CAP_STEER_SERVO）；
//   - CMD_STEERING_GIMBAL 严格对应 ch2/ch3 二维云台（仅 CAP_GIMBAL），确保双能力共存时语义严格分离。
func (h *Handler) steering(b *Batch, f *protocol.Frame, st *control.State, cfg control.Config) {
	hasSteer := cfg.Caps&control.CAP_STEER_SERVO != 0
	switch f.Cmd {
	case protocol.CMD_STEERING_ANGLE:
		b.handleAngle(f, st, hasSteer, ACTION_STEERING_ANGLE)
	case protocol.CMD_STEERING_PULSE:
		b.handlePulse(f, st, hasSteer, cfg.Servo.MinPulseNs/1000, cfg.Servo.MaxPulseNs/1000, ACTION_STEERING_PULSE)
	case protocol.CMD_STEERING_CENTER:
		if !b.requireAction(f, 0, hasSteer, st) {
			return
		}
		b.addAction(Action{Kind: ACTION_STEERING_CENTER})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_GIMBAL:
		if !b.requireAction(f, 2, cfg.Caps&control.CAP_GIMBAL != 0, st) {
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
	hasSonar := cfg.Caps&control.CAP_SONAR_SERVO != 0
	switch f.Cmd {
	case protocol.CMD_SONAR_READ:
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_SONAR_SET_SERVO:
		b.handleAngle(f, st, hasSonar, ACTION_SONAR_ANGLE)
	case protocol.CMD_SONAR_SET_PULSE:
		// 声呐扫描舵机走 0.5–2.5ms 全行程，不能套用转向舵机的 cfg.Servo 端点。
		b.handlePulse(f, st, hasSonar, 500, 2500, ACTION_SONAR_PULSE)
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
		if !b.requireAction(f, 0, cfg.Caps&control.CAP_IMU != 0, st) {
			return
		}
		b.addAction(Action{Kind: ACTION_RESET_YAW})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}
