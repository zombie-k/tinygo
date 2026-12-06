package vehicle

import (
	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// StartupFrames 是进入跟随前的三帧：先 Link，再武装，再发油门 0。
func StartupFrames(nextSeq func() uint8) []protocol.Frame {
	return []protocol.Frame{
		link.ModeFrame(nextSeq(), link.MODE_LINK),
		link.ArmFrame(nextSeq(), true),
		link.DriveFrame(nextSeq(), 0, 0),
	}
}

// StopFrames 是退出跟随的四帧：先把锁存油门写成 0，再急停、解除武装、回到手动。
func StopFrames(nextSeq func() uint8) []protocol.Frame {
	return []protocol.Frame{
		link.DriveFrame(nextSeq(), 0, 0),
		link.StopFrame(nextSeq()),
		link.ArmFrame(nextSeq(), false),
		link.ModeFrame(nextSeq(), link.MODE_MANUAL),
	}
}

func clampAngleDeg(angle int) uint8 {
	if angle < 0 {
		return 0
	}
	if angle > 180 {
		return 180
	}
	return uint8(angle)
}

// PitchFrame 用已有 Steering.SetAngle（1 字节载荷，0..180°）下发单轴俯仰角（兼容单轴模式与旧固件）。
func PitchFrame(seq uint8, angle int) (protocol.Frame, error) {
	return link.ServoAngleFrame(seq, 0, clampAngleDeg(angle))
}

// GimbalFrame 用 DEV_STEERING / CMD_STEERING_GIMBAL（2 字节原子载荷 [pitch, yaw]）
// 同步下发二维云台俯仰与水平目标角，减少一半串口帧开销且与单轴帧完全兼容。
func GimbalFrame(seq uint8, pitch, yaw int) (protocol.Frame, error) {
	return link.GimbalAngleFrame(seq, clampAngleDeg(pitch), clampAngleDeg(yaw))
}
