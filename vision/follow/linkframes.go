package follow

import (
	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// StartupFrames 是进入跟随前的三帧：先 Link，再武装，再发油门 0。
// SetMode(Link) 本身保持解除武装，所以顺序不能颠倒；第三帧立刻把驾驶计时
// 刷新掉，后面加载模型和打开摄像头即使超过 500ms，车也不会超时退出。
func StartupFrames(nextSeq func() uint8) []protocol.Frame {
	return []protocol.Frame{
		link.ModeFrame(nextSeq(), link.MODE_LINK),
		link.ArmFrame(nextSeq(), true),
		link.DriveFrame(nextSeq(), 0, 0),
	}
}

// StopFrames 是退出跟随的四帧：先把锁存油门写成 0，再急停、解除武装、回到手动。
// 不等待全部响应。写失败就依赖固件 500ms 超时。不要在这条路径上再发非零油门。
func StopFrames(nextSeq func() uint8) []protocol.Frame {
	return []protocol.Frame{
		link.DriveFrame(nextSeq(), 0, 0),
		link.StopFrame(nextSeq()),
		link.ArmFrame(nextSeq(), false),
		link.ModeFrame(nextSeq(), link.MODE_MANUAL),
	}
}

// PitchFrame 用已有的 Steering.SetAngle（通道 0，0..180 度）携带俯仰目标。
// 新差速固件把这条命令写到云台俯仰舵机，不写成前轮转向。akeman 仍把同一
// 命令号当成前轮，两套固件不能烧错。水平舵机不在这帧里，固件自己锁中位。
func PitchFrame(seq uint8, angle int) (protocol.Frame, error) {
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	return link.ServoAngleFrame(seq, 0, uint8(angle))
}
