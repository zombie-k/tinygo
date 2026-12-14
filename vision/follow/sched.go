package follow

import "time"

const (
	// DrivePeriod 是驾驶帧的发送周期。固件超过 500ms 没有新的驾驶帧会解除武装，
	// 100ms 一发时连续丢 4 拍（400ms）仍小于 500ms，第 5 拍必须写出去。
	DrivePeriod = 100 * time.Millisecond
	// PingPeriod 是探活帧的发送周期。它只确认线还通，不给 Offboard 链路续命。
	PingPeriod = 200 * time.Millisecond
)

// ShouldSendDrive 在周期到了，或油门、转向发生变化时发送。
// 仅云台角度变了不算驾驶变化：云台走独立舵机帧，驾驶帧按自己的周期续命。
func ShouldSendDrive(prev, next Command, sinceDrive time.Duration) bool {
	if sinceDrive >= DrivePeriod {
		return true
	}
	return prev.Throttle != next.Throttle || prev.Turn != next.Turn
}

// ShouldSendGimbal 在俯仰或水平目标角任一变化时立刻发，否则按 DrivePeriod 周期补发。
// PitchSet 与 YawSet 均未置位时不发，避免把 0 度当成“回机械端点”。
func ShouldSendGimbal(prev, next Command, sinceGimbal time.Duration) bool {
	if !next.PitchSet && !next.YawSet {
		return false
	}
	if prev.PitchSet != next.PitchSet || prev.YawSet != next.YawSet {
		return true
	}
	if next.PitchSet && prev.Pitch != next.Pitch {
		return true
	}
	if next.YawSet && prev.Yaw != next.Yaw {
		return true
	}
	return sinceGimbal >= DrivePeriod
}

// ShouldSendPing 到了探活周期就发送。返回 true 不表示链路被续命。
func ShouldSendPing(sincePing time.Duration) bool {
	return sincePing >= PingPeriod
}

// LinkSched 跟踪串口链路的上一拍指令与各帧最后发送时刻，统一驾驶/云台/探活节拍判定。
type LinkSched struct {
	prev       Command
	lastDrive  time.Time
	lastGimbal time.Time
	lastPing   time.Time
}

// Reset 清空历史指令与计时器，用于重新进入 Offboard 控制链路时立即触发首帧下发。
func (s *LinkSched) Reset() {
	*s = LinkSched{}
}

// Step 按当前时刻与目标指令判定本拍需要下发的帧类别，并推进内部节拍状态。
func (s *LinkSched) Step(now time.Time, cmd Command) (sendDrive, sendGimbal, sendPing bool) {
	sinceDrive := DrivePeriod
	if !s.lastDrive.IsZero() {
		sinceDrive = now.Sub(s.lastDrive)
	}
	if ShouldSendDrive(s.prev, cmd, sinceDrive) {
		sendDrive = true
		s.lastDrive = now
	}

	sinceGimbal := DrivePeriod
	if !s.lastGimbal.IsZero() {
		sinceGimbal = now.Sub(s.lastGimbal)
	}
	if ShouldSendGimbal(s.prev, cmd, sinceGimbal) {
		sendGimbal = true
		s.lastGimbal = now
	}

	s.prev = cmd

	if s.lastPing.IsZero() || ShouldSendPing(now.Sub(s.lastPing)) {
		sendPing = true
		s.lastPing = now
	}
	return sendDrive, sendGimbal, sendPing
}

// GimbalAngles 返回下发给固件的云台目标角与是否使用双轴帧（YawSet 为真时 dual=true，
// 且未置位 PitchSet 时回退水平基准 90°，避免把零值当成机械端点）。
func (c Command) GimbalAngles() (pitch, yaw int, dual bool) {
	if c.YawSet {
		pitch = c.Pitch
		if !c.PitchSet {
			pitch = 90
		}
		return pitch, c.Yaw, true
	}
	return c.Pitch, c.Yaw, false
}
