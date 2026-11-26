package follow

import "time"

const (
	// DrivePeriod 是驾驶帧的发送周期。固件要超过 500ms 没有新的驾驶帧才解除武装，
	// 100ms 一发时连续丢 4 拍（400ms）仍小于 500ms，第 5 拍必须写出去。
	// PING 不刷新这条计时，所以周期再短也不能代替 DRIVE。
	DrivePeriod = 100 * time.Millisecond
	// PingPeriod 是探活帧的发送周期。它只确认线还通，不给 Link 续命。
	PingPeriod = 200 * time.Millisecond
)

// ShouldSendDrive 在周期到了，或油门、转向发生变化时发送。
// 人刚丢失时油门会变成 0，必须马上发出去，不能等下一个 100ms。
// 只有俯仰变了不算驾驶变化：俯仰走另一条舵机帧，驾驶帧仍然按这个节拍续命。
func ShouldSendDrive(prev, next Command, sinceDrive time.Duration) bool {
	if sinceDrive >= DrivePeriod {
		return true
	}
	return prev.Throttle != next.Throttle || prev.Turn != next.Turn
}

// ShouldSendPitch 在俯仰目标角变化时立刻发，否则跟驾驶帧同一周期补发。
// 没有 PitchSet 时不发，避免把 0 度当成“回机械端点”。
func ShouldSendPitch(prev, next Command, sincePitch time.Duration) bool {
	if !next.PitchSet {
		return false
	}
	if !prev.PitchSet || prev.Pitch != next.Pitch {
		return true
	}
	return sincePitch >= DrivePeriod
}

// ShouldSendPing 到了探活周期就发送。返回 true 不表示链路被续命。
func ShouldSendPing(sincePing time.Duration) bool {
	return sincePing >= PingPeriod
}
