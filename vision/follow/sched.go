package follow

import "time"

const (
	// DrivePeriod 是驾驶帧发送周期（100ms < 500ms 固件 LinkTimeoutMs）。
	DrivePeriod = 100 * time.Millisecond
	// PingPeriod 是探活帧发送周期（只探活，不续命 Offboard）。
	PingPeriod = 200 * time.Millisecond
)

func ShouldSendDrive(prev, next Command, sinceDrive time.Duration) bool {
	if sinceDrive >= DrivePeriod {
		return true
	}
	return prev.Throttle != next.Throttle || prev.Turn != next.Turn
}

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

func ShouldSendPing(sincePing time.Duration) bool {
	return sincePing >= PingPeriod
}

// LinkSched 统一驾驶帧/云台帧/探活帧的串口下发节拍调度。
type LinkSched struct {
	prev       Command
	lastDrive  time.Time
	lastGimbal time.Time
	lastPing   time.Time
}

func (s *LinkSched) Reset() { *s = LinkSched{} }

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

// GimbalAngles 返回下发固件的双轴云台目标角；未置位 PitchSet 时回退默认前视中位 75°。
func (c Command) GimbalAngles() (pitch, yaw int, dual bool) {
	if c.YawSet {
		pitch = c.Pitch
		if !c.PitchSet {
			pitch = DefaultForwardPitchDeg
		}
		return pitch, c.Yaw, true
	}
	return c.Pitch, c.Yaw, false
}
