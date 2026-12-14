package follow

import (
	"testing"
	"time"
)

func TestDrivePeriodLeavesFourMisses(t *testing.T) {
	if DrivePeriod != 100*time.Millisecond || PingPeriod != 200*time.Millisecond {
		t.Fatalf("drive %s ping %s", DrivePeriod, PingPeriod)
	}
	if 4*DrivePeriod >= 500*time.Millisecond || DrivePeriod >= 500*time.Millisecond || PingPeriod >= 500*time.Millisecond {
		t.Fatal("period does not leave four misses under 500ms")
	}
}

func TestShouldSendDrive(t *testing.T) {
	same := Command{Throttle: 25}
	if ShouldSendDrive(same, same, 99*time.Millisecond) {
		t.Fatal("99ms")
	}
	if !ShouldSendDrive(same, same, 100*time.Millisecond) {
		t.Fatal("100ms")
	}
	if !ShouldSendDrive(Command{Throttle: 25}, Command{}, time.Millisecond) {
		t.Fatal("change")
	}
	gimbalOnly := Command{Throttle: 25, PitchSet: true, Pitch: 88, YawSet: true, Yaw: 95}
	if ShouldSendDrive(same, gimbalOnly, time.Millisecond) {
		t.Fatal("gimbal must not force a drive frame")
	}
}

func TestShouldSendGimbal(t *testing.T) {
	none := Command{Throttle: 25}
	aimed := Command{Throttle: 25, PitchSet: true, Pitch: 88, YawSet: true, Yaw: 96}
	if ShouldSendGimbal(none, none, DrivePeriod) {
		t.Fatal("unset")
	}
	if !ShouldSendGimbal(none, aimed, time.Millisecond) {
		t.Fatal("first angle")
	}
	if ShouldSendGimbal(aimed, aimed, 99*time.Millisecond) {
		t.Fatal("99ms")
	}
	if !ShouldSendGimbal(aimed, aimed, DrivePeriod) {
		t.Fatal("100ms")
	}
	yawMoved := aimed
	yawMoved.Yaw = 100
	if !ShouldSendGimbal(aimed, yawMoved, time.Millisecond) {
		t.Fatal("yaw changed")
	}
}

func TestShouldSendPing(t *testing.T) {
	if ShouldSendPing(199 * time.Millisecond) {
		t.Fatal("199ms")
	}
	if !ShouldSendPing(200 * time.Millisecond) {
		t.Fatal("200ms")
	}
}

func TestLinkSchedAndGimbalAngles(t *testing.T) {
	var s LinkSched
	t0 := time.Unix(1000, 0)
	cmd := Command{Throttle: 20, PitchSet: true, Pitch: 85}

	// 首拍应立刻下发驾驶、云台与探活帧
	d, g, p := s.Step(t0, cmd)
	if !d || !g || !p {
		t.Fatalf("first step = (%v,%v,%v), want (true,true,true)", d, g, p)
	}
	// 50ms 后同指令不应重发任何帧
	d, g, p = s.Step(t0.Add(50*time.Millisecond), cmd)
	if d || g || p {
		t.Fatalf("50ms same = (%v,%v,%v), want (false,false,false)", d, g, p)
	}
	// 70ms 仅云台变化：仅发云台帧，不强制发驾驶帧
	cmd2 := cmd
	cmd2.Pitch = 82
	d, g, p = s.Step(t0.Add(70*time.Millisecond), cmd2)
	if d || !g || p {
		t.Fatalf("70ms pitch change = (%v,%v,%v), want (false,true,false)", d, g, p)
	}
	// 100ms 到达 DrivePeriod：补发驾驶帧，云台刚发过 30ms 不重发，探活未到 200ms 不发
	d, g, p = s.Step(t0.Add(100*time.Millisecond), cmd2)
	if !d || g || p {
		t.Fatalf("100ms drive refresh = (%v,%v,%v), want (true,false,false)", d, g, p)
	}
	// 200ms：驾驶与探活到期，云台距 70ms 已过 130ms 也到期
	d, g, p = s.Step(t0.Add(200*time.Millisecond), cmd2)
	if !d || !g || !p {
		t.Fatalf("200ms all due = (%v,%v,%v), want (true,true,true)", d, g, p)
	}
	// Reset 后未置位云台角时仅发驾驶与探活
	s.Reset()
	d, g, p = s.Step(t0.Add(210*time.Millisecond), Command{Throttle: 10})
	if !d || g || !p {
		t.Fatalf("after reset unset gimbal = (%v,%v,%v), want (true,false,true)", d, g, p)
	}

	// GimbalAngles：单轴俯仰 / 双轴含 PitchSet / 双轴缺 PitchSet 回退 90°
	if pitch, yaw, dual := (Command{PitchSet: true, Pitch: 82}).GimbalAngles(); pitch != 82 || yaw != 0 || dual {
		t.Fatalf("single axis = (%d,%d,%v), want (82,0,false)", pitch, yaw, dual)
	}
	if pitch, yaw, dual := (Command{PitchSet: true, Pitch: 82, YawSet: true, Yaw: 105}).GimbalAngles(); pitch != 82 || yaw != 105 || !dual {
		t.Fatalf("dual axis = (%d,%d,%v), want (82,105,true)", pitch, yaw, dual)
	}
	if pitch, yaw, dual := (Command{YawSet: true, Yaw: 105}).GimbalAngles(); pitch != 90 || yaw != 105 || !dual {
		t.Fatalf("dual fallback pitch = (%d,%d,%v), want (90,105,true)", pitch, yaw, dual)
	}
}
