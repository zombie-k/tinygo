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
	// 只改俯仰不能提前发驾驶帧，否则会把“舵机在动”误当成新的底盘指令。
	pitchOnly := Command{Throttle: 25, PitchSet: true, Pitch: 88}
	if ShouldSendDrive(same, pitchOnly, time.Millisecond) {
		t.Fatal("pitch must not force a drive frame")
	}
}

func TestShouldSendPitch(t *testing.T) {
	none := Command{Throttle: 25}
	aimed := Command{Throttle: 25, PitchSet: true, Pitch: 88}
	if ShouldSendPitch(none, none, DrivePeriod) {
		t.Fatal("unset")
	}
	if !ShouldSendPitch(none, aimed, time.Millisecond) {
		t.Fatal("first angle")
	}
	if ShouldSendPitch(aimed, aimed, 99*time.Millisecond) {
		t.Fatal("99ms")
	}
	if !ShouldSendPitch(aimed, aimed, DrivePeriod) {
		t.Fatal("100ms")
	}
	moved := aimed
	moved.Pitch = 86
	if !ShouldSendPitch(aimed, moved, time.Millisecond) {
		t.Fatal("angle changed")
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
