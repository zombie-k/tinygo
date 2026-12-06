package vehicle

import (
	"testing"
	"time"

	"github.com/zombie-k/tinygo/vision/follow"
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
	same := follow.Command{Throttle: 25}
	if ShouldSendDrive(same, same, 99*time.Millisecond) {
		t.Fatal("99ms")
	}
	if !ShouldSendDrive(same, same, 100*time.Millisecond) {
		t.Fatal("100ms")
	}
	if !ShouldSendDrive(follow.Command{Throttle: 25}, follow.Command{}, time.Millisecond) {
		t.Fatal("change")
	}
	gimbalOnly := follow.Command{Throttle: 25, PitchSet: true, Pitch: 88, YawSet: true, Yaw: 95}
	if ShouldSendDrive(same, gimbalOnly, time.Millisecond) {
		t.Fatal("gimbal must not force a drive frame")
	}
}

func TestShouldSendGimbal(t *testing.T) {
	none := follow.Command{Throttle: 25}
	aimed := follow.Command{Throttle: 25, PitchSet: true, Pitch: 88, YawSet: true, Yaw: 96}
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
