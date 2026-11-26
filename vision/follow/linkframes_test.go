package follow

import (
	"testing"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func TestStartupFrames(t *testing.T) {
	n := byte(0)
	next := func() uint8 {
		n++
		return n
	}
	frames := StartupFrames(next)
	if len(frames) != 3 {
		t.Fatalf("len %d", len(frames))
	}
	if frames[0].Dev != protocol.DEV_SYSTEM || frames[0].Cmd != protocol.CMD_SYSTEM_SET_MODE || frames[0].Payload[0] != link.MODE_LINK {
		t.Fatalf("mode %+v", frames[0])
	}
	if frames[1].Dev != protocol.DEV_SYSTEM || frames[1].Cmd != protocol.CMD_SYSTEM_SET_READY || frames[1].Payload[0] != 1 {
		t.Fatalf("arm %+v", frames[1])
	}
	if frames[2].Dev != protocol.DEV_CHASSIS || frames[2].Cmd != protocol.CMD_CHASSIS_DRIVE || frames[2].Payload[0] != 0 || frames[2].Payload[1] != 0 {
		t.Fatalf("drive %+v", frames[2])
	}
	if frames[0].Seq != 1 || frames[1].Seq != 2 || frames[2].Seq != 3 {
		t.Fatalf("seq %d %d %d", frames[0].Seq, frames[1].Seq, frames[2].Seq)
	}
}

func TestStopFrames(t *testing.T) {
	n := byte(0)
	next := func() uint8 {
		n++
		return n
	}
	frames := StopFrames(next)
	if frames[0].Cmd != protocol.CMD_CHASSIS_DRIVE || frames[0].Payload[0] != 0 || frames[0].Payload[1] != 0 {
		t.Fatalf("drive %+v", frames[0])
	}
	if frames[1].Dev != protocol.DEV_SYSTEM || frames[1].Cmd != protocol.CMD_SYSTEM_STOP || frames[1].Len != 0 {
		t.Fatalf("stop %+v", frames[1])
	}
	if frames[2].Cmd != protocol.CMD_SYSTEM_SET_READY || frames[2].Payload[0] != 0 {
		t.Fatalf("disarm %+v", frames[2])
	}
	if frames[3].Cmd != protocol.CMD_SYSTEM_SET_MODE || frames[3].Payload[0] != link.MODE_MANUAL {
		t.Fatalf("manual %+v", frames[3])
	}
}

func TestPitchFrameUsesSteeringAngle(t *testing.T) {
	f, err := PitchFrame(4, 77)
	if err != nil {
		t.Fatal(err)
	}
	if f.Dev != protocol.DEV_STEERING || f.Cmd != protocol.CMD_STEERING_ANGLE || f.Len != 1 || f.Payload[0] != 77 || f.Seq != 4 {
		t.Fatalf("%+v", f)
	}
	clamped, err := PitchFrame(1, 200)
	if err != nil || clamped.Payload[0] != 180 {
		t.Fatalf("%+v %v", clamped, err)
	}
}

func TestDrivePayloadIsInt8(t *testing.T) {
	f := link.DriveFrame(1, 25, -14)
	if int8(f.Payload[0]) != 25 || int8(f.Payload[1]) != -14 {
		t.Fatalf("payload %d %d", f.Payload[0], f.Payload[1])
	}
	if f.Dev != protocol.DEV_CHASSIS || f.Cmd != protocol.CMD_CHASSIS_DRIVE || f.Len != 2 {
		t.Fatalf("%+v", f)
	}
}
