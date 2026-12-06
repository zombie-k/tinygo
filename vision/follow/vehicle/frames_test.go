package vehicle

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

func TestPitchAndGimbalFrames(t *testing.T) {
	pf, err := PitchFrame(4, 77)
	if err != nil {
		t.Fatal(err)
	}
	if pf.Dev != protocol.DEV_STEERING || pf.Cmd != protocol.CMD_STEERING_ANGLE || pf.Len != 1 || pf.Payload[0] != 77 || pf.Seq != 4 {
		t.Fatalf("pitch frame %+v", pf)
	}
	clamped, err := PitchFrame(1, 200)
	if err != nil || clamped.Payload[0] != 180 {
		t.Fatalf("%+v %v", clamped, err)
	}

	gf, err := GimbalFrame(7, 82, 118)
	if err != nil {
		t.Fatal(err)
	}
	if gf.Dev != protocol.DEV_STEERING || gf.Cmd != protocol.CMD_STEERING_GIMBAL || gf.Len != 2 ||
		gf.Payload[0] != 82 || gf.Payload[1] != 118 || gf.Seq != 7 {
		t.Fatalf("gimbal frame %+v", gf)
	}
}
