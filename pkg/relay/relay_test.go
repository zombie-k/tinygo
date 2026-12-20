package relay

import (
	"bytes"
	"encoding/json"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

func TestSplitAndReassembleOutOfOrderAndDuplicate(t *testing.T) {
	payload := make([]byte, 35000) // ~30 chunks at 1200B MTU
	for i := range payload {
		payload[i] = byte((i*31 + 7) & 0xFF)
	}
	chunks, err := Split(ChanMediaFrame, 42, payload, DefaultMTU)
	if err != nil {
		t.Fatalf("Split: %v", err)
	}
	if len(chunks) != 30 {
		t.Fatalf("got %d chunks, want 30", len(chunks))
	}

	r := NewReassembler(4, 250*time.Millisecond)
	now := time.Unix(100, 0)

	// 逆序 + 重复喂入
	var got []byte
	var done bool
	for i := len(chunks) - 1; i >= 0; i-- {
		pkt, err := DecodeChunk(chunks[i])
		if err != nil {
			t.Fatalf("DecodeChunk %d: %v", i, err)
		}
		if i == 5 {
			// 重复分片必须幂等忽略
			if _, ok := r.Feed(pkt, now); ok {
				t.Fatalf("completed early on duplicate")
			}
		}
		got, done = r.Feed(pkt, now)
		if i > 0 && done {
			t.Fatalf("completed early at i=%d", i)
		}
	}
	if !done || !bytes.Equal(got, payload) {
		t.Fatalf("reassembled mismatch: done=%v len=%d want=%d", done, len(got), len(payload))
	}
}

func TestReassemblerDropsIncompleteFrameWithoutBlockingNext(t *testing.T) {
	r := NewReassembler(2, 200*time.Millisecond)
	t0 := time.Unix(100, 0)

	// Frame 1 丢掉第 1 片，永远不齐
	f1, _ := Split(ChanMediaFrame, 1, bytes.Repeat([]byte("A"), 3000), 1200)
	p0, _ := DecodeChunk(f1[0])
	p2, _ := DecodeChunk(f1[2])
	if _, ok := r.Feed(p0, t0); ok {
		t.Fatal("f1 should not complete")
	}
	if _, ok := r.Feed(p2, t0.Add(5*time.Millisecond)); ok {
		t.Fatal("f1 should not complete with missing chunk 1")
	}

	// Frame 2 完整到达，必须干净输出且不混入 Frame 1 的任何字节
	want2 := bytes.Repeat([]byte("B"), 2800)
	f2, _ := Split(ChanMediaFrame, 2, want2, 1200)
	var got []byte
	var done bool
	for _, raw := range f2 {
		pkt, _ := DecodeChunk(raw)
		got, done = r.Feed(pkt, t0.Add(20*time.Millisecond))
	}
	if !done || !bytes.Equal(got, want2) {
		t.Fatalf("f2 corrupted by dropped f1: done=%v len=%d", done, len(got))
	}
}

func TestMediaFrameRoundtrip(t *testing.T) {
	jpeg := []byte{0xFF, 0xD8, 0xFF, 0xE0, 0x01, 0x02, 0xFF, 0xD9}
	in := MediaFrame{
		Meta: FrameMeta{
			TimestampMs: 1733480000123,
			Owner:       OwnerVision,
			Telemetry: &protocol.Telemetry{
				Mode: protocol.MODE_OFFBOARD, Flags: protocol.FLAG_ARMED, DistanceMM: 650, Level: 50,
				Flags2: protocol.FLAG2_CLOSED_LOOP | protocol.FLAG2_HAS_GIMBAL_YAW,
				PWML:   22, PWMR: 20, PitchDeg: 88, YawDeg: 104, SonarDeg: 90,
			},
			Vision: &VisionMeta{
				VisionMode: string(VisionTrack), Detector: "ultraface", TrackMode: "gimbal", State: "TRACK",
				FrameW: 640, FrameH: 480, FPS: 29.5,
				TargetPitch: 88, TargetYawSet: true, TargetYaw: 104,
				YawKp: 65, YawKd: 14,
			},
		},
		JPEG: jpeg,
	}
	raw, err := EncodeMediaFrame(in)
	if err != nil {
		t.Fatalf("EncodeMediaFrame: %v", err)
	}
	out, err := DecodeMediaFrame(raw)
	if err != nil {
		t.Fatalf("DecodeMediaFrame: %v", err)
	}
	if out.Meta.Owner != OwnerVision || out.Meta.Telemetry == nil ||
		out.Meta.Telemetry.DistanceMM != 650 || out.Meta.Telemetry.YawDeg != 104 ||
		out.Meta.Vision == nil || out.Meta.Vision.TargetYaw != 104 || out.Meta.Vision.Detector != "ultraface" || out.Meta.Vision.VisionMode != string(VisionTrack) {
		t.Fatalf("meta mismatch: %+v", out.Meta)
	}
	if !bytes.Equal(out.JPEG, jpeg) {
		t.Fatalf("jpeg mismatch: got %x want %x", out.JPEG, jpeg)
	}
}

func TestJSONWireContract(t *testing.T) {
	wantVideo := true
	kp := 65.0
	kd := 14.0
	cmdRaw, err := json.Marshal(AgentCmd{
		Op:          OpSetVision,
		WantVideo:   &wantVideo,
		JPEGQuality: 75,
		Owner:       OwnerVision,
		VisionMode:  VisionDetect,
		TrackMode:   "gimbal",
		YawKp:       &kp,
		YawKd:       &kd,
		PitchKp:     &kp,
		PitchKd:     &kd,
	})
	if err != nil {
		t.Fatalf("marshal AgentCmd: %v", err)
	}
	var cmdMap map[string]any
	if err := json.Unmarshal(cmdRaw, &cmdMap); err != nil {
		t.Fatalf("unmarshal AgentCmd: %v", err)
	}
	for _, k := range []string{"op", "want_video", "jpeg_quality", "owner", "vision_mode", "track_mode", "yaw_kp", "yaw_kd", "pitch_kp", "pitch_kd"} {
		if _, ok := cmdMap[k]; !ok {
			t.Fatalf("AgentCmd missing json key %q in %s", k, string(cmdRaw))
		}
	}

	rspRaw, err := json.Marshal(AgentRsp{
		OK: true, Error: "none", Owner: OwnerPC, HasVision: true, HasDetector: true, VisionMode: VisionDetect,
		TrackMode: "gimbal", YawKp: 65, YawKd: 14, PitchKp: 50, PitchKd: 10,
	})
	if err != nil {
		t.Fatalf("marshal AgentRsp: %v", err)
	}
	var rspMap map[string]any
	if err := json.Unmarshal(rspRaw, &rspMap); err != nil {
		t.Fatalf("unmarshal AgentRsp: %v", err)
	}
	for _, k := range []string{"ok", "error", "owner", "has_vision", "has_detector", "vision_mode", "track_mode", "yaw_kp", "yaw_kd", "pitch_kp", "pitch_kd"} {
		if _, ok := rspMap[k]; !ok {
			t.Fatalf("AgentRsp missing json key %q in %s", k, string(rspRaw))
		}
	}
}
