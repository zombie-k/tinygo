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
	// 防止回归 P0-2：JSON 线缆中水平云台角固定为 "gimbal_yaw_deg"，不得出现歧义键 "yaw_deg"。
	if !bytes.Contains(raw, []byte(`"gimbal_yaw_deg":104`)) || bytes.Contains(raw, []byte(`"yaw_deg"`)) {
		t.Fatalf("unexpected telemetry JSON key in media frame: %s", raw)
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

	boxNoKP, err := json.Marshal(VisionBox{X: 10, Y: 20, W: 30, H: 40, Score: 0.9})
	if err != nil {
		t.Fatalf("marshal VisionBox without keypoints: %v", err)
	}
	if bytes.Contains(boxNoKP, []byte(`"keypoints"`)) {
		t.Fatalf("VisionBox with nil keypoints must omit json key, got %s", string(boxNoKP))
	}

	boxWithKP, err := json.Marshal(VisionBox{
		X: 10, Y: 20, W: 30, H: 40, Score: 0.9,
		Keypoints: [][3]float64{{15.5, 25.2, 0.951}},
	})
	if err != nil {
		t.Fatalf("marshal VisionBox with keypoints: %v", err)
	}
	var boxMap map[string]any
	if err := json.Unmarshal(boxWithKP, &boxMap); err != nil {
		t.Fatalf("unmarshal VisionBox: %v", err)
	}
	for _, k := range []string{"x", "y", "w", "h", "score", "keypoints"} {
		if _, ok := boxMap[k]; !ok {
			t.Fatalf("VisionBox missing json key %q in %s", k, string(boxWithKP))
		}
	}
}

func TestMediaFrameKeypointsRoundtripAndOmitEmpty(t *testing.T) {
	face5 := [][3]float64{
		{100.5, 80.2, 0.951},
		{140.5, 80.4, 0.951},
		{120.1, 102.3, 0.951},
		{105.0, 125.6, 0.951},
		{136.2, 125.8, 0.951},
	}
	pose17 := make([][3]float64, 17)
	for i := range pose17 {
		pose17[i] = [3]float64{float64(200 + i*5), float64(100 + i*8), 0.85}
	}

	in := MediaFrame{
		Meta: FrameMeta{
			TimestampMs: 1733480000456,
			Owner:       OwnerPC,
			Vision: &VisionMeta{
				VisionMode: string(VisionDetect), Detector: "yolo26pose", State: "DETECT",
				FrameW: 640, FrameH: 480,
				Boxes: []VisionBox{
					{X: 80, Y: 60, W: 80, H: 90, Score: 0.95, Keypoints: face5},
					{X: 190, Y: 90, W: 120, H: 260, Score: 0.88, Keypoints: pose17},
					{X: 10, Y: 10, W: 40, H: 40, Score: 0.72},
				},
			},
		},
		JPEG: []byte{0xFF, 0xD8, 0xFF, 0xD9},
	}
	raw, err := EncodeMediaFrame(in)
	if err != nil {
		t.Fatalf("EncodeMediaFrame: %v", err)
	}
	out, err := DecodeMediaFrame(raw)
	if err != nil {
		t.Fatalf("DecodeMediaFrame: %v", err)
	}
	if out.Meta.Vision == nil || len(out.Meta.Vision.Boxes) != 3 {
		t.Fatalf("unexpected boxes: %+v", out.Meta.Vision)
	}
	if len(out.Meta.Vision.Boxes[0].Keypoints) != 5 || out.Meta.Vision.Boxes[0].Keypoints[2] != face5[2] {
		t.Fatalf("face5 keypoints mismatch: %+v", out.Meta.Vision.Boxes[0].Keypoints)
	}
	if len(out.Meta.Vision.Boxes[1].Keypoints) != 17 || out.Meta.Vision.Boxes[1].Keypoints[16] != pose17[16] {
		t.Fatalf("pose17 keypoints mismatch: %+v", out.Meta.Vision.Boxes[1].Keypoints)
	}
	if out.Meta.Vision.Boxes[2].Keypoints != nil {
		t.Fatalf("expected nil keypoints on box 2, got %+v", out.Meta.Vision.Boxes[2].Keypoints)
	}

	// 无关键点帧的线缆 JSON 不得包含 "keypoints" 键（零增量开销）
	plain := MediaFrame{
		Meta: FrameMeta{
			TimestampMs: 1733480000789,
			Owner:       OwnerPC,
			Vision: &VisionMeta{
				VisionMode: string(VisionDetect), Detector: "yolo", State: "DETECT",
				FrameW: 640, FrameH: 480,
				Boxes: []VisionBox{{X: 10, Y: 20, W: 30, H: 40, Score: 0.9}},
			},
		},
	}
	plainRaw, err := EncodeMediaFrame(plain)
	if err != nil {
		t.Fatalf("EncodeMediaFrame plain: %v", err)
	}
	if bytes.Contains(plainRaw[4:], []byte(`"keypoints"`)) {
		t.Fatalf("plain frame must omit keypoints key, got %s", string(plainRaw[4:]))
	}
}

func TestEncodeChunkRejectsOversizedPayload(t *testing.T) {
	oversized := make([]byte, 0xFFFF+1)
	if got := EncodeChunk(ChanProtoTx, 1, 0, 1, oversized); got != nil {
		t.Fatalf("expected nil for oversized chunk payload, got len=%d", len(got))
	}
}
