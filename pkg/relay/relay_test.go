package relay

import (
	"bytes"
	"encoding/binary"
	"encoding/json"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/vision/detect"
	"github.com/zombie-k/tinygo/vision/follow"
)

func TestSplitIntoAndReassembleOutOfOrderAndStaleMediaDrop(t *testing.T) {
	payload := bytes.Repeat([]byte("tinygo-v2-media-"), 200) // 3200B -> 3 chunks
	var reuse [][]byte
	chunks1, err := SplitInto(reuse, ChanMediaFrame, 10, payload, 1200)
	if err != nil || len(chunks1) != 3 {
		t.Fatalf("SplitInto len=%d err=%v", len(chunks1), err)
	}
	// 复用底层缓冲再切一帧（frameID=11）
	chunks2, err := SplitInto(chunks1, ChanMediaFrame, 11, payload, 1200)
	if err != nil || len(chunks2) != 3 {
		t.Fatalf("SplitInto reuse len=%d err=%v", len(chunks2), err)
	}

	r := NewReassembler(4, 250*time.Millisecond)
	now := time.Now()
	// 先交付 frameID=11（乱序 2,0,1）
	for _, idx := range []int{2, 0, 1} {
		pkt, err := DecodeChunk(chunks2[idx])
		if err != nil {
			t.Fatal(err)
		}
		got, done := r.Feed(pkt, now)
		if idx == 1 {
			if !done || !bytes.Equal(got, payload) {
				t.Fatalf("reassembled frame 11 mismatch: done=%v len=%d", done, len(got))
			}
		} else if done {
			t.Fatal("should not complete early")
		}
	}

	// 迟到旧帧 frameID=10（单分片或多分片）必须被单调 lastMediaFrameID 丢弃并统计！
	stalePkt, err := DecodeChunk(EncodeChunk(ChanMediaFrame, 10, 0, 1, []byte("old-frame")))
	if err != nil {
		t.Fatal(err)
	}
	if _, done := r.Feed(stalePkt, now); done {
		t.Fatal("stale media frame 10 should have been dropped")
	}
	st := r.Stats()
	if st.Completed != 1 || st.DroppedStaleMedia != 1 {
		t.Fatalf("unexpected stats: %+v", st)
	}
}

func TestCompactBinaryMediaFrameRoundtrip(t *testing.T) {
	tel := protocol.Telemetry{
		Mode:           protocol.MODE_OFFBOARD,
		Flags:          protocol.FLAG_ARMED | protocol.FLAG_IMU_OK,
		Flags2:         protocol.PackFlags2(true, false, protocol.MANEUVER_RUNNING),
		Throttle:       25,
		Turn:           -12,
		DistanceMM:     820,
		SensorBits:     protocol.PackSensorBits(protocol.SENSOR_IR_LEFT, 0x15),
		Level:          60,
		YawCentiDeg:    -450,
		SpeedL:         120,
		SpeedR:         118,
		SteerDeg:       95,
		SonarDeg:       90,
		GimbalYawDeg:   92,
		GimbalPitchDeg: 75,
		UptimeMs16:     12345,
		OdomDelta:      42,
	}
	cmd := follow.Command{Throttle: 25, Turn: -12, PitchSet: true, Pitch: 75, YawSet: true, Yaw: 92}
	dec := follow.Decision{State: "TRACK", Mode: follow.TrackCascade, HasSelected: true, SelectedIndex: 0, BoxDistMM: 1650}
	jpeg := []byte{0xFF, 0xD8, 0x01, 0x02, 0xFF, 0xD9}

	mf := MediaFrame{
		Meta: FrameMeta{
			TimestampMs: 1735000000123,
			Owner:       OwnerVision,
			Telemetry:   &tel,
			Vision: &VisionMeta{
				VisionMode: VisionTrack,
				Detector:   "yolo26pose(320x320)",
				FrameW:     640,
				FrameH:     480,
				FPS:        24.5,
				InferMs:    18.2,
				Boxes:      []detect.Box{{X: 100, Y: 80, W: 90, H: 200, Score: 0.91}},
				Decision:   &dec,
				Cmd:        &cmd,
			},
		},
		JPEG: jpeg,
	}

	raw, err := EncodeMediaFrame(mf)
	if err != nil {
		t.Fatal(err)
	}
	// 验证二进制布局：[u16 meta_len][meta_json][u8 tel_len=24][24B tel][jpeg]
	metaLen := int(binary.BigEndian.Uint16(raw[0:2]))
	if bytes.Contains(raw[2:2+metaLen], []byte(`"telemetry"`)) {
		t.Fatalf("meta_json must NOT serialize telemetry as JSON: %s", raw[2:2+metaLen])
	}
	if raw[2+metaLen] != protocol.TELEMETRY_LEN {
		t.Fatalf("raw_telemetry_len = %d, want %d", raw[2+metaLen], protocol.TELEMETRY_LEN)
	}

	got, err := DecodeMediaFrame(raw)
	if err != nil {
		t.Fatal(err)
	}
	if got.Meta.Telemetry == nil || *got.Meta.Telemetry != tel {
		t.Fatalf("decoded telemetry mismatch: got=%+v want=%+v", got.Meta.Telemetry, tel)
	}
	if got.Meta.Vision == nil || got.Meta.Vision.Cmd == nil || got.Meta.Vision.Cmd.Pitch != 75 {
		t.Fatalf("decoded vision meta mismatch: %+v", got.Meta.Vision)
	}
	if !bytes.Equal(got.JPEG, jpeg) {
		t.Fatalf("decoded jpeg mismatch: %x", got.JPEG)
	}
}

func TestAgentCmdRspReqIDWireContract(t *testing.T) {
	wantVideo := true
	cmd := AgentCmd{ReqID: 77, Op: OpSubscribe, WantVideo: &wantVideo, JPEGQuality: 75}
	raw, err := json.Marshal(cmd)
	if err != nil {
		t.Fatal(err)
	}
	var gotCmd AgentCmd
	if err := json.Unmarshal(raw, &gotCmd); err != nil {
		t.Fatal(err)
	}
	if gotCmd.ReqID != 77 || gotCmd.Op != OpSubscribe {
		t.Fatalf("AgentCmd roundtrip mismatch: %+v", gotCmd)
	}
	rsp := AgentRsp{ReqID: 77, OK: true, Owner: OwnerPC, VisionMode: VisionStream}
	rawRsp, err := json.Marshal(rsp)
	if err != nil {
		t.Fatal(err)
	}
	var gotRsp AgentRsp
	if err := json.Unmarshal(rawRsp, &gotRsp); err != nil {
		t.Fatal(err)
	}
	if gotRsp.ReqID != 77 || !gotRsp.OK || gotRsp.Owner != OwnerPC {
		t.Fatalf("AgentRsp roundtrip mismatch: %+v", gotRsp)
	}
}
