package runtime

import (
	"bytes"
	"testing"

	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func TestUARTTxRingWrapDropAndZeroAllocs(t *testing.T) {
	var r UARTTxRing

	// 写入 100 字节后先消费 70 字节，制造尾指针跨环回绕条件
	p1 := bytes.Repeat([]byte{'A'}, 100)
	if !r.EnqueueFrame(p1) || r.Pending() != 100 {
		t.Fatalf("enqueue 100 failed: pending=%d", r.Pending())
	}
	start, n := r.NextChunk()
	if start != 0 || n != 100 {
		t.Fatalf("chunk1 = (%d,%d), want (0,100)", start, n)
	}
	r.Advance(70)
	if r.Pending() != 30 {
		t.Fatalf("after advance 70 pending=%d", r.Pending())
	}

	// 再写入 60 字节（跨过 128 边界：28B 在尾部 + 32B 在头部）
	p2 := make([]byte, 60)
	for i := range p2 {
		p2[i] = byte(i + 1)
	}
	if !r.EnqueueFrame(p2) || r.Pending() != 90 {
		t.Fatalf("wrap enqueue 60 failed: pending=%d", r.Pending())
	}

	// 剩余 38B，尝试写入 40B 帧必须整帧丢弃且不破坏已有数据
	if r.EnqueueFrame(make([]byte, 40)) {
		t.Fatal("oversized frame should be dropped atomically")
	}
	if r.Dropped() != 1 || r.Pending() != 90 {
		t.Fatalf("drop state wrong: dropped=%d pending=%d", r.Dropped(), r.Pending())
	}

	// 分两段连续 DMA 块全部读出并核对字节序列
	var out []byte
	for {
		s, l := r.NextChunk()
		if l == 0 {
			break
		}
		out = append(out, r.buf[s:s+l]...)
		r.Advance(l)
	}
	want := append(bytes.Repeat([]byte{'A'}, 30), p2...)
	if !bytes.Equal(out, want) {
		t.Fatalf("drained bytes mismatch: got len=%d want len=%d", len(out), len(want))
	}

	// 热路径零堆分配
	var frame [protocol.MAX_FRAME]byte
	allocs := testing.AllocsPerRun(200, func() {
		r.EnqueueFrame(frame[:34])
		_, l := r.NextChunk()
		r.Advance(l)
	})
	if allocs != 0 {
		t.Fatalf("UARTTxRing allocs = %v, want 0", allocs)
	}
}

func TestSonarFilterMedianAndGapReset(t *testing.T) {
	var f SonarFilter
	f.MaxGapMs = 200
	f.Push(500, 100)
	f.Push(50, 160) // 单点毛刺
	f.Push(520, 220)
	mm, ok := f.Reading(250, 200)
	if !ok || mm != 500 {
		t.Fatalf("median3 = (%d,%v), want (500,true)", mm, ok)
	}
	// 超窗无效
	if _, ok := f.Reading(500, 200); ok {
		t.Fatal("expected stale reading invalid")
	}
	// 超 MaxGapMs 后清空旧样本，首个近距障碍直接生效
	f.Push(180, 600)
	mm, ok = f.Reading(620, 200)
	if !ok || mm != 180 {
		t.Fatalf("after gap reset got (%d,%v), want (180,true)", mm, ok)
	}
}

func TestBuildTelemetryV2RoundTripAndZeroAllocs(t *testing.T) {
	cfg := control.Config{
		DefaultMode:  control.MODE_OFFBOARD,
		Caps:         control.CAP_STEER_SERVO | control.CAP_GIMBAL | control.CAP_ENCODERS | control.CAP_IMU,
		DefaultSteer: control.STEER_ACKERMANN,
		Speed:        control.SpeedConfig{Enabled: true, MaxPulsesL: 422, MaxPulsesR: 418},
	}
	st := control.NewState(&cfg)
	st.Armed = true
	st.PS2OK = true
	st.Level = 60
	st.Line.Active = true
	st.Maneuver.Status = control.MANEUVER_RUNNING

	in := control.Inputs{
		SonarValid:  true,
		SonarMM:     642,
		IRLeft:      true,
		Line:        [5]bool{true, false, true, false, false},
		IMUOK:       true,
		YawCentiDeg: 37500, // 环绕为 +1500
	}
	frame := control.DriveFrame{Throttle: 45, Turn: -12}
	snap := ServoSnapshot{
		SteerDeg:       105,
		SonarDeg:       90,
		GimbalYawDeg:   88,
		GimbalPitchDeg: 75,
	}

	tel := BuildTelemetry(&st, &in, frame, 310, 305, 42, 70000, true, true, snap)
	wire := protocol.EncodeTelemetry(tel, 9)
	dec, ok := protocol.DecodeTelemetry(wire)
	if !ok {
		t.Fatal("DecodeTelemetry failed")
	}
	if dec.SteerDeg != 105 || dec.GimbalPitchDeg != 75 || dec.GimbalYawDeg != 88 || dec.SonarDeg != 90 {
		t.Fatalf("servo fields corrupted: %+v", dec)
	}
	if dec.UptimeMs16 != uint16(70000&0xFFFF) || dec.OdomDelta != 42 {
		t.Fatalf("uptime/odom mismatch: uptime=%d odom=%d", dec.UptimeMs16, dec.OdomDelta)
	}
	if dec.ManeuverState() != protocol.MANEUVER_RUNNING || dec.Flags2&protocol.FLAG2_MAILBOX_OVF == 0 ||
		dec.Flags2&protocol.FLAG2_STEER_ACKERMANN == 0 {
		t.Fatalf("flags2 mismatch: 0x%02x", dec.Flags2)
	}
	if dec.YawCentiDeg != 1500 || dec.IRMask() != protocol.SENSOR_IR_LEFT || dec.LineMask() != 0b00101 {
		t.Fatalf("sensor/yaw mismatch: yaw=%d ir=%d line=%05b", dec.YawCentiDeg, dec.IRMask(), dec.LineMask())
	}

	var raw [protocol.MAX_FRAME]byte
	allocs := testing.AllocsPerRun(200, func() {
		tt := BuildTelemetry(&st, &in, frame, 310, 305, 42, 70000, true, false, snap)
		f := protocol.EncodeTelemetry(tt, 1)
		_ = protocol.Encode(f, raw[:])
	})
	if allocs != 0 {
		t.Fatalf("BuildTelemetry+Encode allocs = %v, want 0", allocs)
	}
}
