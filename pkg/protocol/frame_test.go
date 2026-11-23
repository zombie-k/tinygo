package protocol

import (
	"bytes"
	"testing"
)

// goldenPing 是协议设计中的参考帧：
// AA 55 01 01 00 01 2A 00 0C ED（REQ System.Ping，seq 0x2A，无载荷）。
var goldenPing = []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x2A, 0x00, 0x0C, 0xED}

// 验证 CRC-8 在标准串 "123456789" 上得到 0xF4（poly 0x07、init 0）。
func TestCRC8Golden(t *testing.T) {
	if got := CRC8([]byte("123456789")); got != 0xF4 {
		t.Fatalf("crc=%02X", got)
	}
}

// 验证编码结果与设计给出的 golden 字节序列逐字节一致。
func TestEncodeGoldenPing(t *testing.T) {
	f := NewFrame(TypeReq, DevSystem, CmdSystemPing, 0x2A, nil)
	var buf [MaxFrame]byte
	n := Encode(f, buf[:])
	want := []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x2A, 0x00, 0x0C, 0xED}
	if n != len(want) || string(buf[:n]) != string(want) {
		t.Fatalf("n=%d % X", n, buf[:n])
	}
}

// 验证逐字节喂入 golden 帧后能解析出正确的头字段。
func TestDecodeGoldenPing(t *testing.T) {
	d := NewDecoder()
	var got Frame
	var ok bool
	for _, b := range goldenPing {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok {
		t.Fatal("golden ping did not decode")
	}
	if got.Type != TypeReq || got.Dev != DevSystem || got.Cmd != CmdSystemPing || got.Seq != 0x2A || got.Len != 0 {
		t.Fatalf("decoded %+v", got)
	}
}

// 验证 CRC 错误的帧被丢弃，随后紧邻的合法帧能被重新同步解析。
func TestDecoderBadCRCResync(t *testing.T) {
	d := NewDecoder()
	bad := []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x2A, 0x00, 0xFF, 0xED, 0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x2A, 0x00, 0x0C, 0xED}
	var got Frame
	var ok bool
	for _, b := range bad {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CmdSystemPing {
		t.Fatalf("ok=%v %+v", ok, got)
	}
}

// 验证坏 VER、坏 TAIL、LEN 超上限三种错误帧都会触发重同步，下一帧仍可解析。
func TestDecoderResyncAfterInvalidFrame(t *testing.T) {
	cases := []struct {
		name   string
		mutate func(p []byte)
	}{
		{"bad version", func(p []byte) { p[2] = 0x02 }},
		{"bad tail", func(p []byte) { p[len(p)-1] = 0x00 }},
		{"len over max", func(p []byte) { p[7] = MaxPayload + 1 }},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			d := NewDecoder()
			bad := append([]byte(nil), goldenPing...)
			tc.mutate(bad)
			var got Frame
			var ok bool
			for _, b := range append(bad, goldenPing...) {
				if got, ok = d.Feed(b); ok {
					break
				}
			}
			if !ok || got.Cmd != CmdSystemPing {
				t.Fatalf("ok=%v %+v", ok, got)
			}
		})
	}
}

func TestDecoderResyncWhenFailureByteIsSync0(t *testing.T) {
	// 坏 VER 字节恰好是 Sync0 时，不能被丢弃而吞掉紧随其后的 AA 55。
	d := NewDecoder()
	stream := []byte{0xAA, 0x55, 0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x2A, 0x00, 0x0C, 0xED}
	var got Frame
	var ok bool
	for _, b := range stream {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CmdSystemPing {
		t.Fatalf("ok=%v %+v", ok, got)
	}
}

// 验证截断帧（缺 TAIL）不会产出 Frame，且后续完整帧仍可解码。
func TestDecoderTruncatedFrameDoesNotEmit(t *testing.T) {
	d := NewDecoder()
	for _, b := range goldenPing[:len(goldenPing)-1] {
		if _, ok := d.Feed(b); ok {
			t.Fatal("truncated frame produced a Frame")
		}
	}
	// 下一合法帧以 AA 开头；即使解码器正等 TAIL，也必须被重新武装。
	var got Frame
	var ok bool
	for _, b := range goldenPing {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CmdSystemPing {
		t.Fatalf("ok=%v %+v", ok, got)
	}
}

// 验证含残缺同步序列与截断帧头的噪声不产出帧，且之后仍能同步。
func TestDecoderNoiseDoesNotEmit(t *testing.T) {
	d := NewDecoder()
	// 噪声包含不完整同步序列和截断的帧头。
	noise := []byte{0x00, 0xFF, 0xAA, 0x13, 0x55, 0xAA, 0xAA, 0x55, 0x02, 0x99, 0xAA}
	for _, b := range noise {
		if _, ok := d.Feed(b); ok {
			t.Fatal("noise produced a Frame")
		}
	}
	var got Frame
	var ok bool
	for _, b := range goldenPing {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CmdSystemPing {
		t.Fatalf("ok=%v %+v", ok, got)
	}
}

// 用 2560 个任意字节做模糊式回归，验证解码器不 panic、不越界。
func TestDecoderNeverPanicsOnArbitraryBytes(t *testing.T) {
	d := NewDecoder()
	for i := 0; i < 2048; i++ {
		d.Feed(byte(i*73 + 11))
	}
	for i := 0; i < 256; i++ {
		d.Feed(byte(i))
	}
	for i := 0; i < 256; i++ {
		d.Feed(byte(255 - i))
	}
}

// 验证 Decoder 零值无需构造即可直接解码。
func TestDecoderZeroValueUsable(t *testing.T) {
	var d Decoder
	var got Frame
	var ok bool
	for _, b := range goldenPing {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CmdSystemPing {
		t.Fatalf("ok=%v %+v", ok, got)
	}
}

// 验证 dst 容量不足（9 字节）或为 nil 时 Encode 返回 0 而不是部分写入。
func TestEncodeTooSmall(t *testing.T) {
	f := NewFrame(TypeReq, DevSystem, CmdSystemPing, 0x2A, nil)
	var small [9]byte // golden 帧需要 10 字节
	if n := Encode(f, small[:]); n != 0 {
		t.Fatalf("n=%d, want 0 for undersized buffer", n)
	}
	if n := Encode(f, nil); n != 0 {
		t.Fatalf("n=%d, want 0 for nil buffer", n)
	}
}

// 验证手工构造的 Len>MaxPayload 帧被 Encode 拒绝（防止越界读 Payload）。
func TestEncodeRejectsOversizedLen(t *testing.T) {
	var buf [MaxFrame]byte
	f := Frame{Len: MaxPayload + 1}
	if n := Encode(f, buf[:]); n != 0 {
		t.Fatalf("n=%d, want 0 for LEN > MaxPayload", n)
	}
}

// 验证 NewFrame 深拷贝载荷（调用方改写源数组不影响帧），且超长载荷被截断。
func TestNewFrameCopiesPayload(t *testing.T) {
	var src [MaxPayload]byte
	for i := range src {
		src[i] = byte(i + 1)
	}
	f := NewFrame(TypeReq, DevChassis, CmdChassisDrive, 3, src[:])
	for i := range src {
		src[i] = 0xEE
	}
	if f.Len != MaxPayload {
		t.Fatalf("Len=%d, want %d", f.Len, MaxPayload)
	}
	for i := 0; i < MaxPayload; i++ {
		if f.Payload[i] != byte(i+1) {
			t.Fatalf("Payload[%d]=%02X, want %02X (payload must be copied)", i, f.Payload[i], byte(i+1))
		}
	}

	var big [MaxPayload + 8]byte
	for i := range big {
		big[i] = 0x5A
	}
	g := NewFrame(TypeReq, DevChassis, CmdChassisDrive, 4, big[:])
	if g.Len != MaxPayload {
		t.Fatalf("oversized payload Len=%d, want truncation to %d", g.Len, MaxPayload)
	}
}

// 对 LEN=0..32 的每种长度做编码→解码往返，验证长度公式 8+n+2 与载荷内容。
func TestPayloadLengthRoundTrip(t *testing.T) {
	var payload [MaxPayload]byte
	for i := range payload {
		payload[i] = byte(i*7 + 3)
	}
	var buf [MaxFrame]byte
	for n := 0; n <= MaxPayload; n++ {
		f := NewFrame(TypeRsp, DevChassis, CmdChassisDrive, byte(n), payload[:n])
		gotN := Encode(f, buf[:])
		if gotN != 8+n+2 {
			t.Fatalf("len %d: Encode=%d, want %d", n, gotN, 8+n+2)
		}
		d := NewDecoder()
		var got Frame
		var ok bool
		for _, b := range buf[:gotN] {
			if got, ok = d.Feed(b); ok {
				break
			}
		}
		if !ok {
			t.Fatalf("len %d: did not decode", n)
		}
		if got.Type != f.Type || got.Dev != f.Dev || got.Cmd != f.Cmd || got.Seq != f.Seq || got.Len != f.Len {
			t.Fatalf("len %d: got %+v, want %+v", n, got, f)
		}
		if !bytes.Equal(got.Payload[:got.Len], payload[:n]) {
			t.Fatalf("len %d: payload mismatch", n)
		}
	}
}

// 验证满载荷帧恰好 42 字节且头尾字段正确（MaxFrame 边界）。
func TestMaxFrameSize(t *testing.T) {
	var payload [MaxPayload]byte
	f := NewFrame(TypeReq, DevChassis, CmdChassisWheel, 1, payload[:])
	var buf [MaxFrame]byte
	if n := Encode(f, buf[:]); n != MaxFrame {
		t.Fatalf("n=%d, want MaxFrame=%d", n, MaxFrame)
	}
	if buf[0] != Sync0 || buf[1] != Sync1 || buf[2] != Version || buf[7] != MaxPayload || buf[MaxFrame-1] != Tail {
		t.Fatalf("malformed max frame: % X", buf[:])
	}
}

// 用固定输入核对遥测 16 字节布局：端序、补码负数（-20、-9000、-100）与无效值约定。
func TestTelemetryGoldenLayout(t *testing.T) {
	in := Telemetry{Mode: 2, Flags: 0x05, Throttle: 40, Turn: -20, DistanceMM: 1234, IRMask: 3, LineMask: 0x1F, YawCenti: -9000, EncL: 100, EncR: -100}
	f := EncodeTelemetry(in, 7)
	if f.Type != TypeEvt || f.Dev != DevSystem || f.Cmd != CmdEvtTelemetry || f.Seq != 7 || f.Len != 16 {
		t.Fatalf("frame header %+v", f)
	}
	want := []byte{0x02, 0x05, 0x28, 0xEC, 0x04, 0xD2, 0x00, 0x03, 0x00, 0x1F, 0xDC, 0xD8, 0x00, 0x64, 0xFF, 0x9C}
	if !bytes.Equal(f.Payload[:16], want) {
		t.Fatalf("payload % X, want % X", f.Payload[:16], want)
	}
}

// 验证遥测编码后再解码得到完全相同的结构体（含负数字段）。
func TestTelemetryRoundTrip(t *testing.T) {
	in := Telemetry{Mode: 2, Flags: 0x05, Throttle: 40, Turn: -20, DistanceMM: 1234, IRMask: 3, LineMask: 0x1F, YawCenti: -9000, EncL: 100, EncR: -100}
	out, ok := DecodeTelemetry(EncodeTelemetry(in, 7))
	if !ok || out != in {
		t.Fatalf("ok=%v out=%+v", ok, out)
	}
}

// 验证 LEN 不是 16 的载荷一律拒绝解析，避免错位读取。
func TestDecodeTelemetryRejectsWrongLength(t *testing.T) {
	var p [MaxPayload]byte
	for _, n := range []uint8{0, 1, 15, 17, 32} {
		if _, ok := DecodeTelemetry(Frame{Len: n, Payload: p}); ok {
			t.Fatalf("Len=%d decoded, want false", n)
		}
	}
}

// 锁定所有 DEV/CMD/结果码编号：编号是线上协议，改动必须显式更新此表。
func TestCommandConstantValues(t *testing.T) {
	cases := []struct {
		name string
		got  uint8
		want uint8
	}{
		{"DevSystem", DevSystem, 0x00},
		{"DevChassis", DevChassis, 0x01},
		{"DevSteering", DevSteering, 0x02},
		{"DevSonar", DevSonar, 0x03},
		{"DevTracker", DevTracker, 0x04},
		{"DevIMU", DevIMU, 0x05},
		{"CmdSystemStop", CmdSystemStop, 0x00},
		{"CmdSystemPing", CmdSystemPing, 0x01},
		{"CmdSystemStatus", CmdSystemStatus, 0x02},
		{"CmdSystemSetMode", CmdSystemSetMode, 0x10},
		{"CmdSystemSetReady", CmdSystemSetReady, 0x11},
		{"CmdSystemSetTelemetry", CmdSystemSetTelemetry, 0x12},
		{"CmdSystemReset", CmdSystemReset, 0xFF},
		{"CmdChassisStop", CmdChassisStop, 0x00},
		{"CmdChassisDrive", CmdChassisDrive, 0x01},
		{"CmdChassisWheel", CmdChassisWheel, 0x02},
		{"CmdChassisSetPID", CmdChassisSetPID, 0x03},
		{"CmdChassisSetLevel", CmdChassisSetLevel, 0x04},
		{"CmdSteeringAngle", CmdSteeringAngle, 0x01},
		{"CmdSteeringPulse", CmdSteeringPulse, 0x02},
		{"CmdSteeringCenter", CmdSteeringCenter, 0x03},
		{"CmdSonarRead", CmdSonarRead, 0x01},
		{"CmdSonarSetServo", CmdSonarSetServo, 0x02},
		{"CmdTrackerRead", CmdTrackerRead, 0x01},
		{"CmdIMUReadYaw", CmdIMUReadYaw, 0x01},
		{"CmdIMUResetYaw", CmdIMUResetYaw, 0x02},
		{"CmdEvtTelemetry", CmdEvtTelemetry, 0x20},
		{"CmdEvtObstacle", CmdEvtObstacle, 0x21},
		{"CmdEvtModeChanged", CmdEvtModeChanged, 0x22},
		{"CmdEvtError", CmdEvtError, 0x23},
		{"ResultOK", ResultOK, 0},
		{"ResultBadFrame", ResultBadFrame, 1},
		{"ResultUnknownCmd", ResultUnknownCmd, 2},
		{"ResultBadParam", ResultBadParam, 3},
		{"ResultBusy", ResultBusy, 4},
		{"ResultNotArmed", ResultNotArmed, 5},
		{"ResultUnsupported", ResultUnsupported, 6},
	}
	for _, tc := range cases {
		if tc.got != tc.want {
			t.Errorf("%s=%#02X, want %#02X", tc.name, tc.got, tc.want)
		}
	}
}

// 用 testing.AllocsPerRun 强制热路径零分配契约：Encode、Feed、EncodeTelemetry。
func TestHotPathDoesNotAllocate(t *testing.T) {
	f := NewFrame(TypeReq, DevChassis, CmdChassisDrive, 1, []byte{50, 10})
	var buf [MaxFrame]byte
	n := Encode(f, buf[:])
	var stream [MaxFrame]byte
	copy(stream[:], buf[:n])

	var d Decoder
	if got := testing.AllocsPerRun(1000, func() { Encode(f, buf[:]) }); got != 0 {
		t.Errorf("Encode allocates %v per run", got)
	}
	allDecoded := true
	if got := testing.AllocsPerRun(1000, func() {
		var ok bool
		decoded := false
		for _, b := range stream[:n] {
			if _, ok = d.Feed(b); ok {
				decoded = true
				break
			}
		}
		if !decoded {
			allDecoded = false
		}
	}); got != 0 {
		t.Errorf("Feed allocates %v per run", got)
	}
	if !allDecoded {
		t.Fatal("decoder failed to decode the frame in some runs")
	}
	tel := Telemetry{Mode: 1, DistanceMM: 100, YawCenti: -1}
	if got := testing.AllocsPerRun(1000, func() { EncodeTelemetry(tel, 1) }); got != 0 {
		t.Errorf("EncodeTelemetry allocates %v per run", got)
	}
}

// 锁定同步头、版本、帧尾、类型与尺寸常量，防止协议常量被误改。
func TestFrameConstants(t *testing.T) {
	if Sync0 != 0xAA || Sync1 != 0x55 || Version != 0x01 || Tail != 0xED {
		t.Fatalf("sync/version/tail constants wrong: %02X %02X %02X %02X", Sync0, Sync1, Version, Tail)
	}
	if TypeReq != 0x01 || TypeRsp != 0x02 || TypeEvt != 0x03 {
		t.Fatalf("type constants wrong: %02X %02X %02X", TypeReq, TypeRsp, TypeEvt)
	}
	if MaxPayload != 32 || MaxFrame != 42 {
		t.Fatalf("size constants wrong: %d %d", MaxPayload, MaxFrame)
	}
}
