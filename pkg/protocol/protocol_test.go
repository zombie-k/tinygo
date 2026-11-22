package protocol

import (
	"bytes"
	"testing"
)

// 锁定 CRC-8/ATM 对一组手算数据的已知结果。
func TestCRC8Known(t *testing.T) {
	data := []byte{0x01, 0x01, 0x00, 0x01, 0x01, 0x00}
	if got := CRC8(data); got != 0x35 {
		t.Fatalf("CRC8 = 0x%02X, want 0x35", got)
	}
}

// 锁定空载荷 ping 请求的完整黄金帧字节序列。
func TestEncodePingGoldenFrame(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	want := []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x01, 0x00, 0x35, 0xED}
	if n != len(want) || !bytes.Equal(buf[:n], want) {
		t.Fatalf("frame = % X, want % X", buf[:n], want)
	}
}

// 验证编码后逐字节喂给解析器能还原字段与载荷。
func TestParserRoundTrip(t *testing.T) {
	payload := []byte{1, 2, 3, 4}
	p := NewPacket(TypeReq, DevChassis, CmdChassisSetDrive, 7, payload)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	parser := NewParser()
	var got Packet
	var ok bool
	for i := 0; i < n; i++ {
		if got, ok = parser.Feed(buf[i]); ok {
			break
		}
	}
	if !ok {
		t.Fatal("packet not parsed")
	}
	if got.Type != p.Type || got.Dev != p.Dev || got.Cmd != p.Cmd ||
		got.Seq != p.Seq || got.Len != p.Len || !bytes.Equal(got.Payload[:got.Len], payload) {
		t.Fatalf("roundtrip mismatch: %+v", got)
	}
}

// 验证同步头前的噪声（含半个 AA）不会阻止重新同步。
func TestParserResync(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 9, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	stream := append([]byte{0x00, 0xAA, 0xFF, 0xAA}, buf[:n]...)
	parser := NewParser()
	for _, b := range stream {
		if got, ok := parser.Feed(b); ok {
			if got.Seq != 9 || got.Cmd != CmdSystemPing {
				t.Fatalf("unexpected packet: %+v", got)
			}
			return
		}
	}
	t.Fatal("did not resync")
}

// 验证 CRC 被破坏的帧不会交付。
func TestParserBadCRC(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	buf[n-2] ^= 0xFF
	parser := NewParser()
	for i := 0; i < n; i++ {
		if _, ok := parser.Feed(buf[i]); ok {
			t.Fatal("corrupted frame accepted")
		}
	}
}

// 验证帧尾不是 0xED 时整帧被丢弃。
func TestParserBadTail(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	buf[n-1] = 0x00
	parser := NewParser()
	for i := 0; i < n; i++ {
		if _, ok := parser.Feed(buf[i]); ok {
			t.Fatal("bad tail accepted")
		}
	}
}

// 验证目标缓冲区不足时 Encode 返回 0 且不写入。
func TestEncodeSmallBuffer(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [4]byte
	if n := p.Encode(buf[:]); n != 0 {
		t.Fatalf("Encode small buffer = %d, want 0", n)
	}
}

// 验证遥测结构经编码、解析、解码后完全一致（含负数字段）。
func TestTelemetryRoundTrip(t *testing.T) {
	in := Telemetry{
		Mode:        2,
		Flags:       FlagReady | FlagPS2 | FlagAvoiding,
		Throttle:    -35,
		Turn:        42,
		DistanceMM:  1234,
		IRMask:      0x0003,
		TrackerMask: 0x0011,
		YawCentiDeg: -9000,
		SpeedL:      12,
		SpeedR:      -8,
	}
	p := NewTelemetryPacket(5, in)
	if p.Type != TypeEvt || p.Dev != DevSystem || p.Cmd != EvtTelemetry {
		t.Fatalf("telemetry header: %+v", p)
	}
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	parser := NewParser()
	var got Packet
	var ok bool
	for i := 0; i < n; i++ {
		if got, ok = parser.Feed(buf[i]); ok {
			break
		}
	}
	if !ok {
		t.Fatal("telemetry not parsed")
	}
	out, ok := ParseTelemetry(got)
	if !ok {
		t.Fatal("ParseTelemetry failed")
	}
	if out != in {
		t.Fatalf("telemetry mismatch:\n got %+v\nwant %+v", out, in)
	}
}

// 验证载荷不足 16 字节时遥测解析被拒绝。
func TestParseTelemetryShort(t *testing.T) {
	if _, ok := ParseTelemetry(NewPacket(TypeEvt, DevSystem, EvtTelemetry, 1, []byte{1, 2})); ok {
		t.Fatal("short telemetry accepted")
	}
}

// 验证 CRC-8/ATM 标准校验向量 "123456789" -> 0xF4。
func TestCRC8StandardVector(t *testing.T) {
	if got := CRC8([]byte("123456789")); got != 0xF4 {
		t.Fatalf("CRC8(\"123456789\") = 0x%02X, want 0xF4", got)
	}
}

// 锁定遥测帧的黄金字节序列，防止大端布局或有符号字段编码漂移。
func TestTelemetryGoldenFrame(t *testing.T) {
	in := Telemetry{
		Mode:        2,
		Flags:       FlagReady | FlagPS2 | FlagAvoiding,
		Throttle:    -35,
		Turn:        42,
		DistanceMM:  1234,
		IRMask:      0x0003,
		TrackerMask: 0x0011,
		YawCentiDeg: -9000,
		SpeedL:      12,
		SpeedR:      -8,
	}
	p := NewTelemetryPacket(5, in)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	want := []byte{
		0xAA, 0x55, 0x01, 0x03, 0x00, 0x20, 0x05, 0x10,
		0x02, 0x07, 0xDD, 0x2A, 0x04, 0xD2, 0x00, 0x03,
		0x00, 0x11, 0xDC, 0xD8, 0x00, 0x0C, 0xFF, 0xF8,
		0x8A, 0xED,
	}
	if n != 26 {
		t.Fatalf("Encode = %d, want 26", n)
	}
	if !bytes.Equal(buf[:n], want) {
		t.Fatalf("frame = % X, want % X", buf[:n], want)
	}
	payload := in.Payload()
	if !bytes.Equal(payload[:], want[8:24]) {
		t.Fatalf("payload = % X, want % X", payload[:], want[8:24])
	}
}

// 验证超长 LEN 帧被拒绝，且解析器随后能恢复并接收正常帧。
func TestParserRejectsOversizeLenAndResyncs(t *testing.T) {
	parser := NewParser()
	oversize := []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x01, 0x21}
	for _, b := range oversize {
		if pkt, ok := parser.Feed(b); ok {
			t.Fatalf("oversize LEN frame accepted: %+v", pkt)
		}
	}

	ping := []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x01, 0x00, 0x35, 0xED}
	var got Packet
	var ok bool
	for _, b := range ping {
		if got, ok = parser.Feed(b); ok {
			break
		}
	}
	if !ok {
		t.Fatal("parser did not resync after oversize LEN")
	}
	if got.Type != TypeReq || got.Dev != DevSystem || got.Cmd != CmdSystemPing ||
		got.Seq != 1 || got.Len != 0 {
		t.Fatalf("unexpected packet after resync: %+v", got)
	}
}

// 验证 32 字节满载帧（总长 42 字节）可正确编解码。
func TestMaxPayloadRoundTrip(t *testing.T) {
	payload := make([]byte, MaxPayload)
	for i := range payload {
		payload[i] = byte(i)
	}
	p := NewPacket(TypeReq, DevChassis, CmdChassisSetPID, 7, payload)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	if MaxFrameLen != 42 {
		t.Fatalf("MaxFrameLen = %d, want 42", MaxFrameLen)
	}
	if n != MaxFrameLen {
		t.Fatalf("Encode = %d, want %d", n, MaxFrameLen)
	}
	parser := NewParser()
	var got Packet
	var ok bool
	for i := 0; i < n; i++ {
		if got, ok = parser.Feed(buf[i]); ok {
			break
		}
	}
	if !ok {
		t.Fatal("max payload frame not parsed")
	}
	if got.Len != 32 {
		t.Fatalf("parsed Len = %d, want 32", got.Len)
	}
	if !bytes.Equal(got.Payload[:got.Len], payload) {
		t.Fatalf("payload = % X, want % X", got.Payload[:got.Len], payload)
	}
}

// 验证手工把 Len 改成 33 后 Encode 拒绝编码。
func TestEncodeRejectsOversizePacketLen(t *testing.T) {
	p := NewPacket(TypeReq, DevChassis, CmdChassisSetPID, 1, nil)
	p.Len = 33
	var buf [MaxFrameLen]byte
	if n := p.Encode(buf[:]); n != 0 {
		t.Fatalf("Encode with Len=33 = %d, want 0", n)
	}
}

// 验证构造时超长载荷被截断到 MaxPayload，而非报错或越界。
func TestNewPacketTruncatesOversizePayload(t *testing.T) {
	payload := make([]byte, 40)
	for i := range payload {
		payload[i] = byte(i)
	}
	p := NewPacket(TypeReq, DevChassis, CmdChassisSetPID, 1, payload)
	if p.Len != MaxPayload {
		t.Fatalf("Len = %d, want %d", p.Len, MaxPayload)
	}
	if !bytes.Equal(p.Payload[:], payload[:MaxPayload]) {
		t.Fatalf("payload = % X, want % X", p.Payload[:], payload[:MaxPayload])
	}
}

// 验证坏 CRC 帧之后紧跟的好帧仍能被解析（只交付 1 帧）。
func TestParserRecoversAfterBadCRC(t *testing.T) {
	bad := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var badBuf [MaxFrameLen]byte
	badN := bad.Encode(badBuf[:])
	badFrame := append([]byte(nil), badBuf[:badN]...)
	badFrame[badN-2] ^= 0xFF

	good := NewPacket(TypeReq, DevSystem, CmdSystemPing, 2, nil)
	var goodBuf [MaxFrameLen]byte
	goodN := good.Encode(goodBuf[:])

	stream := append(badFrame, goodBuf[:goodN]...)
	parser := NewParser()
	var got []Packet
	for _, b := range stream {
		if pkt, ok := parser.Feed(b); ok {
			got = append(got, pkt)
		}
	}
	if len(got) != 1 {
		t.Fatalf("parsed %d packets, want 1", len(got))
	}
	if got[0].Seq != 2 || got[0].Cmd != CmdSystemPing {
		t.Fatalf("unexpected packet: %+v", got[0])
	}
}

// 验证连续两帧背靠背发送时都能被顺序解析。
func TestBackToBackFrames(t *testing.T) {
	var stream []byte
	for _, seq := range []uint8{1, 2} {
		p := NewPacket(TypeReq, DevSystem, CmdSystemPing, seq, nil)
		var buf [MaxFrameLen]byte
		n := p.Encode(buf[:])
		stream = append(stream, buf[:n]...)
	}
	parser := NewParser()
	var got []Packet
	for _, b := range stream {
		if pkt, ok := parser.Feed(b); ok {
			got = append(got, pkt)
		}
	}
	if len(got) != 2 {
		t.Fatalf("parsed %d packets, want 2", len(got))
	}
	for i, wantSeq := range []uint8{1, 2} {
		if got[i].Seq != wantSeq || got[i].Cmd != CmdSystemPing {
			t.Fatalf("packet %d = %+v, want seq %d ping", i, got[i], wantSeq)
		}
	}
}
