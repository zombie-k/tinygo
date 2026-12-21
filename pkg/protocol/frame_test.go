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
	f := NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A, nil)
	var buf [MAX_FRAME]byte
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
	if got.Type != TYPE_REQ || got.Dev != DEV_SYSTEM || got.Cmd != CMD_SYSTEM_PING || got.Seq != 0x2A || got.Len != 0 {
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
	if !ok || got.Cmd != CMD_SYSTEM_PING {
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
		{"len over max", func(p []byte) { p[7] = MAX_PAYLOAD + 1 }},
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
			if !ok || got.Cmd != CMD_SYSTEM_PING {
				t.Fatalf("ok=%v %+v", ok, got)
			}
		})
	}
}

func TestDecoderResyncWhenFailureByteIsSync0(t *testing.T) {
	// 坏 VER 字节恰好是 SYNC0 时，不能被丢弃而吞掉紧随其后的 AA 55。
	d := NewDecoder()
	stream := []byte{0xAA, 0x55, 0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x2A, 0x00, 0x0C, 0xED}
	var got Frame
	var ok bool
	for _, b := range stream {
		if got, ok = d.Feed(b); ok {
			break
		}
	}
	if !ok || got.Cmd != CMD_SYSTEM_PING {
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
	if !ok || got.Cmd != CMD_SYSTEM_PING {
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
	if !ok || got.Cmd != CMD_SYSTEM_PING {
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
	if !ok || got.Cmd != CMD_SYSTEM_PING {
		t.Fatalf("ok=%v %+v", ok, got)
	}
}

// 验证 dst 容量不足（9 字节）或为 nil 时 Encode 返回 0 而不是部分写入。
func TestEncodeTooSmall(t *testing.T) {
	f := NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_PING, 0x2A, nil)
	var small [9]byte // golden 帧需要 10 字节
	if n := Encode(f, small[:]); n != 0 {
		t.Fatalf("n=%d, want 0 for undersized buffer", n)
	}
	if n := Encode(f, nil); n != 0 {
		t.Fatalf("n=%d, want 0 for nil buffer", n)
	}
}

// 验证手工构造的 Len>MAX_PAYLOAD 帧被 Encode 拒绝（防止越界读 Payload）。
func TestEncodeRejectsOversizedLen(t *testing.T) {
	var buf [MAX_FRAME]byte
	f := Frame{Len: MAX_PAYLOAD + 1}
	if n := Encode(f, buf[:]); n != 0 {
		t.Fatalf("n=%d, want 0 for LEN > MAX_PAYLOAD", n)
	}
}

// 验证 NewFrame 深拷贝载荷（调用方改写源数组不影响帧），且超长载荷被截断。
func TestNewFrameCopiesPayload(t *testing.T) {
	var src [MAX_PAYLOAD]byte
	for i := range src {
		src[i] = byte(i + 1)
	}
	f := NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, 3, src[:])
	for i := range src {
		src[i] = 0xEE
	}
	if f.Len != MAX_PAYLOAD {
		t.Fatalf("Len=%d, want %d", f.Len, MAX_PAYLOAD)
	}
	for i := 0; i < MAX_PAYLOAD; i++ {
		if f.Payload[i] != byte(i+1) {
			t.Fatalf("Payload[%d]=%02X, want %02X (payload must be copied)", i, f.Payload[i], byte(i+1))
		}
	}

	var big [MAX_PAYLOAD + 8]byte
	for i := range big {
		big[i] = 0x5A
	}
	g := NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, 4, big[:])
	if g.Len != MAX_PAYLOAD {
		t.Fatalf("oversized payload Len=%d, want truncation to %d", g.Len, MAX_PAYLOAD)
	}
}

// 对 LEN=0..32 的每种长度做编码→解码往返，验证长度公式 8+n+2 与载荷内容。
func TestPayloadLengthRoundTrip(t *testing.T) {
	var payload [MAX_PAYLOAD]byte
	for i := range payload {
		payload[i] = byte(i*7 + 3)
	}
	var buf [MAX_FRAME]byte
	for n := 0; n <= MAX_PAYLOAD; n++ {
		f := NewFrame(TYPE_RSP, DEV_CHASSIS, CMD_CHASSIS_DRIVE, byte(n), payload[:n])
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

// 验证满载荷帧恰好 42 字节且头尾字段正确（MAX_FRAME 边界）。
func TestMaxFrameSize(t *testing.T) {
	var payload [MAX_PAYLOAD]byte
	f := NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_WHEEL, 1, payload[:])
	var buf [MAX_FRAME]byte
	if n := Encode(f, buf[:]); n != MAX_FRAME {
		t.Fatalf("n=%d, want MAX_FRAME=%d", n, MAX_FRAME)
	}
	if buf[0] != SYNC0 || buf[1] != SYNC1 || buf[2] != VERSION || buf[7] != MAX_PAYLOAD || buf[MAX_FRAME-1] != TAIL {
		t.Fatalf("malformed max frame: % X", buf[:])
	}
}

// 用固定输入核对遥测 24 字节布局：端序、补码负数（-20、-9000、-100、-35）与扩展 8 字节。
func TestTelemetryGoldenLayout(t *testing.T) {
	in := Telemetry{
		Mode: MODE_AUTO_AVOID, Flags: FLAG_ARMED | FLAG_AVOIDING, Throttle: 40, Turn: -20, DistanceMM: 1234,
		IRMask: 3, LineMask: 0x1F, YawCenti: -9000, EncL: 100, EncR: -100,
		FailsafeReason: FAILSAFE_PS2_LOST, Level: 60, Flags2: FLAG2_CLOSED_LOOP | FLAG2_HAS_GIMBAL_YAW,
		PWML: 42, PWMR: -35, PitchDeg: 85, YawDeg: 105, SonarDeg: 90,
	}
	f := EncodeTelemetry(in, 7)
	if f.Type != TYPE_EVT || f.Dev != DEV_SYSTEM || f.Cmd != CMD_EVT_TELEMETRY || f.Seq != 7 || f.Len != TELEMETRY_LEN {
		t.Fatalf("frame header %+v", f)
	}
	want := []byte{
		0x02, 0x05, 0x28, 0xEC, 0x04, 0xD2, 0x00, 0x03,
		0x00, 0x1F, 0xDC, 0xD8, 0x00, 0x64, 0xFF, 0x9C,
		0x02, 0x3C, 0x05, 0x2A, 0xDD, 0x55, 0x69, 0x5A,
	}
	if !bytes.Equal(f.Payload[:TELEMETRY_LEN], want) {
		t.Fatalf("payload % X, want % X", f.Payload[:TELEMETRY_LEN], want)
	}
}

// 验证遥测编码后再解码得到完全相同的结构体（含负数字段与扩展段），且兼容旧 16 字节帧。
func TestTelemetryRoundTrip(t *testing.T) {
	in := Telemetry{
		Mode: MODE_AUTO_AVOID, Flags: FLAG_ARMED | FLAG_AVOIDING, Throttle: 40, Turn: -20, DistanceMM: 1234,
		IRMask: 3, LineMask: 0x1F, YawCenti: -9000, EncL: 100, EncR: -100,
		FailsafeReason: FAILSAFE_LINK_LOST, Level: 50, Flags2: FLAG2_CLOSED_LOOP,
		PWML: 30, PWMR: -25, PitchDeg: 90, YawDeg: ANGLE_INVALID, SonarDeg: 75,
	}
	out, ok := DecodeTelemetry(EncodeTelemetry(in, 7))
	if !ok || out != in {
		t.Fatalf("ok=%v out=%+v want=%+v", ok, out, in)
	}

	// 向后兼容：旧固件 16 字节帧应成功解码，角度默认 ANGLE_INVALID (0xFF)。
	v1Frame := NewFrame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, 9, []byte{
		0x02, 0x05, 0x28, 0xEC, 0x04, 0xD2, 0x00, 0x03,
		0x00, 0x1F, 0xDC, 0xD8, 0x00, 0x64, 0xFF, 0x9C,
	})
	v1, ok := DecodeTelemetry(v1Frame)
	if !ok || v1.DistanceMM != 1234 || v1.EncR != -100 ||
		v1.PitchDeg != ANGLE_INVALID || v1.YawDeg != ANGLE_INVALID || v1.SonarDeg != ANGLE_INVALID {
		t.Fatalf("v1 compat decode failed: ok=%v v1=%+v", ok, v1)
	}
}

// 验证 LEN 不是 16 或 24 的载荷一律拒绝解析，避免错位读取。
func TestDecodeTelemetryRejectsWrongLength(t *testing.T) {
	var p [MAX_PAYLOAD]byte
	for _, n := range []uint8{0, 1, 15, 17, 23, 25, 32} {
		if _, ok := DecodeTelemetry(Frame{Type: TYPE_EVT, Dev: DEV_SYSTEM, Cmd: CMD_EVT_TELEMETRY, Len: n, Payload: p}); ok {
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
		{"DEV_SYSTEM", DEV_SYSTEM, 0x00},
		{"DEV_CHASSIS", DEV_CHASSIS, 0x01},
		{"DEV_STEERING", DEV_STEERING, 0x02},
		{"DEV_SONAR", DEV_SONAR, 0x03},
		{"DEV_LINE", DEV_LINE, 0x04},
		{"DEV_IMU", DEV_IMU, 0x05},
		{"CMD_SYSTEM_STOP", CMD_SYSTEM_STOP, 0x00},
		{"CMD_SYSTEM_PING", CMD_SYSTEM_PING, 0x01},
		{"CMD_SYSTEM_STATUS", CMD_SYSTEM_STATUS, 0x02},
		{"CMD_SYSTEM_SET_MODE", CMD_SYSTEM_SET_MODE, 0x10},
		{"CMD_SYSTEM_SET_READY", CMD_SYSTEM_SET_READY, 0x11},
		{"CMD_SYSTEM_SET_TELEMETRY", CMD_SYSTEM_SET_TELEMETRY, 0x12},
		{"CMD_SYSTEM_RESET", CMD_SYSTEM_RESET, 0xFF},
		{"CMD_CHASSIS_STOP", CMD_CHASSIS_STOP, 0x00},
		{"CMD_CHASSIS_DRIVE", CMD_CHASSIS_DRIVE, 0x01},
		{"CMD_CHASSIS_WHEEL", CMD_CHASSIS_WHEEL, 0x02},
		{"CMD_CHASSIS_SET_PID", CMD_CHASSIS_SET_PID, 0x03},
		{"CMD_CHASSIS_SET_LEVEL", CMD_CHASSIS_SET_LEVEL, 0x04},
		{"CMD_CHASSIS_SET_STEER", CMD_CHASSIS_SET_STEER, 0x09},
		{"CMD_STEERING_ANGLE", CMD_STEERING_ANGLE, 0x01},
		{"CMD_STEERING_PULSE", CMD_STEERING_PULSE, 0x02},
		{"CMD_STEERING_CENTER", CMD_STEERING_CENTER, 0x03},
		{"CMD_SONAR_READ", CMD_SONAR_READ, 0x01},
		{"CMD_SONAR_SET_SERVO", CMD_SONAR_SET_SERVO, 0x02},
		{"CMD_SONAR_SET_PULSE", CMD_SONAR_SET_PULSE, 0x03},
		{"CMD_LINE_READ", CMD_LINE_READ, 0x01},
		{"CMD_IMU_READ_YAW", CMD_IMU_READ_YAW, 0x01},
		{"CMD_IMU_RESET_YAW", CMD_IMU_RESET_YAW, 0x02},
		{"CMD_EVT_TELEMETRY", CMD_EVT_TELEMETRY, 0x20},
		{"CMD_EVT_OBSTACLE", CMD_EVT_OBSTACLE, 0x21},
		{"CMD_EVT_MODE_CHANGED", CMD_EVT_MODE_CHANGED, 0x22},
		{"CMD_EVT_ERROR", CMD_EVT_ERROR, 0x23},
		{"RESULT_OK", RESULT_OK, 0},
		{"RESULT_BAD_FRAME", RESULT_BAD_FRAME, 1},
		{"RESULT_UNKNOWN_CMD", RESULT_UNKNOWN_CMD, 2},
		{"RESULT_BAD_PARAM", RESULT_BAD_PARAM, 3},
		{"RESULT_BUSY", RESULT_BUSY, 4},
		{"RESULT_NOT_ARMED", RESULT_NOT_ARMED, 5},
		{"RESULT_UNSUPPORTED", RESULT_UNSUPPORTED, 6},
	}
	for _, tc := range cases {
		if tc.got != tc.want {
			t.Errorf("%s=%#02X, want %#02X", tc.name, tc.got, tc.want)
		}
	}
}

func TestServoPulseFrameChannels(t *testing.T) {
	f0, err := ServoPulseFrame(1, 0, 1500)
	if err != nil || f0.Dev != DEV_STEERING || f0.Cmd != CMD_STEERING_PULSE || f0.Len != 2 ||
		f0.Payload[0] != 0x05 || f0.Payload[1] != 0xDC {
		t.Fatalf("ch0 frame = %+v, err = %v", f0, err)
	}
	f1, err := ServoPulseFrame(2, 1, 1500)
	if err != nil || f1.Dev != DEV_SONAR || f1.Cmd != CMD_SONAR_SET_PULSE || f1.Len != 2 ||
		f1.Payload[0] != 0x05 || f1.Payload[1] != 0xDC {
		t.Fatalf("ch1 frame = %+v, err = %v", f1, err)
	}
	if _, err := ServoPulseFrame(3, 2, 1500); err != ErrUnsupportedChannel {
		t.Fatalf("ch2 err = %v, want ErrUnsupportedChannel", err)
	}
}

// 用 testing.AllocsPerRun 强制热路径零分配契约：Encode、Feed、EncodeTelemetry。
func TestHotPathDoesNotAllocate(t *testing.T) {
	f := NewFrame(TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, 1, []byte{50, 10})
	var buf [MAX_FRAME]byte
	n := Encode(f, buf[:])
	var stream [MAX_FRAME]byte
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
	if SYNC0 != 0xAA || SYNC1 != 0x55 || VERSION != 0x01 || TAIL != 0xED {
		t.Fatalf("sync/version/tail constants wrong: %02X %02X %02X %02X", SYNC0, SYNC1, VERSION, TAIL)
	}
	if TYPE_REQ != 0x01 || TYPE_RSP != 0x02 || TYPE_EVT != 0x03 {
		t.Fatalf("type constants wrong: %02X %02X %02X", TYPE_REQ, TYPE_RSP, TYPE_EVT)
	}
	if MAX_PAYLOAD != 32 || MAX_FRAME != 42 {
		t.Fatalf("size constants wrong: %d %d", MAX_PAYLOAD, MAX_FRAME)
	}
}

// 回归测试：截断或噪声假头后紧跟合法 Stop 帧时，Decoder 必须从候选缓冲重同步恢复出 Stop 帧。
func TestDecoderResyncRecoversEmbeddedStop(t *testing.T) {
	stop := NewFrame(TYPE_REQ, DEV_SYSTEM, CMD_SYSTEM_STOP, 9, nil)
	var stopWire [MAX_FRAME]byte
	n := Encode(stop, stopWire[:])

	// 伪造一个被截断的合法前缀（声称 LEN=12），紧随其后是真正的 10 字节 Stop 帧
	stream := []byte{SYNC0, SYNC1, VERSION, TYPE_REQ, DEV_CHASSIS, CMD_CHASSIS_DRIVE, 1, 12, 0x11, 0x22}
	stream = append(stream, stopWire[:n]...)
	stream = append(stream, 0x00, 0x00, 0x00) // 触发假帧尾部 CRC/TAIL 校验失败

	var d Decoder
	var got Frame
	var ok bool
	for _, b := range stream {
		if f, matched := d.Feed(b); matched {
			got = f
			ok = true
			break
		}
	}
	if !ok || got.Dev != DEV_SYSTEM || got.Cmd != CMD_SYSTEM_STOP || got.Seq != 9 {
		t.Fatalf("embedded Stop lost after truncated frame: ok=%v got=%+v", ok, got)
	}
}

func TestDecodeTelemetryChecksHeader(t *testing.T) {
	var p [MAX_PAYLOAD]byte
	if _, ok := DecodeTelemetry(Frame{Type: TYPE_RSP, Dev: DEV_SYSTEM, Cmd: CMD_EVT_TELEMETRY, Len: TELEMETRY_LEN, Payload: p}); ok {
		t.Fatal("DecodeTelemetry accepted non-EVT frame")
	}
	if _, ok := DecodeTelemetry(Frame{Type: TYPE_EVT, Dev: DEV_CHASSIS, Cmd: CMD_EVT_TELEMETRY, Len: TELEMETRY_LEN, Payload: p}); ok {
		t.Fatal("DecodeTelemetry accepted non-DEV_SYSTEM frame")
	}
}

func TestModeIsAuto(t *testing.T) {
	if MODE_RC.IsAuto() || MODE_OFFBOARD.IsAuto() {
		t.Fatal("RC and Offboard must not report IsAuto")
	}
	if !MODE_AUTO_LINE.IsAuto() || !MODE_AUTO_AVOID.IsAuto() {
		t.Fatal("AutoLine and AutoAvoid must report IsAuto")
	}
}
