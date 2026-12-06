package link

import (
	"os"
	"sync"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"go.bug.st/serial"
)

// fakePort 是测试用 serial.Port：Read 依次返回预置字节块，块耗尽后按真实
// 串口读超时的语义返回 (0, nil)；Write 只计数，便于断言是否真的发过帧。
type fakePort struct {
	mu     sync.Mutex
	chunks [][]byte
	reads  int
	writes int
}

func (p *fakePort) SetMode(*serial.Mode) error { return nil }

func (p *fakePort) Read(b []byte) (int, error) {
	p.mu.Lock()
	defer p.mu.Unlock()
	p.reads++
	if len(p.chunks) == 0 {
		return 0, nil
	}
	chunk := p.chunks[0]
	p.chunks = p.chunks[1:]
	return copy(b, chunk), nil
}

func (p *fakePort) Write(b []byte) (int, error) {
	p.mu.Lock()
	defer p.mu.Unlock()
	p.writes++
	return len(b), nil
}

func (p *fakePort) Drain() error             { return nil }
func (p *fakePort) ResetInputBuffer() error  { return nil }
func (p *fakePort) ResetOutputBuffer() error { return nil }
func (p *fakePort) SetDTR(bool) error        { return nil }
func (p *fakePort) SetRTS(bool) error        { return nil }
func (p *fakePort) SetReadTimeout(time.Duration) error {
	return nil
}
func (p *fakePort) GetModemStatusBits() (*serial.ModemStatusBits, error) {
	return &serial.ModemStatusBits{}, nil
}
func (p *fakePort) Close() error              { return nil }
func (p *fakePort) Break(time.Duration) error { return nil }

// frameBytes 把一帧编码成字节切片，供 fakePort 的读取块使用。
func frameBytes(t *testing.T, f protocol.Frame) []byte {
	t.Helper()
	buf := make([]byte, protocol.MAX_FRAME)
	n := protocol.Encode(f, buf)
	if n == 0 {
		t.Fatal("frame encode failed")
	}
	return buf[:n]
}

// concat 按顺序拼接多个字节切片。
func concat(parts ...[]byte) []byte {
	var out []byte
	for _, p := range parts {
		out = append(out, p...)
	}
	return out
}

// telemetryFrame 构造一个 16 字节载荷的遥测事件帧，便于和非匹配帧区分。
func telemetryFrame(seq uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_EVT, protocol.DEV_SYSTEM, protocol.CMD_EVT_TELEMETRY, seq, make([]byte, 16))
}

// TestPollQueuesFramesFromSingleRead 验证一次 Read 到达两帧时，第一次 Poll
// 返回第一帧、其余帧入队，第二次 Poll 直接从队列返回且不再读串口。
func TestPollQueuesFramesFromSingleRead(t *testing.T) {
	tel := telemetryFrame(1)
	rsp := protocol.NewFrame(protocol.TYPE_RSP, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 2, []byte{protocol.RESULT_OK})
	port := &fakePort{chunks: [][]byte{concat(frameBytes(t, tel), frameBytes(t, rsp))}}
	c := &Conn{port: port, timeout: time.Second}

	first, ok, err := c.Poll(time.Second)
	if err != nil || !ok {
		t.Fatalf("first Poll: ok=%v err=%v", ok, err)
	}
	if first.Cmd != protocol.CMD_EVT_TELEMETRY || first.Seq != 1 {
		t.Fatalf("first Poll got cmd=%#x seq=%d, want telemetry seq=1", first.Cmd, first.Seq)
	}

	second, ok, err := c.Poll(time.Second)
	if err != nil || !ok {
		t.Fatalf("second Poll: ok=%v err=%v", ok, err)
	}
	if second.Cmd != protocol.CMD_SYSTEM_PING || second.Seq != 2 {
		t.Fatalf("second Poll got cmd=%#x seq=%d, want ping rsp seq=2", second.Cmd, second.Seq)
	}

	// 第二帧来自待取队列，不应再触达串口。
	if port.reads != 1 {
		t.Fatalf("port reads = %d, want 1", port.reads)
	}
}

// TestRequestQueuesNonMatchingFrames 验证 Request 在同一次读取里先解出遥测、
// 再解出匹配响应时立即返回响应，并把遥测压入队列供下一次 Poll 取用。
func TestRequestQueuesNonMatchingFrames(t *testing.T) {
	tel := telemetryFrame(3)
	req := StatusFrame(7)
	rsp := protocol.NewFrame(protocol.TYPE_RSP, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STATUS, 7,
		[]byte{protocol.RESULT_OK, MODE_LINK, 1, 50, 0})
	port := &fakePort{chunks: [][]byte{concat(frameBytes(t, tel), frameBytes(t, rsp))}}
	c := &Conn{port: port, timeout: time.Second}

	got, err := c.Request(req)
	if err != nil {
		t.Fatalf("Request: %v", err)
	}
	if got.Cmd != protocol.CMD_SYSTEM_STATUS || got.Seq != 7 || got.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("Request got cmd=%#x seq=%d payload=%v", got.Cmd, got.Seq, got.Payload[:got.Len])
	}

	queued, ok, err := c.Poll(time.Second)
	if err != nil || !ok {
		t.Fatalf("Poll after Request: ok=%v err=%v", ok, err)
	}
	if queued.Cmd != protocol.CMD_EVT_TELEMETRY || queued.Seq != 3 {
		t.Fatalf("queued frame got cmd=%#x seq=%d, want telemetry seq=3", queued.Cmd, queued.Seq)
	}
	if port.writes != 1 {
		t.Fatalf("port writes = %d, want 1", port.writes)
	}
}

// TestRequestPurgesStalePendingAndPreservesTrailing 验证 Request 发送前清掉陈旧同序号
// 应答、真实发送请求帧，并且同一次 Read 粘包中紧随匹配 RSP 之后的遥测帧不会丢失。
func TestRequestPurgesStalePendingAndPreservesTrailing(t *testing.T) {
	freshRsp := protocol.NewFrame(protocol.TYPE_RSP, protocol.DEV_SYSTEM,
		protocol.CMD_SYSTEM_STATUS, 9, []byte{protocol.RESULT_OK, 3, 1, 50, 0x01})
	trailingTel := telemetryFrame(42)
	port := &fakePort{chunks: [][]byte{concat(frameBytes(t, freshRsp), frameBytes(t, trailingTel))}}
	c := &Conn{port: port, timeout: time.Second}
	// 预先放一条旧的陈旧应答：绝不能跳过 Send 直接返回它
	c.queueFrame(protocol.NewFrame(protocol.TYPE_RSP, protocol.DEV_SYSTEM,
		protocol.CMD_SYSTEM_STATUS, 9, []byte{protocol.RESULT_BUSY}))

	got, err := c.Request(StatusFrame(9))
	if err != nil {
		t.Fatalf("Request: %v", err)
	}
	if got.Payload[0] != protocol.RESULT_OK || port.writes != 1 {
		t.Fatalf("got result=%d writes=%d, want RESULT_OK and writes=1", got.Payload[0], port.writes)
	}
	ev, ok, err := c.Poll(50 * time.Millisecond)
	if err != nil || !ok || ev.Cmd != protocol.CMD_EVT_TELEMETRY || ev.Seq != 42 {
		t.Fatalf("trailing telemetry lost: ok=%v err=%v ev=%+v", ok, err, ev)
	}
}

// TestPendingQueueDropsOldest 验证队列上限 MAX_PENDING：超出后丢弃最旧帧。
func TestPendingQueueDropsOldest(t *testing.T) {
	c := &Conn{}
	for i := 0; i < MAX_PENDING+4; i++ {
		c.queueFrame(protocol.NewFrame(protocol.TYPE_EVT, protocol.DEV_SYSTEM,
			protocol.CMD_EVT_TELEMETRY, uint8(i), nil))
	}
	if len(c.pending) != MAX_PENDING {
		t.Fatalf("pending len = %d, want %d", len(c.pending), MAX_PENDING)
	}
	if c.pending[0].Seq != 4 || c.pending[MAX_PENDING-1].Seq != uint8(MAX_PENDING+3) {
		t.Fatalf("pending range = %d..%d, want 4..%d",
			c.pending[0].Seq, c.pending[MAX_PENDING-1].Seq, MAX_PENDING+3)
	}
}

func TestDiscardPending(t *testing.T) {
	c := &Conn{}
	c.queueFrame(telemetryFrame(1))
	c.queueFrame(telemetryFrame(2))
	c.DiscardPending()
	if _, ok := c.takePending(); ok {
		t.Fatal("pending frames survived DiscardPending")
	}
}

// TestRequestTimesOut 验证未收到匹配响应时仍按 c.timeout 返回 ErrTimeout，
// 队列改动没有放宽超时语义。
func TestRequestTimesOut(t *testing.T) {
	c := &Conn{port: &fakePort{}, timeout: 20 * time.Millisecond}
	if _, err := c.Request(StatusFrame(1)); err != ErrTimeout {
		t.Fatalf("Request err = %v, want ErrTimeout", err)
	}
}

// TestWaitConnectedQueuesEarlyFrame 验证蓝牙连上时第一批字节里的遥测留在队列，
// 不因为等连接而被丢掉。
func TestWaitConnectedQueuesEarlyFrame(t *testing.T) {
	tel := telemetryFrame(9)
	port := &fakePort{chunks: [][]byte{{}, frameBytes(t, tel)}}
	c := &Conn{port: port, timeout: time.Second}
	if err := c.waitConnected(time.Now().Add(time.Second)); err != nil {
		t.Fatal(err)
	}
	if len(c.pending) != 1 || c.pending[0].Seq != 9 {
		t.Fatalf("pending = %+v", c.pending)
	}
}

// TestWaitConnectedTimesOut 验证一直没有字节时在截止时间返回 ErrTimeout。
func TestWaitConnectedTimesOut(t *testing.T) {
	c := &Conn{port: &fakePort{}, timeout: time.Second}
	err := c.waitConnected(time.Now().Add(40 * time.Millisecond))
	if err != ErrTimeout {
		t.Fatalf("err = %v, want ErrTimeout", err)
	}
}

func TestIsRFComm(t *testing.T) {
	if !isRFComm("/dev/rfcomm0") || !isRFComm("rfcomm1") {
		t.Fatal("rfcomm should wait for the bluetooth link")
	}
	if isRFComm("/dev/ttyUSB0") || isRFComm("/dev/serial0") {
		t.Fatal("wired ports must not use the bluetooth wait")
	}
}

// TestLiveRFCommPing 在本机蓝牙小车上确认 open 会等到链路，再收到 Ping OK。
// 默认跳过，避免没有小车的环境失败。RFCOMM_PING=1 时才打开 /dev/rfcomm0。
func TestLiveRFCommPing(t *testing.T) {
	if os.Getenv("RFCOMM_PING") == "" {
		t.Skip("set RFCOMM_PING=1 to ping the car")
	}
	t0 := time.Now()
	conn, err := Open("/dev/rfcomm0", 115200, 500*time.Millisecond)
	if err != nil {
		t.Fatal(err)
	}
	defer conn.Close()
	t.Logf("link up after %s", time.Since(t0).Round(time.Millisecond))
	rsp, err := conn.Request(PingFrame(1))
	if err != nil {
		t.Fatal(err)
	}
	if len(rsp.Payload) == 0 || rsp.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("ping payload %v", rsp.Payload[:rsp.Len])
	}
	t.Logf("PING OK after %s", time.Since(t0).Round(time.Millisecond))
}

// TestStatusFlagNamesDistinguishesIMUCapability 验证 Status 的 bit4 渲染为
// imu_cap（车型能力 HasIMU），而遥测同一位仍是 imu（IMU 健康）；其余位名
// 两者一致，0 值返回 "-"。
func TestStatusFlagNamesDistinguishesIMUCapability(t *testing.T) {
	if got, want := StatusFlagNames(1<<4), "imu_cap"; got != want {
		t.Fatalf("StatusFlagNames(bit4) = %q, want %q", got, want)
	}
	if got, want := FlagNames(1<<4), "imu"; got != want {
		t.Fatalf("FlagNames(bit4) = %q, want %q", got, want)
	}
	if got, want := StatusFlagNames(0xFF),
		"armed,ps2,avoid,obstacle,imu_cap,line,link,failsafe"; got != want {
		t.Fatalf("StatusFlagNames(0xFF) = %q, want %q", got, want)
	}
	if got, want := FlagNames(0xFF),
		"armed,ps2,avoid,obstacle,imu,line,link,failsafe"; got != want {
		t.Fatalf("FlagNames(0xFF) = %q, want %q", got, want)
	}
	if got, want := StatusFlagNames(0), "-"; got != want {
		t.Fatalf("StatusFlagNames(0) = %q, want %q", got, want)
	}
}

// TestParseSpeedLoopCommands 锁定 CLI 到线上帧的映射：speedpid 三个大端
// int16、closedloop 单字节、maxpulses 两个大端 u16，DEV/CMD 必须与固件一致。
func TestParseSpeedLoopCommands(t *testing.T) {
	f, err := ParseCommand([]string{"speedpid", "500", "800", "0"}, 1)
	if err != nil {
		t.Fatalf("speedpid: %v", err)
	}
	if f.Dev != protocol.DEV_CHASSIS || f.Cmd != protocol.CMD_CHASSIS_SET_SPEED_PID || f.Len != 6 {
		t.Fatalf("speedpid frame = %+v", f)
	}
	want := []byte{0x01, 0xF4, 0x03, 0x20, 0x00, 0x00}
	for i, b := range want {
		if f.Payload[i] != b {
			t.Fatalf("speedpid payload[%d] = 0x%02X, want 0x%02X", i, f.Payload[i], b)
		}
	}

	f, err = ParseCommand([]string{"closedloop", "1"}, 2)
	if err != nil {
		t.Fatalf("closedloop: %v", err)
	}
	if f.Cmd != protocol.CMD_CHASSIS_SET_CLOSED_LOOP || f.Len != 1 || f.Payload[0] != 1 {
		t.Fatalf("closedloop frame = %+v", f)
	}
	f, _ = ParseCommand([]string{"closedloop", "0"}, 2)
	if f.Payload[0] != 0 {
		t.Fatalf("closedloop 0 payload = %d", f.Payload[0])
	}

	f, err = ParseCommand([]string{"maxpulses", "400", "380"}, 3)
	if err != nil {
		t.Fatalf("maxpulses: %v", err)
	}
	if f.Cmd != protocol.CMD_CHASSIS_SET_MAX_PULSES || f.Len != 4 {
		t.Fatalf("maxpulses frame = %+v", f)
	}
	wantP := []byte{0x01, 0x90, 0x01, 0x7C}
	for i, b := range wantP {
		if f.Payload[i] != b {
			t.Fatalf("maxpulses payload[%d] = 0x%02X, want 0x%02X", i, f.Payload[i], b)
		}
	}
}

// TestParseSpeedLoopRejectsBadInputs 锁定本地参数校验：非法开关、0 量程、
// 越界增益/量程都在发帧前报错，不占用串口。
func TestParseSpeedLoopRejectsBadInputs(t *testing.T) {
	bad := [][]string{
		{"speedpid", "1", "2"},
		{"speedpid", "1", "2", "40000"},
		{"closedloop", "2"},
		{"closedloop"},
		{"maxpulses", "0", "370"},
		{"maxpulses", "370", "0"},
		{"maxpulses", "370", "65536"},
	}
	for _, words := range bad {
		if _, err := ParseCommand(words, 1); err == nil {
			t.Fatalf("ParseCommand(%v) succeeded, want error", words)
		}
	}
}
