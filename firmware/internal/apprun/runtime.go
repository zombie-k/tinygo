//go:build tinygo

package apprun

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// BootSequence 执行统一上电指示：等待 1s 电源稳定、LED 翻转 6 次、打印启动日志、
// 启用 DWT 周期计数器。
func BootSequence(uart *machine.UART, led machine.Pin, banner string) {
	time.Sleep(time.Second)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte(banner))
	uart.Write([]byte("[STM32] reset="))
	uart.Write([]byte(board.TakeResetReason()))
	uart.Write([]byte("\r\n"))
	if dwt.Enable() {
		uart.Write([]byte("[STM32] DWT enabled\r\n"))
	}
}

// TickGrid 用 time.Sleep 截止时间网格实现固定周期主循环，避免 time.Ticker
// 引入 zoneinfo/格式化运行时（约 33KB Flash）。落后超过一拍时跳网格不补跑。
type TickGrid struct {
	start  time.Time
	next   time.Time
	period time.Duration
}

// NewTickGrid 以当前时刻为起点创建固定周期网格。
func NewTickGrid(period time.Duration) TickGrid {
	now := time.Now()
	return TickGrid{start: now, next: now, period: period}
}

// Next 等待到下一网格点，返回自启动以来的毫秒时间戳。
func (g *TickGrid) Next() int64 {
	g.next = g.next.Add(g.period)
	if d := g.next.Sub(time.Now()); d > 0 {
		time.Sleep(d)
	} else if d <= -g.period {
		// 对齐到当前时刻，避免下一次 Next 再加一拍造成 2×period 双倍休眠。
		g.next = time.Now()
	}
	return time.Now().Sub(g.start).Milliseconds()
}

// UARTReceiverTask 是唯一的 UART 读者与 Mailbox 生产者：只解码字节并入队，
// 不写 UART、不碰 I2C、不读写控制状态。
func UARTReceiverTask(uart *machine.UART, mailbox *protocol.Mailbox) {
	decoder := protocol.NewDecoder()
	for {
		if uart.Buffered() == 0 {
			time.Sleep(time.Millisecond)
			continue
		}
		b, err := uart.ReadByte()
		if err != nil {
			time.Sleep(time.Millisecond)
			continue
		}
		if f, ok := decoder.Feed(b); ok {
			mailbox.Push(f)
		}
	}
}

// DrainMailbox 从邮箱弹出最多 MAX_BATCH 帧到调用方栈数组，返回弹出数量。
// 若满队期间发生过带外紧急 Stop，预留末槽并在当拍批次末尾注入 System.Stop，
// 既绝不丢失急停，也不覆盖已弹出帧导致丢 RSP。
func DrainMailbox(mailbox *protocol.Mailbox, dst *[comm.MAX_BATCH]protocol.Frame) int {
	hasStop := mailbox.TakeEmergencyStop()
	limit := len(dst)
	if hasStop && limit > 0 {
		limit--
	}
	n := 0
	for n < limit {
		f, ok := mailbox.Pop()
		if !ok {
			break
		}
		dst[n] = f
		n++
	}
	if !hasStop {
		hasStop = mailbox.TakeEmergencyStop()
	}
	if hasStop {
		stopFrame := protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, 0, nil)
		if n < len(dst) {
			dst[n] = stopFrame
			n++
		} else {
			dst[len(dst)-1] = stopFrame
		}
	}
	return n
}

// WriteFrame 将单帧编码进固定栈缓冲后经 UART 有界写出，全程零堆分配，防止背压挂死主循环。
func WriteFrame(uart *machine.UART, f protocol.Frame) {
	var buf [protocol.MAX_FRAME]byte
	if n := protocol.Encode(f, buf[:]); n > 0 {
		writeUARTBounded(uart, buf[:n])
	}
}

// PS2Reader 封装四套固件共用的 PS2 快读、边沿脉冲与 1s 限流慢恢复。
type PS2Reader struct {
	Pad          *ps2.PlayStation
	Present      bool // 接收机已完成握手；连续 failLimit 次坏包才清除
	OK           bool // 最近一次快读有效；作为 PS2Input.Present 上报
	FailCount    uint8
	Buttons      uint16
	Pressed      uint16
	LX, LY       int16
	RX, RY       int16
	lastConfigMs int64
}

// Configure 执行开机握手，失败不致命。
func (r *PS2Reader) Configure() {
	if r.Pad != nil && r.Pad.ConfigGamepad(false, false) == 0 {
		r.Present = true
	}
}

// ClearPressed 在每个 10ms 拍初清零按下边沿，确保 Pressed 为单拍脉冲。
func (r *PS2Reader) ClearPressed() {
	r.Pressed = 0
}

// ReadFast 执行单次非阻塞 0x42 快读并更新按键与摇杆快照。
// 接收机未在线（!Present）时直接跳过，避免离线时每 50ms 触发 5 次重试+重配把主循环拖慢到 >250ms；
// 离线后的重连完全交由 Recover 每秒做轻量 Probe。
func (r *PS2Reader) ReadFast(failLimit uint8) {
	if r.Pad == nil || !r.Present {
		r.OK = false
		r.Buttons, r.Pressed = 0, 0
		r.LX, r.LY, r.RX, r.RY = 0, 0, 0, 0
		return
	}
	if !r.Pad.ReadGamepadFast() {
		r.OK = false
		if r.FailCount < failLimit {
			r.FailCount++
		}
		if r.FailCount >= failLimit {
			r.Present = false
			r.Pad.Reset()
			r.Buttons, r.Pressed = 0, 0
			r.LX, r.LY, r.RX, r.RY = 0, 0, 0, 0
		}
		return
	}
	r.OK = true
	r.Present = true
	r.FailCount = 0

	r.Buttons = 0
	r.Pressed = 0
	for _, mask := range control.AllPS2Buttons {
		if r.Pad.Down(mask) {
			r.Buttons |= mask
		}
		if r.Pad.Pressed(mask) {
			r.Pressed |= mask
		}
	}
	r.RX = r.Pad.GetStick(ps2.PSS_RX)
	r.RY = -r.Pad.GetStick(ps2.PSS_RY)
	r.LX = r.Pad.GetStick(ps2.PSS_LX)
	r.LY = -r.Pad.GetStick(ps2.PSS_LY)
}

// Recover 仅在未武装且接收机离线时，最多每 intervalMs 做一次轻量 Probe（约 7ms）；
// 确认接收机有应答后再跑完整 Reconfigure 握手，防止无手柄时每 1s 阻塞 ~500ms
// 导致超声有效窗过期、Offboard 链路超时或看门狗风险。
// 握手成功后清空断连前残留的按键/摇杆，待下一拍 ReadFast 确认后再置 OK。
func (r *PS2Reader) Recover(nowMs, intervalMs int64, armed bool) {
	if armed || r.Present || r.Pad == nil {
		return
	}
	if nowMs-r.lastConfigMs < intervalMs {
		return
	}
	r.lastConfigMs = nowMs
	if r.Pad.Probe() && r.Pad.Reconfigure() == 0 {
		r.Present = true
		r.OK = false
		r.FailCount = 0
		r.Pad.Reset()
		r.Buttons, r.Pressed = 0, 0
		r.LX, r.LY, r.RX, r.RY = 0, 0, 0, 0
	}
}

// Input 构造交给 control.Update 的 PS2Input 快照。
func (r *PS2Reader) Input(attempted bool) control.PS2Input {
	return control.PS2Input{
		Attempted: attempted,
		Present:   r.OK,
		LX:        r.LX,
		LY:        r.LY,
		RX:        r.RX,
		RY:        r.RY,
		Buttons:   r.Buttons,
		Pressed:   r.Pressed,
	}
}

// EncoderTracker 封装双轮编码器 50ms 采样（丢弃首个不完整窗口，并输出 counts/s）。
// SignL/SignR 用于遥测/UI 方向归一化（0 视为 +1）；DeltaL/DeltaR 保持原始计数供 SpeedState 使用。
type EncoderTracker struct {
	Left, Right    *encoder.HardwareEncoder
	SignL, SignR   int32
	DeltaL, DeltaR int32
	CPSL, CPSR     int16
	primed         bool
}

// Read 采样一次增量并换算为 counts/s。首次调用丢弃配置毛刺窗口并返回 false。
func (e *EncoderTracker) Read(periodMs int32) bool {
	if !e.primed {
		e.primed = true
		if e.Left != nil {
			e.Left.Get()
		}
		if e.Right != nil {
			e.Right.Get()
		}
		e.DeltaL, e.DeltaR = 0, 0
		e.CPSL, e.CPSR = 0, 0
		return false
	}
	if e.Left != nil {
		e.DeltaL = e.Left.Get()
	} else {
		e.DeltaL = 0
	}
	if e.Right != nil {
		e.DeltaR = e.Right.Get()
	} else {
		e.DeltaR = 0
	}
	signL, signR := e.SignL, e.SignR
	if signL == 0 {
		signL = 1
	}
	if signR == 0 {
		signR = 1
	}
	e.CPSL = CountsPerSec(e.DeltaL*signL, periodMs)
	e.CPSR = CountsPerSec(e.DeltaR*signR, periodMs)
	return true
}

// DisplayRunner 封装 OLED 250ms 重绘 + 50ms 最小间隔整帧 DMA 刷新 + 100ms 卡死强断。
type DisplayRunner struct {
	Dev         *oled.Device
	OK          bool
	fails       uint8
	dirty       bool
	dmaInFlight bool
	lastDrawMs  int64
	lastFlushMs int64
	dmaStartMs  int64
}

// Init 绑定已初始化的 OLED 设备并初始化时间戳，使首拍即可触发绘制。
func (r *DisplayRunner) Init(dev *oled.Device, drawIntervalMs, flushIntervalMs int64) {
	r.Dev = dev
	r.OK = dev != nil
	r.fails = 0
	r.dmaInFlight = false
	r.lastDrawMs = -drawIntervalMs
	r.lastFlushMs = -flushIntervalMs
	r.dmaStartMs = 0
}

// Busy 报告 OLED DMA 是否正在占用 I2C1。
func (r *DisplayRunner) Busy() bool {
	return r.Dev != nil && r.Dev.Busy()
}

// Service 推进一拍显示调度：超时强断 → 定时重绘 → 非阻塞启动 DMA → 5 次失败/超时降级关闭。
func (r *DisplayRunner) Service(nowMs, drawIntervalMs, flushIntervalMs, dmaAbortMs int64, draw func(*oled.Device)) {
	r.serviceDMA(nowMs, dmaAbortMs)
	if !r.OK || r.Dev == nil {
		return
	}
	if nowMs-r.lastDrawMs >= drawIntervalMs {
		r.lastDrawMs = nowMs
		draw(r.Dev)
		r.dirty = true
	}
	r.tryStartFlush(nowMs, flushIntervalMs)
}

// ServiceWithState 是零闭包分配版本：通过 allowStart 控制是否允许启动新绘制/DMA 刷新
// （如避障扫描期置 false），但始终运行 DMA 完成检测与 100ms 卡死强断看门狗，
// 防止避障期间在途 OLED DMA 卡死锁住整个 I2C1 总线。
func (r *DisplayRunner) ServiceWithState(
	nowMs, drawIntervalMs, flushIntervalMs, dmaAbortMs int64,
	allowStart bool,
	st *control.State,
	draw func(*oled.Device, *control.State),
) {
	r.serviceDMA(nowMs, dmaAbortMs)
	if !allowStart || !r.OK || r.Dev == nil {
		return
	}
	if nowMs-r.lastDrawMs >= drawIntervalMs {
		r.lastDrawMs = nowMs
		draw(r.Dev, st)
		r.dirty = true
	}
	r.tryStartFlush(nowMs, flushIntervalMs)
}

func (r *DisplayRunner) serviceDMA(nowMs, dmaAbortMs int64) {
	if !r.OK || r.Dev == nil || !r.dmaInFlight {
		return
	}
	if !r.Dev.Busy() {
		// 上一帧 DMA 干净完成，清零失败计数
		r.dmaInFlight = false
		r.fails = 0
		return
	}
	if nowMs-r.dmaStartMs >= dmaAbortMs {
		oled.AbortDMA()
		r.dmaInFlight = false
		r.recordFail()
	}
}

func (r *DisplayRunner) tryStartFlush(nowMs, flushIntervalMs int64) {
	if !r.dirty || nowMs-r.lastFlushMs < flushIntervalMs {
		return
	}
	r.lastFlushMs = nowMs
	if r.Dev.FlushAsync() {
		r.dmaStartMs = nowMs
		r.dmaInFlight = true
		r.dirty = false
		return
	}
	if r.Dev.Busy() {
		return
	}
	r.dmaInFlight = false
	r.recordFail()
}

func (r *DisplayRunner) recordFail() {
	if r.fails < 255 {
		r.fails++
		if r.fails >= 5 {
			r.OK = false
		}
	}
}

// ServoSnapshot 描述各车型当前物理/逻辑舵机快照，无该轴时填 protocol.ANGLE_INVALID (0xFF)。
type ServoSnapshot struct {
	PitchDeg     uint8
	YawDeg       uint8
	SonarDeg     uint8
	HasGimbalYaw bool
}

// SendTelemetry 打包 24 字节完整遥测事件并通过 writeFn 发送。
func SendTelemetry(
	writeFn func(protocol.Frame),
	st *control.State,
	in control.Inputs,
	frame control.DriveFrame,
	encL, encR int16,
	obstacle bool,
	servos ServoSnapshot,
	seq uint8,
) {
	var t protocol.Telemetry
	t.Mode = st.Mode

	var flags uint8
	if st.Armed {
		flags |= protocol.FLAG_ARMED
	}
	if st.PS2OK {
		flags |= protocol.FLAG_PS2_OK
	}
	if st.Avoid.Phase != control.AVOID_IDLE {
		flags |= protocol.FLAG_AVOIDING
	}
	if obstacle {
		flags |= protocol.FLAG_OBSTACLE
	}
	if in.IMUOK {
		flags |= protocol.FLAG_IMU_OK
	}
	if st.Line.Active {
		flags |= protocol.FLAG_LINE_ACTIVE
	}
	if st.Mode == control.MODE_OFFBOARD {
		flags |= protocol.FLAG_LINK
	}
	if st.Failsafe {
		flags |= protocol.FLAG_FAILSAFE
	}
	t.Flags = flags

	t.Throttle = int8(frame.Throttle)
	t.Turn = int8(frame.Turn)
	if in.SonarValid && in.SonarMM >= 0 && in.SonarMM <= 0xFFFF {
		t.DistanceMM = uint16(in.SonarMM)
	} else {
		t.DistanceMM = 0xFFFF
	}
	if in.IRLeft {
		t.IRMask |= 1 << 0
	}
	if in.IRRight {
		t.IRMask |= 1 << 1
	}
	for i, on := range in.Line {
		if on {
			t.LineMask |= 1 << uint(i)
		}
	}
	t.YawCenti = WrapYawCenti(in.YawCentiDeg)
	t.EncL = encL
	t.EncR = encR

	// 扩展 8 字节：故障原因、速度档、扩展标志、实际 PWM、舵机实时角
	t.FailsafeReason = st.Reason
	if st.Level >= 0 && st.Level <= 255 {
		t.Level = uint8(st.Level)
	}
	var flags2 uint8
	if st.Speed.Enabled() {
		flags2 |= protocol.FLAG2_CLOSED_LOOP
	}
	if st.IsStalled() {
		flags2 |= protocol.FLAG2_STALL
	}
	if servos.HasGimbalYaw {
		flags2 |= protocol.FLAG2_HAS_GIMBAL_YAW
	}
	t.Flags2 = flags2
	t.PWML = int8(frame.PWML)
	t.PWMR = int8(frame.PWMR)
	t.PitchDeg = servos.PitchDeg
	t.YawDeg = servos.YawDeg
	t.SonarDeg = servos.SonarDeg

	writeFn(protocol.EncodeTelemetry(t, seq))
}
