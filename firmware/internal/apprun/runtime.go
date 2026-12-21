//go:build tinygo

package apprun

import (
	"machine"
	"runtime"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// EarlyInit 执行双车固件共用的上电最早初始化：关闭 JTAG、拉低 TB6612 方向脚防微动、配置 UART1 与 LED。
func EarlyInit(pins board.Pins) {
	board.DisableJTAG()
	for _, p := range [...]machine.Pin{pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}
	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
}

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
	start  time.Time     // 网格启动基准时刻，用于计算单调递增的 nowMs（毫秒）
	next   time.Time     // 下一拍理论唤醒截止时刻
	period time.Duration // 固定周期长度（主循环为 10ms）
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
// 每轮最多消费 32 字节后主动 runtime.Gosched()，防止持续串口噪声触发 resyncFromRaw
// 耗时超过 87µs/B 导致 TinyGo 协作调度饿死 10ms 主控制循环与看门狗。
func UARTReceiverTask(uart *machine.UART, mailbox *protocol.Mailbox) {
	decoder := protocol.NewDecoder()
	for {
		if uart.Buffered() == 0 {
			time.Sleep(time.Millisecond)
			continue
		}
		for budget := 0; budget < 32 && uart.Buffered() > 0; budget++ {
			b, err := uart.ReadByte()
			if err != nil {
				break
			}
			if f, ok := decoder.Feed(b); ok {
				mailbox.Push(f)
			}
		}
		runtime.Gosched()
	}
}

// DrainMailboxWithStop 从邮箱弹出最多 MAX_BATCH 帧到调用方数组，并将满队期间锁存的带外急停帧
// 单独返回（永不覆写 dst[MAX_BATCH-1]），既绝不丢失急停也绝不丢失已弹出帧的 RSP。
func DrainMailboxWithStop(mailbox *protocol.Mailbox, dst *[comm.MAX_BATCH]protocol.Frame) (int, protocol.Frame, bool) {
	stopFrame, hasStop := mailbox.TakeEmergencyStopFrame()
	n := 0
	for n < len(dst) {
		f, ok := mailbox.Pop()
		if !ok {
			break
		}
		dst[n] = f
		n++
	}
	if !hasStop {
		stopFrame, hasStop = mailbox.TakeEmergencyStopFrame()
	}
	return n, stopFrame, hasStop
}

// WriteFrame 将单帧编码进固定栈缓冲后经 UART 有界写出，全程零堆分配，防止背压挂死主循环。
func WriteFrame(uart *machine.UART, f protocol.Frame) {
	var buf [protocol.MAX_FRAME]byte
	if n := protocol.Encode(f, buf[:]); n > 0 {
		writeUARTBounded(uart, buf[:n])
	}
}

// PS2Reader 封装双车固件共用的 PS2 快读、边沿脉冲与 1s 限流慢恢复。
type PS2Reader struct {
	Pad          *ps2.PlayStation // 底层 PS2 软件 SPI 驱动句柄
	Present      bool             // 接收机已完成握手；连续 failLimit 次坏包才清除
	OK           bool             // 最近一次快读有效；作为 PS2Input.Present 上报
	FailCount    uint8            // 当前连续快读失败次数（达 failLimit 后置 Present=false）
	Buttons      uint16           // 当前持续按下的按键位掩码（control.BTN_*，逻辑高有效）
	Pressed      uint16           // 本拍新按下的按键边沿位掩码（单 10ms 拍脉冲）
	LX, LY       int16            // 左摇杆归一化值 [-100,100]（LX 右正，LY 已反转统一为前推为正）
	RX, RY       int16            // 右摇杆归一化值 [-100,100]（RX 右正，RY 已反转统一为前推为正）
	lastConfigMs int64            // 上次执行离线 Probe/Reconfigure 的时间戳（ms）
	recoverShift uint8            // 慢恢复失败指数退避位移（0..3 -> 1×..8× intervalMs）
}

// Configure 执行开机握手，失败不致命。
func (r *PS2Reader) Configure() {
	if r.Pad != nil && r.Pad.ConfigGamepad(false, false) == 0 {
		r.Present = true
	}
}

// clearInputs 清零按键与四轴摇杆快照。
func (r *PS2Reader) clearInputs() {
	r.Buttons, r.Pressed = 0, 0
	r.LX, r.LY, r.RX, r.RY = 0, 0, 0, 0
}

// ReadFast 执行单次非阻塞 0x42 快读并更新按键与摇杆快照。
// 接收机未在线（!Present）时直接跳过，避免离线时每 50ms 触发 5 次重试+重配把主循环拖慢到 >250ms；
// 离线后的重连完全交由 Recover 每秒做轻量 Probe。
func (r *PS2Reader) ReadFast(failLimit uint8) {
	if r.Pad == nil || !r.Present {
		r.OK = false
		r.clearInputs()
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
			r.clearInputs()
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

// Recover 仅在非 Offboard、未武装且接收机离线时执行指数退避轻量 Probe + Reconfigure：
//   - MODE_OFFBOARD 下完全跳过，避免 Reconfigure 阻塞击穿 500ms LinkTimeoutMs；
//   - 进入与退出 Reconfigure 前后均主动喂狗，避免不可改的 ConfigGamepad 最坏 ~1.4s 忙等触发 IWDG 复位；
//   - 失败时指数退避（1s → 2s → 4s → 8s），防止休眠无线接收机持续每秒卡顿主循环。
func (r *PS2Reader) Recover(nowMs, intervalMs int64, mode control.Mode, armed bool) {
	if armed || mode == control.MODE_OFFBOARD || r.Present || r.Pad == nil {
		return
	}
	waitMs := intervalMs << r.recoverShift
	if nowMs-r.lastConfigMs < waitMs {
		return
	}
	r.lastConfigMs = nowMs
	if !r.Pad.Probe() {
		return
	}
	board.FeedWatchdog()
	res := r.Pad.Reconfigure()
	board.FeedWatchdog()
	if res == 0 {
		r.Present = true
		r.OK = false
		r.FailCount = 0
		r.recoverShift = 0
		r.Pad.Reset()
		r.clearInputs()
		return
	}
	if r.recoverShift < 3 {
		r.recoverShift++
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
	Left, Right    *encoder.HardwareEncoder // 左右轮硬件定时器正交解码器句柄（无编码器车型为 nil）
	SignL, SignR   int32                    // 遥测/OLED 速度符号修正（+1 或 -1，0 视为 +1），使前进显示正值
	DeltaL, DeltaR int32                    // 最近一个 50ms 采样周期的原始 4 倍频脉冲增量（未乘 Sign）
	CPSL, CPSR     int16                    // 归一化后的左右轮转速（counts/s，夹紧在 int16）
	primed         bool                     // 是否已丢弃上电首个不完整采样窗口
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
	Dev         *oled.Device // SSD1306 OLED 设备句柄（I2C1 0x3C）
	OK          bool         // OLED 是否健康可用；连续 5 次刷屏失败或 DMA 超时后降级为 false
	fails       uint8        // 连续刷屏/DMA 超时失败计数（成功完成一帧后清零）
	dirty       bool         // 帧缓冲已有新绘内容待下一次满足最小间隔时启动 DMA 刷新
	dmaInFlight bool         // 当前是否有一帧 OLED DMA 传输在途（用于卡死超时计时）
	lastDrawMs  int64        // 上一次执行文字重绘的时间戳（ms）
	lastFlushMs int64        // 上一次尝试启动 DMA 刷新的时间戳（ms）
	dmaStartMs  int64        // 当前在途 DMA 传输的启动时间戳（ms）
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

// BeginTick 执行 DMA 完成检测与超时强断看门狗；在允许启动且到达重绘周期时返回 true（同时标记 dirty）。
func (r *DisplayRunner) BeginTick(nowMs, drawIntervalMs, dmaAbortMs int64, allowStart bool) bool {
	r.serviceDMA(nowMs, dmaAbortMs)
	if !allowStart || !r.OK || r.Dev == nil {
		return false
	}
	if nowMs-r.lastDrawMs >= drawIntervalMs {
		r.lastDrawMs = nowMs
		r.dirty = true
		return true
	}
	return false
}

// EndTick 在允许启动刷新且帧缓冲为脏时尝试发起非阻塞 DMA 传输。
func (r *DisplayRunner) EndTick(nowMs, flushIntervalMs int64, allowStart bool) {
	if !allowStart || !r.OK || r.Dev == nil {
		return
	}
	r.tryStartFlush(nowMs, flushIntervalMs)
}

// Service 推进一拍显示调度：超时强断 → 定时重绘 → 非阻塞启动 DMA → 5 次失败/超时降级关闭。
func (r *DisplayRunner) Service(nowMs, drawIntervalMs, flushIntervalMs, dmaAbortMs int64, draw func(*oled.Device)) {
	if r.BeginTick(nowMs, drawIntervalMs, dmaAbortMs, true) {
		draw(r.Dev)
	}
	r.EndTick(nowMs, flushIntervalMs, true)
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

// ServoSnapshot 描述各车型当前物理/逻辑舵机快照，供 24B 遥测扩展区上报；
// 无对应轴时填 protocol.ANGLE_INVALID (0xFF)。
type ServoSnapshot struct {
	PitchDeg     uint8 // 俯仰云台角（ch3）或前轮转向等效角，范围 0..180° 或 0xFF
	YawDeg       uint8 // 二维云台水平偏航角（ch2），范围 0..180° 或 0xFF
	SonarDeg     uint8 // 超声波扫描舵机当前角（ch1），范围 0..180° 或 0xFF
	HasGimbalYaw bool  // true 时在遥测 Flags2 置位 FLAG2_HAS_GIMBAL_YAW，指示上位机显示水平云台
}

// BuildTelemetry 打包 24 字节完整遥测结构体。
func BuildTelemetry(
	st *control.State,
	in control.Inputs,
	frame control.DriveFrame,
	encL, encR int16,
	obstacle bool,
	servos ServoSnapshot,
) protocol.Telemetry {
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
	if st.Steer == control.STEER_ACKERMANN {
		flags2 |= protocol.FLAG2_STEER_ACKERMANN
	}
	t.Flags2 = flags2
	t.PWML = int8(frame.PWML)
	t.PWMR = int8(frame.PWMR)
	t.PitchDeg = servos.PitchDeg
	t.YawDeg = servos.YawDeg
	t.SonarDeg = servos.SonarDeg
	return t
}

// CalibrateMPU 执行统一的 MPU6050 上电探测与静止零偏校准（akeman / arcade 共用）。
func CalibrateMPU(uart *machine.UART, mpu *mpu6050.Dev, delayMs int64) bool {
	if mpu == nil {
		uart.Write([]byte("[STM32] MPU6050 absent; IMU off\r\n"))
		return false
	}
	mpu.Update()
	if !mpu.Healthy() {
		uart.Write([]byte("[STM32] MPU6050 not responding; IMU off\r\n"))
		return false
	}
	uart.Write([]byte("[STM32] MPU6050 calibrating in 2s; keep still\r\n"))
	time.Sleep(time.Duration(delayMs) * time.Millisecond)
	mpu.Calibrate()
	if !mpu.Healthy() {
		uart.Write([]byte("[STM32] MPU6050 calibration failed; IMU off\r\n"))
		return false
	}
	uart.Write([]byte("[STM32] MPU6050 calibrated\r\n"))
	return true
}

// ApplyMotor 将 DriveFrame 统一施加到 TB6612（武装且无故障时输出 Brake/SetSpeed，否则滑行 Stop）。
func ApplyMotor(drive *motor.TB6612, st *control.State, f control.DriveFrame) {
	if st.Armed && !st.Failsafe {
		if f.Flags&control.FLAG_BRAKE != 0 {
			drive.Brake()
		} else {
			drive.SetSpeed(f.PWML, f.PWMR)
		}
		return
	}
	drive.Stop()
}

// OverrideGuard 监测模式切换、非 Offboard 武装边沿或新故障边沿，统一触发主机舵机覆盖清除。
type OverrideGuard struct {
	lastMode     control.Mode           // 上一拍运行模式
	lastArmed    bool                   // 上一拍武装标志
	lastFailsafe bool                   // 上一拍故障锁存标志
	lastReason   control.FailsafeReason // 上一拍故障原因（用于检测“故障态内叠发新故障”的边沿）
}

// ShouldClear 在状态发生安全边界跳变时返回 true，并更新内部快照。
func (g *OverrideGuard) ShouldClear(st *control.State) bool {
	clear := st.Mode != g.lastMode ||
		(st.Armed && !g.lastArmed && st.Mode != control.MODE_OFFBOARD) ||
		(st.Failsafe && (!g.lastFailsafe || g.lastReason != st.Reason))
	g.lastMode = st.Mode
	g.lastArmed = st.Armed
	g.lastFailsafe = st.Failsafe
	g.lastReason = st.Reason
	return clear
}

// ObstacleDetected 统一判定当前是否存在障碍（遥测 FLAG_OBSTACLE 共用）。
func ObstacleDetected(f control.DriveFrame, in control.Inputs, thresholdMM int32) bool {
	if f.Flags&control.FLAG_OBSTACLE != 0 || in.IRLeft || in.IRRight {
		return true
	}
	return in.SonarValid && in.SonarMM >= 0 && in.SonarMM < thresholdMM
}

// SonarServo 统一管理双车固件的声呐舵机写入、I2C1 控制优先仲裁、防抖死区、
// 累计 >=5° 跨角清空（防 2°–4° 连续微步绕过）及残留旧回波排空。
type SonarServo struct {
	Channel        uint8 // 声呐扫描舵机对应的 PCA9685 通道号（0..15）
	Enabled        bool  // 是否实际连接了声呐扫描舵机；false 时 Set/SetPulse 成为空操作
	TrimNs         int32 // 机械中位微调（ns，线性平移脉宽并夹在 0.5–2.5ms）
	LastAngle      int16 // 最近一次成功写入 PCA9685 的声呐角（0..180°，初始 90°）
	lastPulseNs    int32 // 最近一次成功写入 PCA9685 的脉宽（ns）
	written        bool  // 是否已向硬件写入过至少一次
	fromPulse      bool  // 上一次写入是否来自 SetPulse（切回 Set 时跳过 1° 死区确保对齐）
	lastResetAngle int16 // 上一次清空超声中值滤波与设置静音窗时的角度（用于累计跨角判定）
	MuteUntilMs    int64 // 静音窗截止时间戳（ms）；nowMs < MuteUntilMs 期间丢弃回波不入滤波器
}

// Init 初始化默认朝前 90°、通道使能状态与中位微调。
func (s *SonarServo) Init(channel uint8, enabled bool, trimNs int32) {
	s.Channel = channel
	s.Enabled = enabled
	s.TrimNs = trimNs
	s.LastAngle = control.SONAR_CENTER_DEG
	s.lastResetAngle = control.SONAR_CENTER_DEG
	s.written = false
	s.fromPulse = false
	s.lastPulseNs = 0
	s.MuteUntilMs = 0
}

// AngleToPulseNs 把声呐逻辑角 0..180° 经线性平移 TrimNs 换算为脉宽（夹在 0.5–2.5ms）。
func (s *SonarServo) AngleToPulseNs(angle int16) int32 {
	return servo.ClampPulseNs(servo.AngleToPulseNs(int(angle)) + s.TrimNs)
}

// Poll 读取超声波并在非静音窗推进三点中值滤波与新一轮 Trigger。
func (s *SonarServo) Poll(flt *SonarFilter, nowMs int64) {
	mm := sonar.TryRead()
	if nowMs >= s.MuteUntilMs {
		if mm >= 0 {
			flt.Push(mm, nowMs)
		}
		sonar.Trigger()
	}
}

// Set 按角度（0..180°）写入声呐舵机；保留 RC 摇杆 1° 防抖死区（回中 90° 除外），
// 底层与 SetPulse 共享脉宽去重、I2C1 仲裁与跨角静音窗逻辑。
func (s *SonarServo) Set(servos *servo.Controller, flt *SonarFilter, angle int16, nowMs int64) {
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	diff := angle - s.LastAngle
	if diff < 0 {
		diff = -diff
	}
	if s.written && !s.fromPulse && diff == 1 && angle != control.SONAR_CENTER_DEG {
		return
	}
	s.fromPulse = false
	s.writePulse(servos, flt, s.AngleToPulseNs(angle), angle, nowMs)
}

// SetPulse 按纳秒脉宽直写声呐舵机（500–2500µs），供上位机标定与角度覆盖复用。
func (s *SonarServo) SetPulse(servos *servo.Controller, flt *SonarFilter, pulseNs int32, nowMs int64) {
	pulseNs = servo.ClampPulseNs(pulseNs)
	s.fromPulse = true
	s.writePulse(servos, flt, pulseNs, servo.PulseNsToAngle(pulseNs-s.TrimNs), nowMs)
}

// writePulse 统一执行脉宽去重、I2C1 控制优先写入、累计 >=5° 跨角排空残留回波与静音窗更新。
func (s *SonarServo) writePulse(servos *servo.Controller, flt *SonarFilter, pulseNs int32, angle int16, nowMs int64) {
	if !s.Enabled || servos == nil {
		return
	}
	if s.written && pulseNs == s.lastPulseNs {
		return
	}
	if !i2cbus.EnterControl() {
		return
	}
	servos.SetPulse(s.Channel, pulseNs)
	i2cbus.LeaveControl()

	diff := angle - s.LastAngle
	if diff < 0 {
		diff = -diff
	}
	s.lastPulseNs = pulseNs
	s.LastAngle = angle
	s.written = true

	cumDiff := angle - s.lastResetAngle
	if cumDiff < 0 {
		cumDiff = -cumDiff
	}
	if diff >= 5 || cumDiff >= 5 {
		_ = sonar.TryRead() // 排空转动前未消费的旧方向回波，避免静音窗结束后污染新角度
		if flt != nil {
			flt.Reset()
		}
		s.lastResetAngle = angle
		muteDiff := diff
		if cumDiff > muteDiff {
			muteDiff = cumDiff
		}
		s.MuteUntilMs = nowMs + SonarMuteMs(muteDiff, sonarServoBaseMs, sonarServoMsPerDeg, sonarMuteMaxMs)
	}
}

// TelemetryAngle 返回遥测上报的声呐角度；未启用或未就绪时返回 90°/ANGLE_INVALID。
func (s *SonarServo) TelemetryAngle() uint8 {
	if !s.Enabled {
		return protocol.ANGLE_INVALID
	}
	if s.written && s.LastAngle >= 0 && s.LastAngle <= 180 {
		return uint8(s.LastAngle)
	}
	return uint8(control.SONAR_CENTER_DEG)
}
