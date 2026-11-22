package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/comm"
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/encoder"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/motor"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tracking"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ultrasonic"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

// hardware owns every peripheral of the Arcade car. All I2C/UART writes happen
// on the caller's goroutine (the main loop); the UART receiver goroutine only
// decodes frames into the mailbox.
type hardware struct {
	uart *machine.UART
	led  machine.Pin

	ps2           *ps2.PlayStation
	ps2Present    bool
	ps2Buttons    uint16
	ps2Pressed    uint16
	ps2LX, ps2LY  int16
	ps2RX, ps2RY  int16
	lastPS2Config int64

	sonarMM int32
	sonarMs int64

	line [5]bool

	encLeft, encRight *encoder.HardwareEncoder
	encL, encR        int16

	motor   *motor.L298N
	pca     pca9685.Dev
	servo   *servo.Controller
	tracker *tracking.Tracker

	display      *oled.Device
	displayOK    bool
	displayFails uint8
	lastDrawMs   int64
	lastFlushMs  int64
	displayPage  int

	lastInputs   control.Inputs
	lastFrame    control.DriveFrame
	telemetrySeq uint8
}

// newHardware constructs and configures every peripheral. DWT must already be
// enabled by main. PS2 configuration is the caller's job because a missing
// receiver is not fatal.
func newHardware() *hardware {
	h := &hardware{
		uart:        pins.UART,
		led:         pins.LED,
		lastDrawMs:  -drawIntervalMs,
		lastFlushMs: -flushIntervalMs,
	}

	h.led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	h.led.High()

	h.motor = motor.NewL298N(board.MotorPWMTimer,
		pins.PWMA, pins.PWMB,
		pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2)
	h.motor.Stop()

	h.tracker = tracking.NewTracker(
		pins.Tracking1, pins.Tracking2, pins.Tracking3,
		pins.Tracking4, pins.Tracking5)

	// Left encoder on TIM3 (PA6/PA7), right encoder on TIM2 (PA1/PA0),
	// matching the PCB V2 wiring.
	h.encLeft = encoder.NewHardwareEncoder(3, pins.EncLA, pins.EncLB)
	h.encRight = encoder.NewHardwareEncoder(2, pins.EncRA, pins.EncRB)

	ultrasonic.Register(pins.Trig, pins.Echo)
	ultrasonic.Trigger()

	h.ps2 = ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	h.pca = pca9685.New(machine.I2C1, 0x40)
	h.pca.Configure(pca9685.PWMConfig{Period: servo.PeriodNs})
	h.servo = servo.New(&h.pca)
	h.servo.SetAngle(sonarServoChannel, 90)

	h.display = oled.New(machine.I2C1, 0x3C)
	if err := h.display.Init(); err == nil {
		h.displayOK = true
	}

	return h
}

// configurePS2 runs the boot handshake. A failure only means the receiver is
// absent: the car stays disarmed and servicePS2Recovery retries later.
func (h *hardware) configurePS2() {
	if h.ps2.ConfigGamepad(false, false) == 0 {
		h.ps2Present = true
	}
}

// servicePS2Recovery re-runs the slow configuration handshake while the car is
// disarmed, at most once per second. It is never called while armed and never
// touches the 50ms fast path.
func (h *hardware) servicePS2Recovery(nowMs int64, armed bool) {
	if armed || h.ps2Present {
		return
	}
	if nowMs-h.lastPS2Config < ps2ReconfigIntervalMs {
		return
	}
	h.lastPS2Config = nowMs
	if h.ps2.Reconfigure() == 0 {
		h.ps2Present = true
	}
}

// ReadInputs samples every sensor for one 10ms tick. PS2 and the ultrasonic
// ranger are sampled every 50ms, the line array every tick and the encoders
// every 100ms. The PS2 sample keeps the previous buttons on non-read ticks but
// reports Pressed only as a one-tick pulse.
func (h *hardware) ReadInputs(tick uint32, nowMs int64) control.Inputs {
	var in control.Inputs
	in.NowMs = nowMs

	h.ps2Pressed = 0
	if tick%ps2ReadTicks == 0 {
		h.readPS2()
	}

	raw := h.tracker.Read()
	for i := range raw {
		// The sensors are active low: logical true means the line is seen.
		h.line[i] = !raw[i]
	}
	in.Line = h.line

	if tick%sonarTriggerTicks == 0 {
		if mm, ok := ultrasonic.Take(); ok {
			h.sonarMM = mm
			h.sonarMs = nowMs
		}
		ultrasonic.Trigger()
	}
	if h.sonarMs > 0 && nowMs-h.sonarMs <= cfg.SonarValidWindowMs {
		in.SonarMM = h.sonarMM
		in.SonarValid = true
	} else {
		in.SonarMM = -1
	}

	if tick%encoderReadTicks == 0 {
		h.readEncoders()
	}
	in.EncLeft = int32(h.encL)
	in.EncRight = int32(h.encR)

	// No front IR and no IMU on the Arcade chassis.
	in.IRLeft = false
	in.IRRight = false
	in.IMUOK = false

	in.PS2 = control.PS2Input{
		Attempted: tick%ps2ReadTicks == 0,
		Present:   h.ps2Present,
		LX:        h.ps2LX,
		LY:        h.ps2LY,
		RX:        h.ps2RX,
		RY:        h.ps2RY,
		Buttons:   h.ps2Buttons,
		Pressed:   h.ps2Pressed,
	}

	h.lastInputs = in
	return in
}

// readPS2 performs exactly one fast packet read. The button edge masks are
// consumed here, so Pressed is a pulse covering only the read tick.
func (h *hardware) readPS2() {
	if !h.ps2.ReadGamepadFast() {
		h.ps2Present = false
		return
	}
	h.ps2Present = true

	h.ps2Buttons = 0
	h.ps2Pressed = 0
	for _, mask := range ps2ButtonMasks {
		if h.ps2.Button(mask) {
			h.ps2Buttons |= mask
		}
		if h.ps2.ButtonPressed(mask) {
			h.ps2Pressed |= mask
		}
	}

	// The right stick Y axis is inverted by the hardware layer so forward is
	// positive. LX is right-positive; LY drives the sonar servo in Manual.
	h.ps2RX = h.ps2.GetStick(ps2.PSS_RX)
	h.ps2RY = -h.ps2.GetStick(ps2.PSS_RY)
	h.ps2LX = h.ps2.GetStick(ps2.PSS_LX)
	h.ps2LY = h.ps2.GetStick(ps2.PSS_LY)
}

// ps2ButtonMasks is every button the control layer understands. The remaining
// controller bits (D-pad, L3/R3) are unused by the car.
var ps2ButtonMasks = [...]uint16{
	control.BtnSelect,
	control.BtnStart,
	control.BtnL1,
	control.BtnL2,
	control.BtnR1,
	control.BtnR2,
	control.BtnTriangle,
	control.BtnCross,
	control.BtnSquare,
}

// readEncoders converts the 100ms quadrature delta into counts per second,
// saturating to the int16 telemetry field.
func (h *hardware) readEncoders() {
	if h.encLeft != nil {
		h.encL = countsPerSec(h.encLeft.Get())
	}
	if h.encRight != nil {
		h.encR = countsPerSec(h.encRight.Get())
	}
}

func countsPerSec(delta int32) int16 {
	v := delta * (1000 / int32(encoderReadTicks*10))
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
}

// ApplyDrive is the only actuator write point. The motor output is gated by
// the safety state; the sonar servo is positioned whenever the frame asks for
// it (ApplySafety forces the centre when disarmed).
func (h *hardware) ApplyDrive(st *control.State, f control.DriveFrame) {
	h.lastFrame = f

	if st.Armed && !st.Failsafe {
		h.motor.SetSpeed(f.Left, f.Right)
	} else {
		h.motor.Stop()
	}

	if f.SonarAngle >= 0 {
		h.servo.SetAngle(sonarServoChannel, int(f.SonarAngle))
	}
}

// ApplyAction executes one deferred communication action after the drive
// frame was applied, so host positioning wins for this tick. Arcade has no
// steering servo and no IMU; PID/level tuning is already applied by comm.
func (h *hardware) ApplyAction(a comm.Action) {
	if a.Kind == comm.ActionSonarAngle {
		h.servo.SetAngle(sonarServoChannel, int(a.A))
	}
}

// SendTelemetry builds and writes one 16-byte telemetry event. UART writes are
// main-loop only.
func (h *hardware) SendTelemetry(st *control.State, seq uint8) {
	var t protocol.Telemetry
	t.Mode = uint8(st.Mode)

	var flags uint8
	if st.Armed {
		flags |= 1 << 0
	}
	if st.PS2OK {
		flags |= 1 << 1
	}
	if st.Avoid.Phase != control.AvoidIdle {
		flags |= 1 << 2
	}
	if h.obstacle() {
		flags |= 1 << 3
	}
	if h.lastInputs.IMUOK {
		flags |= 1 << 4
	}
	if st.Line.Active {
		flags |= 1 << 5
	}
	if st.Mode == control.ModeLink {
		flags |= 1 << 6
	}
	if st.Failsafe {
		flags |= 1 << 7
	}
	t.Flags = flags

	t.Throttle = int8(h.lastFrame.Throttle)
	t.Turn = int8(h.lastFrame.Turn)
	if h.lastInputs.SonarValid && h.lastInputs.SonarMM >= 0 && h.lastInputs.SonarMM <= 0xFFFF {
		t.DistanceMM = uint16(h.lastInputs.SonarMM)
	} else {
		t.DistanceMM = 0xFFFF
	}
	t.IRMask = 0
	for i, on := range h.lastInputs.Line {
		if on {
			t.LineMask |= 1 << uint(i)
		}
	}
	t.YawCenti = int16(h.lastInputs.YawCentiDeg)
	t.EncL = h.encL
	t.EncR = h.encR

	h.writeFrame(protocol.EncodeTelemetry(t, seq))
}

// obstacle reports the live obstacle condition used by the telemetry flag:
// the last drive frame's flag, or a valid sonar echo inside the threshold.
func (h *hardware) obstacle() bool {
	if h.lastFrame.Flags&control.FlagObstacle != 0 {
		return true
	}
	return h.lastInputs.SonarValid && h.lastInputs.SonarMM >= 0 &&
		h.lastInputs.SonarMM < cfg.ObstacleDistThresholdMM
}

// writeFrame encodes one protocol frame into a fixed stack buffer and writes
// it. It never allocates.
func (h *hardware) writeFrame(f protocol.Frame) {
	var buf [protocol.MaxFrame]byte
	if n := protocol.Encode(f, buf[:]); n > 0 {
		h.uart.Write(buf[:n])
	}
}

// ServiceDisplay redraws the framebuffer every 250ms and flushes at most one
// dirty page every 20ms. Both operations run on the main goroutine; after five
// consecutive page failures the display is disabled so a missing panel cannot
// keep costing I2C time.
func (h *hardware) ServiceDisplay(nowMs int64, st *control.State) {
	if !h.displayOK {
		return
	}
	b := h.display.Buffer()

	if nowMs-h.lastDrawMs >= drawIntervalMs {
		h.lastDrawMs = nowMs
		Draw(b, st)
		b.MarkAllDirty()
		h.displayPage = 0
	}

	if nowMs-h.lastFlushMs < flushIntervalMs {
		return
	}
	h.lastFlushMs = nowMs

	for i := 0; i < fb.Pages; i++ {
		page := (h.displayPage + i) % fb.Pages
		if !b.Dirty(page) {
			continue
		}
		h.displayPage = (page + 1) % fb.Pages
		if h.display.FlushPage(page) {
			h.displayFails = 0
		} else if h.displayFails < 255 {
			h.displayFails++
			if h.displayFails >= 5 {
				h.displayOK = false
			}
		}
		return
	}
}
