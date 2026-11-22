package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/comm"
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/encoder"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/motor"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/mpu6050"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tracking"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ultrasonic"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

// hardware owns every peripheral of the AkeMan car. All I2C/UART writes happen
// on the caller's goroutine (the main loop); the UART receiver goroutine only
// decodes frames into the mailbox.
type hardware struct {
	uart *machine.UART
	led  machine.Pin

	ps2           *ps2.PlayStation
	ps2Present    bool // receiver configured; a re-handshake is allowed only when false
	ps2OK         bool // last fast read was valid; this is PS2Input.Present
	ps2FailCount  uint8
	ps2Buttons    uint16
	ps2Pressed    uint16
	ps2LX, ps2LY  int16
	ps2RX, ps2RY  int16
	lastPS2Config int64

	sonarMM int32
	sonarMs int64

	line            [5]bool
	irLeft, irRight bool

	encLeft, encRight *encoder.HardwareEncoder
	encL, encR        int16
	encPrimed         bool

	motor   *motor.L298N
	pca     pca9685.Dev
	servo   *servo.Controller
	tracker *tracking.Tracker

	mpu           *mpu6050.Dev
	mpuCalibrated bool // latched true only after a successful boot Calibrate
	yawCentiDeg   int32

	lastSteerPulse int32
	steerPulseSet  bool
	lastSonarAngle int16
	sonarAngleSet  bool

	// Host servo overrides persist across ticks while the host is allowed to
	// tune (!Armed or Link) so an explicit Steering/Sonar position is not
	// re-centred by the next drive/safety frame.
	hostSteerPulseNs int32
	hostSteerActive  bool
	hostSonarAngle   int16
	hostSonarActive  bool

	// Previous safety state, used to drop the overrides once when the host
	// loses control (arm outside Link, Stop, mode switch).
	lastMode     control.Mode
	lastArmed    bool
	lastFailsafe bool
	lastReason   control.FailsafeReason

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
// receiver is not fatal; MPU calibration is a separate boot step because it
// blocks for two seconds.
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

	// Front obstacle IR sensors are active low, so enable the pull-ups.
	pins.IRLeft.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	pins.IRRight.Configure(machine.PinConfig{Mode: machine.PinInputPullup})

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
	// Park both servos in their safe positions before the loop starts. The
	// cache is primed so the first drive tick does not rewrite the same values.
	h.setSteering(control.TurnPulseNs(0, cfg.Servo))
	h.setSonarAngle(90)

	// The MPU is optional: when New or the first read fails the car runs
	// without yaw and the avoidance FSM falls back to its timeouts. The driver
	// sign stays +1; cfg.YawSign is applied exactly once, by control's
	// avoidance turn check, so the two cannot cancel.
	if dev, err := mpu6050.New(machine.I2C1); err == nil {
		h.mpu = dev
		h.mpu.SetYawAxis(mpu6050.YawAxisY, 1)
	}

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

// calibrateMPU probes the sensor, then calibrates the gyro zero offsets after
// a two-second keep-still prompt. Healthy is false right after New, so the
// probe read is what makes the result trustworthy.
//
// IMUOK is gated by the latched mpuCalibrated flag, not by Healthy alone: a
// sensor that fails the boot probe stays untrusted for the whole session even
// if it starts answering later. Integrating yaw with zero gyro offsets would
// silently mis-terminate Auto turns, so the time fallback is the safe choice.
func (h *hardware) calibrateMPU() {
	if h.mpu == nil {
		h.uart.Write([]byte("[STM32] MPU6050 absent; IMU off\r\n"))
		return
	}
	h.mpu.Update()
	if !h.mpu.Healthy() {
		h.uart.Write([]byte("[STM32] MPU6050 not responding; IMU off\r\n"))
		return
	}
	h.uart.Write([]byte("[STM32] MPU6050 calibrating in 2s; keep still\r\n"))
	time.Sleep(time.Duration(mpuCalibrateDelayMs) * time.Millisecond)
	h.mpu.Calibrate()
	if !h.mpu.Healthy() {
		h.uart.Write([]byte("[STM32] MPU6050 calibration failed; IMU off\r\n"))
		return
	}
	h.mpuCalibrated = true
	h.uart.Write([]byte("[STM32] MPU6050 calibrated\r\n"))
}

// servicePS2Recovery re-runs the slow configuration handshake while the car is
// disarmed, at most once per second. It never runs while armed and never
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
		h.ps2OK = true
		h.ps2FailCount = 0
	}
}

// ReadInputs samples every sensor for one 10ms tick. PS2, IR and the
// ultrasonic ranger are sampled every 50ms, the MPU every 20ms, the line array
// every tick and the encoders every 100ms. The PS2 sample keeps the previous
// buttons on non-read ticks but reports Pressed only as a one-tick pulse.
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

	if tick%irReadTicks == 0 {
		h.irLeft = !pins.IRLeft.Get()
		h.irRight = !pins.IRRight.Get()
	}
	in.IRLeft = h.irLeft
	in.IRRight = h.irRight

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

	if h.mpu != nil && tick%mpuUpdateTicks == 0 {
		h.mpu.Update()
		h.yawCentiDeg = h.mpu.GetYawCentiDeg()
	}
	in.YawCentiDeg = h.yawCentiDeg
	// Only a calibrated sensor is trusted. Healthy can flip true later on a
	// sensor that failed the boot probe; without offsets that yaw is unusable
	// for turn termination.
	in.IMUOK = h.mpu != nil && h.mpuCalibrated && h.mpu.Healthy()

	if tick%encoderReadTicks == 0 {
		h.readEncoders()
	}
	in.EncLeft = int32(h.encL)
	in.EncRight = int32(h.encR)

	in.PS2 = control.PS2Input{
		Attempted: tick%ps2ReadTicks == 0,
		Present:   h.ps2OK,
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
//
// A failed read clears ps2OK immediately (the safety layer latches after three
// consecutive failures), but the local presence flag is torn down only after
// three bad packets in a row so a single dropped frame cannot trigger a
// re-handshake storm while disarmed.
func (h *hardware) readPS2() {
	if !h.ps2.ReadGamepadFast() {
		h.ps2OK = false
		if h.ps2FailCount < ps2FailLimit {
			h.ps2FailCount++
		}
		if h.ps2FailCount >= ps2FailLimit {
			h.ps2Present = false
		}
		return
	}
	h.ps2OK = true
	h.ps2Present = true
	h.ps2FailCount = 0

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

// readEncoders converts the 100ms quadrature delta into counts per second.
// The very first delta is discarded: it covers everything counted since the
// timer was enabled at boot, including configuration glitches.
func (h *hardware) readEncoders() {
	if !h.encPrimed {
		h.encPrimed = true
		if h.encLeft != nil {
			h.encLeft.Get()
		}
		if h.encRight != nil {
			h.encRight.Get()
		}
		h.encL, h.encR = 0, 0
		return
	}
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
// the safety state. The control layer's ApplySafety already zeroes Steering
// and centers the sonar when disarmed, so both servo writes remain safe in
// every state and keep the actuators at their safe pose on a failsafe.
//
// Host servo overrides win over the frame only while the host is allowed to
// tune. When the car is armed outside Link the override is cleared below and
// the safety/control frame always wins.
func (h *hardware) ApplyDrive(st *control.State, f control.DriveFrame) {
	h.lastFrame = f

	if st.Armed && !st.Failsafe {
		h.motor.SetSpeed(f.Left, f.Right)
	} else {
		h.motor.Stop()
	}

	// The host loses the servos when it arms outside Link, stops the car, or
	// switches mode. Clear once on the transition; a host position written
	// afterwards while disarmed or in Link is allowed to persist.
	if st.Mode != h.lastMode ||
		(st.Armed && !h.lastArmed && st.Mode != control.ModeLink) ||
		(st.Failsafe && (!h.lastFailsafe || h.lastReason != control.FailsafeDisarmed) &&
			st.Reason == control.FailsafeDisarmed) {
		h.clearHostOverrides()
	}
	h.lastMode = st.Mode
	h.lastArmed = st.Armed
	h.lastFailsafe = st.Failsafe
	h.lastReason = st.Reason

	hostTune := control.HostAllows(st, control.PermTune)

	steer := control.TurnPulseNs(f.Steering, cfg.Servo)
	if hostTune && h.hostSteerActive {
		steer = h.hostSteerPulseNs
	}
	h.setSteering(steer)

	sonar := f.SonarAngle
	if hostTune && h.hostSonarActive {
		sonar = h.hostSonarAngle
	}
	if sonar >= 0 {
		h.setSonarAngle(sonar)
	}
}

// clearHostOverrides hands both servos back to the control frame. The
// last-written caches are kept so an unchanged pulse still skips I2C.
func (h *hardware) clearHostOverrides() {
	h.hostSteerActive = false
	h.hostSonarActive = false
}

// setSteering writes channel 0 only when the pulse actually changes; the
// PCA9685 is on the shared I2C bus and the steering pulse repeats unchanged
// for most ticks.
func (h *hardware) setSteering(pulseNs int32) {
	if h.steerPulseSet && pulseNs == h.lastSteerPulse {
		return
	}
	h.servo.SetPulse(steeringServoChannel, pulseNs)
	h.lastSteerPulse = pulseNs
	h.steerPulseSet = true
}

// setSonarAngle writes channel 1 only when the angle changes.
func (h *hardware) setSonarAngle(angle int16) {
	if h.sonarAngleSet && angle == h.lastSonarAngle {
		return
	}
	h.servo.SetAngle(sonarServoChannel, int(angle))
	h.lastSonarAngle = angle
	h.sonarAngleSet = true
}

// ApplyAction executes one deferred communication action after the drive
// frame was applied, so host positioning wins for this tick. Each steering or
// sonar write also becomes a persistent override that ApplyDrive re-asserts
// on later ticks while the host is allowed to tune. PID/level tuning is
// already applied by comm and needs no hardware write.
func (h *hardware) ApplyAction(a comm.Action) {
	switch a.Kind {
	case comm.ActionSteeringAngle:
		// Map the generic 0..180 angle onto the calibrated turn range so the
		// host cannot drive the servo past its mechanical endpoints. 90 is
		// straight ahead; the resulting pulse includes the configured trim.
		turn := control.Clamp100((a.A - 90) * 100 / 90)
		pulse := control.TurnPulseNs(turn, cfg.Servo)
		h.hostSteerPulseNs = pulse
		h.hostSteerActive = true
		h.setSteering(pulse)
	case comm.ActionSteeringPulse:
		// The wire pulse is in nanoseconds but still has to respect this
		// car's calibrated steering span.
		pulse := a.A
		if pulse < cfg.Servo.MinPulseNs {
			pulse = cfg.Servo.MinPulseNs
		} else if pulse > cfg.Servo.MaxPulseNs {
			pulse = cfg.Servo.MaxPulseNs
		}
		h.hostSteerPulseNs = pulse
		h.hostSteerActive = true
		h.setSteering(pulse)
	case comm.ActionSteeringCenter:
		h.hostSteerActive = false
		h.setSteering(control.TurnPulseNs(0, cfg.Servo))
	case comm.ActionSonarAngle:
		h.hostSonarAngle = int16(a.A)
		h.hostSonarActive = true
		h.setSonarAngle(h.hostSonarAngle)
	case comm.ActionResetYaw:
		// Only a calibrated, currently healthy sensor has a yaw worth
		// resetting; an untrusted sensor is ignored by control anyway.
		if h.mpu != nil && h.mpuCalibrated && h.mpu.Healthy() {
			h.mpu.ResetYaw()
			h.yawCentiDeg = 0
		}
	}
}

// SendTelemetry builds and writes one 16-byte telemetry event. UART writes are
// main-loop only. IR mask bit0 is the left sensor and bit1 the right sensor.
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
	if h.lastInputs.IRLeft {
		t.IRMask |= 1 << 0
	}
	if h.lastInputs.IRRight {
		t.IRMask |= 1 << 1
	}
	for i, on := range h.lastInputs.Line {
		if on {
			t.LineMask |= 1 << uint(i)
		}
	}
	t.YawCenti = clampInt16(h.lastInputs.YawCentiDeg)
	t.EncL = h.encL
	t.EncR = h.encR

	h.writeFrame(protocol.EncodeTelemetry(t, seq))
}

// obstacle reports the live obstacle condition used by the telemetry flag:
// the last drive frame's flag, either front IR sensor, or a valid sonar echo
// inside the threshold.
func (h *hardware) obstacle() bool {
	if h.lastFrame.Flags&control.FlagObstacle != 0 {
		return true
	}
	if h.lastInputs.IRLeft || h.lastInputs.IRRight {
		return true
	}
	return h.lastInputs.SonarValid && h.lastInputs.SonarMM >= 0 &&
		h.lastInputs.SonarMM < cfg.ObstacleDistThresholdMM
}

// clampInt16 saturates the yaw field for telemetry.
func clampInt16(v int32) int16 {
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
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
