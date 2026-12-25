//go:build tinygo

package runtime

import (
	"machine"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/line"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

// servoChan 是单路 PCA9685 舵机的微秒级写缓存与 I2C1 抢占原语：
// I2C 忙（EnterControl 返回 false）时直接跳过且不更新 set/lastUs，留待下一拍补写，杜绝丢写与同拍双写。
type servoChan struct {
	ch     uint8
	set    bool
	lastUs uint16
}

func (s *servoChan) writePulse(servos *servo.Controller, us uint16) bool {
	if servos == nil {
		return false
	}
	if s.set && us == s.lastUs {
		return false
	}
	if !i2cbus.EnterControl() {
		return false
	}
	servos.SetPulse(s.ch, us)
	i2cbus.LeaveControl()
	s.lastUs = us
	s.set = true
	return true
}

// EncoderTracker 采集双轮 50ms 正交增量，输出 counts/s 与两拍遥测间累计平均里程 OdomDelta。
type EncoderTracker struct {
	Left, Right    *encoder.HardwareEncoder
	SignL, SignR   int32
	DeltaL, DeltaR int32
	CPSL, CPSR     int16
	odomAccX2      int32 // 遥测周期内 (dL*signL + dR*signR) 累加器，除 2 得平均里程增量
	primed         bool
}

// Read 采样一次 50ms 增量（首拍丢弃上电毛刺并返回 false）。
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
		e.odomAccX2 = 0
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
	sL := e.DeltaL * signL
	sR := e.DeltaR * signR
	e.CPSL = CountsPerSec(sL, periodMs)
	e.CPSR = CountsPerSec(sR, periodMs)
	e.odomAccX2 += sL + sR
	return true
}

// TakeOdomDelta 取出并清零自上次遥测以来的左右平均编码器脉冲增量（保留奇偶余数防长期漂移）。
func (e *EncoderTracker) TakeOdomDelta() int16 {
	delta := e.odomAccX2 / 2
	e.odomAccX2 -= delta * 2
	return ClampInt16(delta)
}

// SonarServo 统一管理声呐扫描舵机写入（复用 servoChan）、1° 防抖死区与跨角静音窗。
type SonarServo struct {
	ch             servoChan
	Enabled        bool
	cfg            control.ServoConfig
	LastAngle      int16
	fromPulse      bool
	lastResetAngle int16
	MuteUntilMs    uint32
	hasMute        bool
}

func (s *SonarServo) Init(channel uint8, enabled bool, cfg control.ServoConfig) {
	s.ch = servoChan{ch: channel}
	s.Enabled = enabled
	s.cfg = cfg
	s.LastAngle = control.SONAR_CENTER_DEG
	s.lastResetAngle = control.SONAR_CENTER_DEG
	s.fromPulse = false
	s.hasMute = false
}

func (s *SonarServo) Muted(nowMs uint32) bool {
	if !s.Enabled || !s.hasMute {
		return false
	}
	if int32(s.MuteUntilMs-nowMs) > 0 {
		return true
	}
	s.hasMute = false
	return false
}

func (s *SonarServo) Set(servos *servo.Controller, flt *SonarFilter, angle int16, nowMs uint32) {
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	diff := angle - s.LastAngle
	if diff < 0 {
		diff = -diff
	}
	if s.ch.set && !s.fromPulse && diff == 1 && angle != control.SONAR_CENTER_DEG {
		return
	}
	pulseUs := control.AnglePulseUs(angle, s.cfg)
	s.writePulse(servos, flt, pulseUs, angle, nowMs, false)
}

func (s *SonarServo) SetPulse(servos *servo.Controller, flt *SonarFilter, pulseUs uint16, nowMs uint32) {
	pulseUs = servo.ClampPulseUs(int32(pulseUs))
	angle := control.PulseToLogicalAngle(pulseUs, s.cfg)
	s.writePulse(servos, flt, pulseUs, angle, nowMs, true)
}

func (s *SonarServo) writePulse(servos *servo.Controller, flt *SonarFilter, pulseUs uint16, angle int16, nowMs uint32, fromPulse bool) {
	if !s.Enabled || servos == nil {
		return
	}
	if s.ch.set && pulseUs == s.ch.lastUs {
		s.fromPulse = fromPulse
		return
	}
	if !s.ch.writePulse(servos, pulseUs) {
		return
	}

	diff := angle - s.LastAngle
	if diff < 0 {
		diff = -diff
	}
	s.LastAngle = angle
	s.fromPulse = fromPulse

	cumDiff := angle - s.lastResetAngle
	if cumDiff < 0 {
		cumDiff = -cumDiff
	}
	if diff >= 5 || cumDiff >= 5 {
		_ = sonar.TryRead()
		if flt != nil {
			flt.Reset()
		}
		s.lastResetAngle = angle
		muteDiff := diff
		if cumDiff > muteDiff {
			muteDiff = cumDiff
		}
		muteMs := control.CalcSonarMuteMs(muteDiff, sonarServoBaseMs, sonarServoMsPerDeg, sonarMuteMaxMs)
		s.MuteUntilMs = nowMs + muteMs
		s.hasMute = true
	}
}

func (s *SonarServo) TelemetryAngle() uint8 {
	if !s.Enabled {
		return protocol.ANGLE_INVALID
	}
	if s.ch.set && s.LastAngle >= 0 && s.LastAngle <= 180 {
		return uint8(s.LastAngle)
	}
	return uint8(control.SONAR_CENTER_DEG)
}

// Peripherals 静态聚合全部板载外设与运行态快照（值嵌入 App，零堆碎片）。
type Peripherals struct {
	PS2      PS2Runner
	SonarFlt SonarFilter
	SonarSrv SonarServo
	Enc      EncoderTracker
	Disp     DisplayScheduler
	Ovr      OverrideGuard

	Drive         *motor.TB6612
	pca           pca9685.Dev
	Servos        *servo.Controller
	Line          *line.Sensor
	MPU           *mpu6050.Dev
	MPUCalibrated bool

	lineBits    [5]bool
	irLeft      bool
	irRight     bool
	yawCentiDeg int32

	steerCh          servoChan
	hostSteerPulseUs uint16
	hostSteerActive  bool

	pitchCh servoChan
	yawCh   servoChan

	hostSonarPulseUs uint16
	hostSonarActive  bool

	LastInputs control.Inputs
	LastFrame  control.DriveFrame
	oledBuf    [64]byte
}

// Setup 按编译期常量 caps 初始化全部已装配外设（重叶子 noinline 保护 4KB 栈，未装配外设由 LLVM DCE 裁剪）。
func (p *Peripherals) Setup(caps control.Caps, spec *AppSpec, st *control.State) {
	p.setupMotor(spec)
	if caps&control.CAP_LINE != 0 {
		p.setupLine(spec)
	}
	if caps&control.CAP_ENCODERS != 0 {
		p.setupEncoders(spec)
	}
	p.setupSonarPS2PCA(caps&control.CAP_SONAR_SERVO != 0, caps&control.CAP_IR != 0, spec)
	if caps&control.CAP_STEER_SERVO != 0 {
		p.setupSteer(spec)
	}
	if caps&control.CAP_SONAR_SERVO != 0 {
		p.SonarSrv.Set(p.Servos, &p.SonarFlt, control.SONAR_CENTER_DEG, 0)
	}
	if caps&control.CAP_IMU != 0 {
		p.setupIMU(spec)
	}
	if caps&control.CAP_GIMBAL != 0 {
		p.setupGimbal(spec, st)
	}
	p.setupOLED()
}

//go:noinline
func (p *Peripherals) setupMotor(spec *AppSpec) {
	pins := spec.Pins
	p.Drive = motor.NewTB6612(motor.Config{
		PWM:      board.MotorPWMTimer,
		PWMA:     pins.PWMA,
		PWMB:     pins.PWMB,
		AIN1:     pins.AIN1,
		AIN2:     pins.AIN2,
		BIN1:     pins.BIN1,
		BIN2:     pins.BIN2,
		STBY:     pins.STBY,
		HasSTBY:  spec.MotorHasSTBY,
		PeriodNs: motor.PERIOD_20KHZ,
		Calib:    spec.MotorCalib,
	})
	p.Drive.Stop()
	// 强制红线：TIM4.Channel 会读写只写位域 AFIO_MAPR.SWJ_CFG，必须在 TB6612 初始化后二次关闭 JTAG！
	board.DisableJTAG()
}

//go:noinline
func (p *Peripherals) setupLine(spec *AppSpec) {
	pins := spec.Pins
	p.Line = line.NewSensor(pins.Tracking1, pins.Tracking2, pins.Tracking3, pins.Tracking4, pins.Tracking5)
}

//go:noinline
func (p *Peripherals) setupEncoders(spec *AppSpec) {
	pins := spec.Pins
	p.Enc.Left = encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
	p.Enc.Right = encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
	p.Enc.SignL = int32(spec.Config.Speed.EncoderSignL)
	p.Enc.SignR = int32(spec.Config.Speed.EncoderSignR)
}

//go:noinline
func (p *Peripherals) setupSonarPS2PCA(hasSonarPWM, hasIR bool, spec *AppSpec) {
	pins := spec.Pins
	p.SonarFlt.MaxGapMs = spec.Config.Avoid.SonarValidWindowMs
	p.SonarSrv.Init(pins.SonarServoChan, hasSonarPWM, spec.Config.SonarServo)

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

	if hasIR {
		pins.IRLeft.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		pins.IRRight.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	}

	p.PS2.Pad = ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	InitI2C1(pins.I2CSCL, pins.I2CSDA)

	p.pca = pca9685.New(machine.I2C1, 0x40)
	p.pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	p.Servos = servo.New(&p.pca)
}

//go:noinline
func (p *Peripherals) setupIMU(spec *AppSpec) {
	if !i2cbus.EnterControl() {
		return
	}
	dev, err := mpu6050.New(machine.I2C1)
	if err != nil {
		recoverI2C1IfStuck()
		i2cbus.LeaveControl()
		return
	}
	i2cbus.LeaveControl()
	p.MPU = dev
	sign := spec.IMUYawSign
	if sign == 0 {
		sign = 1
	}
	p.MPU.SetYawAxis(spec.IMUYawAxis, sign)
}

//go:noinline
func (p *Peripherals) setupSteer(spec *AppSpec) {
	p.steerCh = servoChan{ch: spec.Pins.SteerServoChan}
	p.steerCh.writePulse(p.Servos, control.TurnPulseUs(0, spec.Config.SteerServo))
}

//go:noinline
func (p *Peripherals) setupGimbal(spec *AppSpec, st *control.State) {
	p.pitchCh = servoChan{ch: spec.Pins.GimbalPitchChan}
	p.yawCh = servoChan{ch: spec.Pins.GimbalYawChan}
	pUs, yUs := st.Gimbal.Step(spec.Config.Gimbal)
	p.pitchCh.writePulse(p.Servos, pUs)
	p.yawCh.writePulse(p.Servos, yUs)
}

//go:noinline
func (p *Peripherals) setupOLED() {
	d := oled.New(machine.I2C1, 0x3C)
	d.Init()
	p.Disp.Init(d)
}

// ReadInputs 步骤 1：按 10ms 主节拍分频采集全部传感器输入，写入 p.LastInputs。
func (p *Peripherals) ReadInputs(caps control.Caps, spec *AppSpec, tick uint32, nowMs uint32) {
	in := &p.LastInputs
	*in = control.Inputs{
		NowMs:     nowMs,
		SpeedTick: tick%speedLoopTicks == 0, // 固定 50ms 速度/斜坡节拍（开环与闭环统一）
	}

	if tick%sonarTriggerTicks == 0 {
		muted := caps&control.CAP_SONAR_SERVO != 0 && p.SonarSrv.Muted(nowMs)
		p.pollSonar(nowMs, muted)
	}
	in.SonarMM, in.SonarValid = p.SonarFlt.Reading(nowMs, spec.Config.Avoid.SonarValidWindowMs)

	p.PS2.ClearEdges()
	if tick%ps2ReadTicks == 0 {
		p.PS2.ReadFast(ps2FailLimit)
	}

	if caps&control.CAP_LINE != 0 {
		p.readLine(in)
	}
	if caps&control.CAP_IR != 0 {
		if tick%irReadTicks == 0 {
			p.irLeft = !spec.Pins.IRLeft.Get()
			p.irRight = !spec.Pins.IRRight.Get()
		}
		in.IRLeft = p.irLeft
		in.IRRight = p.irRight
	}
	if caps&control.CAP_IMU != 0 {
		p.readMPU(tick, nowMs, in)
	}
	if caps&control.CAP_ENCODERS != 0 {
		p.readEncoders(tick, in)
	}
	in.PS2 = p.PS2.Input(tick%ps2ReadTicks == 0)
}

func (p *Peripherals) pollSonar(nowMs uint32, muted bool) {
	mm := sonar.TryRead()
	if !muted {
		if mm >= 0 {
			p.SonarFlt.Push(mm, nowMs)
		}
		sonar.Trigger()
	}
}

//go:noinline
func (p *Peripherals) readLine(in *control.Inputs) {
	if p.Line == nil {
		return
	}
	p.lineBits = p.Line.ReadActive()
	in.Line = p.lineBits
}

//go:noinline
func (p *Peripherals) readMPU(tick uint32, nowMs uint32, in *control.Inputs) {
	if p.MPU == nil || !p.MPUCalibrated {
		return
	}
	if tick%mpuUpdateTicks == 0 && i2cbus.EnterControl() {
		p.yawCentiDeg = p.MPU.UpdateAt(nowMs)
		if !p.MPU.Healthy() {
			recoverI2C1IfStuck()
		}
		i2cbus.LeaveControl()
	}
	in.YawCentiDeg = p.yawCentiDeg
	in.IMUOK = p.MPU.Healthy()
}

//go:noinline
func (p *Peripherals) readEncoders(tick uint32, in *control.Inputs) {
	if tick%speedLoopTicks == 0 {
		in.EncValid = p.Enc.Read(int32(speedLoopTicks * 10))
	}
	in.EncDeltaL, in.EncDeltaR = p.Enc.DeltaL, p.Enc.DeltaR
	in.EncCPSL = int32(p.Enc.CPSL)
	in.EncCPSR = int32(p.Enc.CPSR)
}

// ApplyPreControlAction 步骤 2：在控制步进前更新主机覆盖目标与 IMU 复位状态，
// 绝不在此直接写 PCA9685，从而保证同拍每个舵机通道只在步骤 4 统一写入一次，且云台零额外 10ms 延迟。
func (p *Peripherals) ApplyPreControlAction(caps control.Caps, spec *AppSpec, st *control.State, a *comm.Action) {
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE, comm.ACTION_STEERING_PULSE, comm.ACTION_STEERING_CENTER:
		if caps&control.CAP_STEER_SERVO != 0 {
			p.applySteerOverride(spec, a)
		}
	case comm.ACTION_GIMBAL_ANGLE:
		if caps&control.CAP_GIMBAL != 0 {
			st.Gimbal.SetTargetPitch(int16(a.A), spec.Config.Gimbal)
			st.Gimbal.SetTargetYaw(int16(a.B), spec.Config.Gimbal)
		}
	case comm.ACTION_SONAR_ANGLE:
		if caps&control.CAP_SONAR_SERVO != 0 {
			p.hostSonarPulseUs = control.AnglePulseUs(int16(a.A), spec.Config.SonarServo)
			p.hostSonarActive = true
		}
	case comm.ACTION_SONAR_PULSE:
		if caps&control.CAP_SONAR_SERVO != 0 {
			lo, hi := spec.Config.SonarServo.Bounds()
			p.hostSonarPulseUs = clampUint16(a.A, lo, hi)
			p.hostSonarActive = true
		}
	case comm.ACTION_RESET_YAW:
		if caps&control.CAP_IMU != 0 && p.MPU != nil && p.MPUCalibrated && p.MPU.Healthy() {
			p.MPU.ResetYaw()
			p.yawCentiDeg = 0
			p.LastInputs.YawCentiDeg = 0
		}
	}
}

//go:noinline
func (p *Peripherals) applySteerOverride(spec *AppSpec, a *comm.Action) {
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		turn := control.Clamp100((a.A - 90) * 100 / 90)
		p.hostSteerPulseUs = control.TurnPulseUs(turn, spec.Config.SteerServo)
		p.hostSteerActive = true
	case comm.ACTION_STEERING_PULSE:
		lo, hi := spec.Config.SteerServo.Bounds()
		p.hostSteerPulseUs = clampUint16(a.A, lo, hi)
		p.hostSteerActive = true
	case comm.ACTION_STEERING_CENTER:
		p.hostSteerActive = false
	}
}

// ClearHostOverrides 清除上位机舵机/云台覆盖并回中云台。
func (p *Peripherals) ClearHostOverrides(caps control.Caps, spec *AppSpec, st *control.State) {
	p.hostSteerActive = false
	p.hostSonarActive = false
	if caps&control.CAP_GIMBAL != 0 {
		st.Gimbal.Center(spec.Config.Gimbal)
	}
}

// ApplyDrive 步骤 4：全系统唯一执行器硬件写入点（TB6612 + 独立四路 PCA9685 通道）。
func (p *Peripherals) ApplyDrive(caps control.Caps, spec *AppSpec, st *control.State, f control.DriveFrame, nowMs uint32) {
	p.LastFrame = f
	if st.Armed && !st.Failsafe {
		if f.Flags&control.FLAG_BRAKE != 0 {
			p.Drive.Brake()
		} else {
			p.Drive.SetSpeed(f.PWML, f.PWMR)
		}
	} else {
		p.Drive.Stop()
	}

	if p.Ovr.ShouldClear(st) {
		p.ClearHostOverrides(caps, spec, st)
	}

	if caps&control.CAP_STEER_SERVO != 0 {
		p.applySteer(spec, f)
	}
	if caps&control.CAP_SONAR_SERVO != 0 {
		if p.hostSonarActive {
			p.SonarSrv.SetPulse(p.Servos, &p.SonarFlt, p.hostSonarPulseUs, nowMs)
		} else if f.SonarAngle >= 0 {
			p.SonarSrv.Set(p.Servos, &p.SonarFlt, f.SonarAngle, nowMs)
		}
	}
	if caps&control.CAP_GIMBAL != 0 {
		p.applyGimbal(f)
	}
}

//go:noinline
func (p *Peripherals) applySteer(spec *AppSpec, f control.DriveFrame) {
	pulse := control.TurnPulseUs(f.Steering, spec.Config.SteerServo)
	if p.hostSteerActive {
		pulse = p.hostSteerPulseUs
	}
	p.steerCh.writePulse(p.Servos, pulse)
}

//go:noinline
func (p *Peripherals) applyGimbal(f control.DriveFrame) {
	if f.GimbalPitchUs > 0 {
		p.pitchCh.writePulse(p.Servos, f.GimbalPitchUs)
	}
	if f.GimbalYawUs > 0 {
		p.yawCh.writePulse(p.Servos, f.GimbalYawUs)
	}
}

// SendTelemetry 步骤 5：打包 Protocol v2 24B 紧凑遥测并入非阻塞 UART1 TX 环。
func (p *Peripherals) SendTelemetry(
	caps control.Caps,
	spec *AppSpec,
	st *control.State,
	nowMs uint32,
	mailboxOvf bool,
	seq uint8,
) {
	snap := ServoSnapshot{
		SteerDeg:       protocol.ANGLE_INVALID,
		SonarDeg:       p.SonarSrv.TelemetryAngle(),
		GimbalYawDeg:   protocol.ANGLE_INVALID,
		GimbalPitchDeg: protocol.ANGLE_INVALID,
	}
	if caps&control.CAP_STEER_SERVO != 0 {
		snap.SteerDeg = 90
		if p.steerCh.set {
			snap.SteerDeg = control.PulseToSteerAngle(p.steerCh.lastUs, spec.Config.SteerServo)
		}
	}
	if caps&control.CAP_GIMBAL != 0 {
		snap.GimbalPitchDeg = clampAngleU8(st.Gimbal.CurPitch)
		snap.GimbalYawDeg = clampAngleU8(st.Gimbal.CurYaw)
	}

	var speedL, speedR, odomDelta int16
	if caps&control.CAP_ENCODERS != 0 {
		speedL, speedR = p.Enc.CPSL, p.Enc.CPSR
		odomDelta = p.Enc.TakeOdomDelta()
	}
	p.sendTelemetryFrame(spec, st, nowMs, mailboxOvf, seq, speedL, speedR, odomDelta, snap)
}

//go:noinline
func (p *Peripherals) sendTelemetryFrame(
	spec *AppSpec,
	st *control.State,
	nowMs uint32,
	mailboxOvf bool,
	seq uint8,
	speedL, speedR, odomDelta int16,
	snap ServoSnapshot,
) {
	obs := ObstacleDetected(p.LastFrame, &p.LastInputs, spec.Config.Avoid.ObstacleDistThresholdMM)
	t := BuildTelemetry(st, &p.LastInputs, p.LastFrame, speedL, speedR, odomDelta, nowMs, obs, mailboxOvf, snap)
	WriteFrame(spec.Pins.UART, protocol.EncodeTelemetry(t, seq))
}

func clampUint16(v int32, lo, hi uint16) uint16 {
	if v < int32(lo) {
		return lo
	}
	if v > int32(hi) {
		return hi
	}
	return uint16(v)
}

func clampAngleU8(v int16) uint8 {
	if v < 0 {
		return 0
	}
	if v > 180 {
		return 180
	}
	return uint8(v)
}
