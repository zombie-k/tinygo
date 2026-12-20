//go:build tinygo

package apprun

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

// cachedServo 封装单路云台舵机的 I2C1 抢占写入与模式感知缓存去重；
// OLED DMA 忙（EnterControl 返回 false）时直接跳过且不更新缓存，留待下一拍重试。
type cachedServo struct {
	ch      uint8
	cached  bool
	isPulse bool
	last    int32
}

func (s *cachedServo) write(servos *servo.Controller, isPulse bool, val int32) {
	if servos == nil {
		return
	}
	if s.cached && s.isPulse == isPulse && val == s.last {
		return
	}
	if !i2cbus.EnterControl() {
		return
	}
	if isPulse {
		servos.SetPulse(s.ch, val)
	} else {
		servos.SetAngle(s.ch, int(val))
	}
	i2cbus.LeaveControl()
	s.last = val
	s.isPulse = isPulse
	s.cached = true
}

func (s *cachedServo) setAngle(servos *servo.Controller, angle int) {
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	s.write(servos, false, int32(angle))
}

func (s *cachedServo) setPulse(servos *servo.Controller, pulseNs int32) {
	s.write(servos, true, pulseNs)
}

// Peripherals 聚合四套固件共用的外设句柄与运行态快照（静态嵌入 App，零堆分配）。
type Peripherals struct {
	PS2      PS2Reader      // PS2 无线手柄快读器与指数退避恢复状态
	SonarFlt SonarFilter    // 超声波 3 点中值滤波器与有效窗口管理
	SonarSrv SonarServo     // 超声波扫描舵机控制器（含跨角静音窗与残留回波排空）
	Enc      EncoderTracker // 左右硬件正交编码器采样器（输出 50ms 原始增量与 counts/s）
	Disp     DisplayRunner  // OLED 异步 DMA 刷新调度器与超时强断看门狗
	Ovr      OverrideGuard  // 模式/武装/故障安全边沿监测器，用于自动清除上位机舵机覆盖

	Drive         *motor.TB6612     // 双路直流电机 TB6612 驱动（唯一硬件写入点为 ApplyDrive）
	pca           pca9685.Dev       // 挂在 I2C1 (0x40) 的 16 路 PWM 舵机驱动芯片（静态嵌入防逃逸）
	Servos        *servo.Controller // 基于 pca 的舵机角度/脉宽封装
	Line          *line.Sensor      // 5 路红外循迹传感器（未装配时为 nil）
	MPU           *mpu6050.Dev      // 挂在 I2C1 (0x68) 的 MPU6050 六轴 IMU（未装配或初始化失败时为 nil）
	MPUCalibrated bool              // MPU6050 上电静止零偏校准是否成功

	lineBits    [5]bool // 最近一次采样的 5 路循迹状态（已做低有效取反，true=压线）
	irLeft      bool    // 最近一次采样的左前红外障碍标志（true=检测到障碍）
	irRight     bool    // 最近一次采样的右前红外障碍标志（true=检测到障碍）
	yawCentiDeg int32   // 最近一次从 IMU 读出的偏航角缓存（单位 0.01°）

	// 阿克曼前轮转向舵机缓存（PCA9685 通道，仅 CAP_STEER_SERVO 生效）
	lastSteerPulse   int32 // 最近一次实际写入 PCA9685 的转向脉宽（ns），用于去重避免无意义 I2C 写入
	steerPulseSet    bool  // lastSteerPulse 是否已初始化
	hostSteerPulseNs int32 // 上位机 PERM_TUNE 下发的持久转向脉宽覆盖值（ns）
	hostSteerActive  bool  // 是否处于上位机转向舵机覆盖态（安全边沿或回中时自动清除）

	// 二维相机云台缓存（PCA9685 双通道，仅 CAP_GIMBAL 生效）
	gimbalPitchPulse   bool        // true 表示当前处于上位机 CMD_STEERING_PULSE 脉宽直测模式
	gimbalPitchPulseNs int32       // 脉宽直测模式下要写入俯仰通道的目标脉宽（ns）
	pitchServo         cachedServo // 云台俯仰轴写缓存
	yawServo           cachedServo // 云台水平轴写缓存

	hostSonarPulseNs int32 // 上位机 PERM_TUNE 下发的持久声呐脉宽覆盖值（ns）
	hostSonarActive  bool  // 是否处于上位机声呐舵机覆盖态（角度/脉宽统一转脉宽）

	LastInputs control.Inputs     // 本拍采集的传感器快照（供遥测与 OLED 复用）
	LastFrame  control.DriveFrame // 本拍控制层输出的驾驶帧（供遥测与 OLED 展示）
}

// Setup 按编译期能力掩码 caps 统一初始化装配的外设；重叶子保持 noinline 护 4KB 栈，
// 薄分发层由 LLVM 按常量 caps 折叠裁剪未装配外设驱动。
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
		p.setSteering(spec.SteeringServoChan, control.TurnPulseNs(0, spec.Config.Servo))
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
	p.setupOLED(spec)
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
	// TIM4.Channel 会读写 AFIO_MAPR（SWJ_CFG 只写），必须在电机初始化后再次关闭 JTAG 以保护 PA15/PB3/PB4 循迹脚。
	board.DisableJTAG()
}

//go:noinline
func (p *Peripherals) setupLine(spec *AppSpec) {
	pins := spec.Pins
	p.Line = line.NewSensor(
		pins.Tracking1, pins.Tracking2, pins.Tracking3,
		pins.Tracking4, pins.Tracking5)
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
	p.SonarFlt.MaxGapMs = spec.Config.SonarValidWindowMs
	p.SonarSrv.Init(spec.SonarServoChan, hasSonarPWM, spec.SonarServoTrimNs)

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
	if dev, err := mpu6050.New(machine.I2C1); err == nil {
		p.MPU = dev
		sign := spec.IMUYawSign
		if sign == 0 {
			sign = 1
		}
		p.MPU.SetYawAxis(spec.IMUYawAxis, sign)
	}
}

//go:noinline
func (p *Peripherals) setupGimbal(spec *AppSpec, st *control.State) {
	p.pitchServo = cachedServo{ch: spec.GimbalPitchChan}
	p.yawServo = cachedServo{ch: spec.GimbalYawChan}
	pOut, yOut := st.Gimbal.Step(spec.Config.Gimbal)
	p.pitchServo.setAngle(p.Servos, pOut)
	p.yawServo.setAngle(p.Servos, yOut)
}

//go:noinline
func (p *Peripherals) setupOLED(spec *AppSpec) {
	d := oled.New(machine.I2C1, 0x3C)
	d.Init()
	if spec.BootOLED != "" {
		d.ShowLineBytes(0, []byte(spec.BootOLED))
		d.Flush()
	}
	p.Disp.Init(d, drawIntervalMs, flushIntervalMs)
}

// ReadInputs 按 10ms 主节拍分频采集全部启用的传感器输入。
func (p *Peripherals) ReadInputs(caps control.Caps, spec *AppSpec, tick uint32, nowMs int64) control.Inputs {
	var in control.Inputs
	in.NowMs = nowMs

	if tick%sonarTriggerTicks == 0 {
		p.SonarSrv.Poll(&p.SonarFlt, nowMs)
	}
	in.SonarMM, in.SonarValid = p.SonarFlt.Reading(nowMs, spec.Config.SonarValidWindowMs)

	p.PS2.Pressed = 0
	if tick%ps2ReadTicks == 0 {
		p.PS2.ReadFast(ps2FailLimit)
	}

	if caps&control.CAP_LINE != 0 {
		p.readLine(&in)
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
		p.readMPU(tick, &in)
	}
	if caps&control.CAP_ENCODERS != 0 {
		p.readEncoders(tick, &in)
	} else {
		// 无编码器开环车型（如 arcade/tt）：每 10ms 推进开环斜坡，降低航向保持纠偏滞后。
		in.EncValid = true
	}

	in.PS2 = p.PS2.Input(tick%ps2ReadTicks == 0)

	p.LastInputs = in
	return in
}

//go:noinline
func (p *Peripherals) readLine(in *control.Inputs) {
	if p.Line == nil {
		return
	}
	raw := p.Line.Read()
	for i := range raw {
		p.lineBits[i] = !raw[i]
	}
	in.Line = p.lineBits
}

//go:noinline
func (p *Peripherals) readMPU(tick uint32, in *control.Inputs) {
	if p.MPU == nil {
		return
	}
	if tick%mpuUpdateTicks == 0 && i2cbus.EnterControl() {
		p.MPU.Update()
		i2cbus.LeaveControl()
		p.yawCentiDeg = p.MPU.GetYawCentiDeg()
	}
	in.YawCentiDeg = p.yawCentiDeg
	in.IMUOK = p.MPUCalibrated && p.MPU.Healthy()
}

//go:noinline
func (p *Peripherals) readEncoders(tick uint32, in *control.Inputs) {
	if tick%encoderReadTicks == 0 {
		in.EncValid = p.Enc.Read(int32(encoderReadTicks * 10))
	}
	in.EncDeltaL, in.EncDeltaR = p.Enc.DeltaL, p.Enc.DeltaR
	in.EncLeft = int32(p.Enc.CPSL)
	in.EncRight = int32(p.Enc.CPSR)
}

// ClearHostOverrides 清除上位机持久舵机/云台覆盖。
func (p *Peripherals) ClearHostOverrides(caps control.Caps, spec *AppSpec, st *control.State) {
	p.hostSteerActive = false
	p.hostSonarActive = false
	if caps&control.CAP_GIMBAL != 0 {
		p.gimbalPitchPulse = false
		st.Gimbal.Center(spec.Config.Gimbal)
	}
}

// ApplyDrive 唯一电机写入点，同时更新标准转向/声呐舵机及可选二维云台。
func (p *Peripherals) ApplyDrive(caps control.Caps, spec *AppSpec, st *control.State, f control.DriveFrame) {
	p.LastFrame = f
	ApplyMotor(p.Drive, st, f)

	if p.Ovr.ShouldClear(st) {
		p.ClearHostOverrides(caps, spec, st)
	}

	hostTune := control.HostAllows(st, control.PERM_TUNE)

	if caps&control.CAP_STEER_SERVO != 0 {
		p.applySteer(spec, f, hostTune)
	}
	if caps&control.CAP_SONAR_SERVO != 0 {
		if hostTune && p.hostSonarActive {
			p.SonarSrv.SetPulse(p.Servos, &p.SonarFlt, p.hostSonarPulseNs, p.LastInputs.NowMs)
		} else if f.SonarAngle >= 0 {
			p.SonarSrv.Set(p.Servos, &p.SonarFlt, f.SonarAngle, p.LastInputs.NowMs)
		}
	}
	if caps&control.CAP_GIMBAL != 0 {
		p.applyGimbal(st, f, hostTune)
	}
}

//go:noinline
func (p *Peripherals) applySteer(spec *AppSpec, f control.DriveFrame, hostTune bool) {
	steer := control.TurnPulseNs(f.Steering, spec.Config.Servo)
	if hostTune && p.hostSteerActive {
		steer = p.hostSteerPulseNs
	}
	p.setSteering(spec.SteeringServoChan, steer)
}

//go:noinline
func (p *Peripherals) applyGimbal(st *control.State, f control.DriveFrame, hostTune bool) {
	if st.Mode == control.MODE_RC && !st.Failsafe && p.LastInputs.PS2.Present && p.LastInputs.PS2.Buttons&control.BTN_DPAD_MASK != 0 {
		p.gimbalPitchPulse = false
	}
	if p.gimbalPitchPulse && hostTune {
		p.pitchServo.setPulse(p.Servos, p.gimbalPitchPulseNs)
	} else if f.GimbalPitch >= 0 {
		p.pitchServo.setAngle(p.Servos, int(f.GimbalPitch))
	}
	if f.GimbalYaw >= 0 {
		p.yawServo.setAngle(p.Servos, int(f.GimbalYaw))
	}
}

// ApplyAction 执行上位机延迟硬件动作。
func (p *Peripherals) ApplyAction(caps control.Caps, spec *AppSpec, st *control.State, a comm.Action) {
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		if caps&control.CAP_GIMBAL != 0 {
			p.gimbalPitchPulse = false
			st.Gimbal.SetTargetPitch(int(a.A), spec.Config.Gimbal)
		} else if caps&control.CAP_STEER_SERVO != 0 {
			turn := control.Clamp100((a.A - 90) * 100 / 90)
			pulse := control.TurnPulseNs(turn, spec.Config.Servo)
			p.hostSteerPulseNs = pulse
			p.hostSteerActive = true
			p.setSteering(spec.SteeringServoChan, pulse)
		}
	case comm.ACTION_STEERING_PULSE:
		if caps&control.CAP_GIMBAL != 0 {
			p.applyGimbalPulseAction(spec, st, a.A)
		} else if caps&control.CAP_STEER_SERVO != 0 {
			pulse := clampInt32(a.A, spec.Config.Servo.MinPulseNs, spec.Config.Servo.MaxPulseNs)
			p.hostSteerPulseNs = pulse
			p.hostSteerActive = true
			p.setSteering(spec.SteeringServoChan, pulse)
		}
	case comm.ACTION_STEERING_CENTER:
		if caps&control.CAP_GIMBAL != 0 {
			p.gimbalPitchPulse = false
			st.Gimbal.Center(spec.Config.Gimbal)
		} else if caps&control.CAP_STEER_SERVO != 0 {
			p.hostSteerActive = false
			p.setSteering(spec.SteeringServoChan, control.TurnPulseNs(0, spec.Config.Servo))
		}
	case comm.ACTION_GIMBAL_ANGLE:
		if caps&control.CAP_GIMBAL != 0 {
			p.gimbalPitchPulse = false
			st.Gimbal.SetTargetPitch(int(a.A), spec.Config.Gimbal)
			st.Gimbal.SetTargetYaw(int(a.B), spec.Config.Gimbal)
		}
	case comm.ACTION_SONAR_ANGLE:
		if caps&control.CAP_SONAR_SERVO != 0 {
			pulse := p.SonarSrv.AngleToPulseNs(int16(a.A))
			p.hostSonarPulseNs = pulse
			p.hostSonarActive = true
			p.SonarSrv.SetPulse(p.Servos, &p.SonarFlt, pulse, p.LastInputs.NowMs)
		}
	case comm.ACTION_SONAR_PULSE:
		if caps&control.CAP_SONAR_SERVO != 0 {
			p.hostSonarPulseNs = a.A
			p.hostSonarActive = true
			p.SonarSrv.SetPulse(p.Servos, &p.SonarFlt, a.A, p.LastInputs.NowMs)
		}
	case comm.ACTION_RESET_YAW:
		if caps&control.CAP_IMU != 0 {
			if p.MPU != nil && p.MPUCalibrated && p.MPU.Healthy() {
				p.MPU.ResetYaw()
				p.yawCentiDeg = 0
			}
		}
	}
}

//go:noinline
func (p *Peripherals) applyGimbalPulseAction(spec *AppSpec, st *control.State, pulseNs int32) {
	p.gimbalPitchPulse = true
	p.gimbalPitchPulseNs = clampInt32(pulseNs, spec.Config.Servo.MinPulseNs, spec.Config.Servo.MaxPulseNs)
	deg := int((p.gimbalPitchPulseNs - 500_000) * 180 / 2_000_000)
	if spec.Config.Gimbal.PitchInvert {
		deg = 180 - deg
	}
	st.Gimbal.SyncPitch(deg-spec.Config.Gimbal.PitchTrim, spec.Config.Gimbal)
	p.pitchServo.setPulse(p.Servos, p.gimbalPitchPulseNs)
}

// setSteering 通过高优先级 I2C1 仲裁向转向舵机写入脉宽（ns）；相同脉宽自动去重跳过。
func (p *Peripherals) setSteering(channel uint8, pulseNs int32) {
	if p.Servos == nil {
		return
	}
	if p.steerPulseSet && pulseNs == p.lastSteerPulse {
		return
	}
	if !i2cbus.EnterControl() {
		return
	}
	p.Servos.SetPulse(channel, pulseNs)
	i2cbus.LeaveControl()
	p.lastSteerPulse = pulseNs
	p.steerPulseSet = true
}

// SendTelemetry 打包并发送 24B 标准遥测帧。
func (p *Peripherals) SendTelemetry(caps control.Caps, spec *AppSpec, st *control.State, seq uint8) {
	snap := ServoSnapshot{
		PitchDeg: protocol.ANGLE_INVALID,
		YawDeg:   protocol.ANGLE_INVALID,
		SonarDeg: p.SonarSrv.TelemetryAngle(),
	}
	if caps&control.CAP_GIMBAL != 0 {
		snap.PitchDeg = clampAngleU8(st.Gimbal.CurPitch)
		snap.YawDeg = clampAngleU8(st.Gimbal.CurYaw)
		snap.HasGimbalYaw = true
	} else if caps&control.CAP_STEER_SERVO != 0 {
		snap.PitchDeg = 90
		if p.steerPulseSet {
			snap.PitchDeg = uint8(servo.PulseNsToAngle(p.lastSteerPulse))
		}
	}
	var cpsL, cpsR int16
	if caps&control.CAP_ENCODERS != 0 {
		cpsL, cpsR = p.Enc.CPSL, p.Enc.CPSR
	}
	p.sendTelemetryFrame(spec, st, seq, cpsL, cpsR, snap)
}

//go:noinline
func (p *Peripherals) sendTelemetryFrame(spec *AppSpec, st *control.State, seq uint8, cpsL, cpsR int16, snap ServoSnapshot) {
	obs := ObstacleDetected(p.LastFrame, p.LastInputs, spec.Config.ObstacleDistThresholdMM)
	t := BuildTelemetry(st, p.LastInputs, p.LastFrame, cpsL, cpsR, obs, snap)
	WriteFrame(spec.Pins.UART, protocol.EncodeTelemetry(t, seq))
}

func clampInt32(v, lo, hi int32) int32 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}

func clampAngleU8(v int) uint8 {
	if v < 0 {
		return 0
	}
	if v > 180 {
		return 180
	}
	return uint8(v)
}
