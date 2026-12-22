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

// servoChan 是单路 PCA9685 舵机的扁平 6B 写原语（I2C1 抢占仲裁 + µs 脉宽缓存去重）。
// OLED DMA 忙（EnterControl 返回 false）或未初始化时直接跳过且不更新 set/lastUs，留待下一拍补写。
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

// Peripherals 聚合双车固件共用的外设句柄与运行态快照（静态嵌入 App，零堆分配）。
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

	// 阿克曼前轮转向舵机缓存（PCA9685 ch0，仅 CAP_STEER_SERVO 生效）
	steerCh          servoChan // ch0 转向舵机写缓存（µs）
	hostSteerPulseUs uint16    // 上位机下发的持久转向脉宽覆盖值（µs）
	hostSteerActive  bool      // 是否处于上位机转向舵机覆盖态（安全边沿或回中时自动清除）

	// 二维相机云台缓存（PCA9685 ch2 Yaw / ch3 Pitch，仅 CAP_GIMBAL 生效）
	pitchCh servoChan // 云台俯仰轴写缓存（ch3，µs）
	yawCh   servoChan // 云台水平轴写缓存（ch2，µs）

	hostSonarPulseUs uint16 // 上位机下发的持久声呐脉宽覆盖值（µs）
	hostSonarActive  bool   // 是否处于上位机声呐舵机覆盖态（角度/脉宽统一转脉宽 µs）

	LastInputs control.Inputs     // 本拍采集的传感器快照（供遥测与 OLED 复用）
	LastFrame  control.DriveFrame // 本拍控制层输出的驾驶帧（供遥测与 OLED 展示）
	oledBuf    [64]byte           // DrawOLED 静态复用行缓冲（避免每 250ms 逃逸到堆分配 64B）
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
func (p *Peripherals) setupOLED(spec *AppSpec) {
	d := oled.New(machine.I2C1, 0x3C)
	d.Init()
	p.Disp.Init(d, drawIntervalMs, flushIntervalMs)
}

// ReadInputs 按 10ms 主节拍分频采集全部启用的传感器输入，直接写入 p.LastInputs（零栈拷贝）。
func (p *Peripherals) ReadInputs(caps control.Caps, spec *AppSpec, tick uint32, nowMs int64) {
	in := &p.LastInputs
	*in = control.Inputs{NowMs: nowMs}

	if tick%sonarTriggerTicks == 0 {
		muted := caps&control.CAP_SONAR_SERVO != 0 && p.SonarSrv.Muted(nowMs)
		p.pollSonar(nowMs, muted)
	}
	in.SonarMM, in.SonarValid = p.SonarFlt.Reading(nowMs, spec.Config.Avoid.SonarValidWindowMs)

	p.PS2.Pressed = 0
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
		p.readMPU(tick, in)
	}
	if caps&control.CAP_ENCODERS != 0 {
		p.readEncoders(tick, in)
	} else {
		// 无编码器开环变体：每 10ms 推进开环斜坡，降低航向保持纠偏滞后。
		in.EncValid = true
	}

	in.PS2 = p.PS2.Input(tick%ps2ReadTicks == 0)
}

// pollSonar 独立读取 HC-SR04 超声波回波并在非静音窗推进三点中值滤波与新一轮 Trigger。
func (p *Peripherals) pollSonar(nowMs int64, muted bool) {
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
	in.EncCPSL = int32(p.Enc.CPSL)
	in.EncCPSR = int32(p.Enc.CPSR)
}

// ClearHostOverrides 清除上位机持久舵机/云台覆盖并回中云台。
func (p *Peripherals) ClearHostOverrides(caps control.Caps, spec *AppSpec, st *control.State) {
	p.hostSteerActive = false
	p.hostSonarActive = false
	if caps&control.CAP_GIMBAL != 0 {
		st.Gimbal.Center(spec.Config.Gimbal)
	}
}

// ApplyDrive 唯一电机写入点，同时更新 ch0 转向、ch1 声呐与 ch2/ch3 二维云台（四通道严格独立）。
func (p *Peripherals) ApplyDrive(caps control.Caps, spec *AppSpec, st *control.State, f control.DriveFrame) {
	p.LastFrame = f
	ApplyMotor(p.Drive, st, f)

	if p.Ovr.ShouldClear(st) {
		p.ClearHostOverrides(caps, spec, st)
	}

	if caps&control.CAP_STEER_SERVO != 0 {
		p.applySteer(spec, f)
	}
	if caps&control.CAP_SONAR_SERVO != 0 {
		if p.hostSonarActive {
			p.SonarSrv.SetPulse(p.Servos, &p.SonarFlt, p.hostSonarPulseUs, p.LastInputs.NowMs)
		} else if f.SonarAngle >= 0 {
			p.SonarSrv.Set(p.Servos, &p.SonarFlt, f.SonarAngle, p.LastInputs.NowMs)
		}
	}
	if caps&control.CAP_GIMBAL != 0 {
		p.applyGimbal(f)
	}
}

//go:noinline
func (p *Peripherals) applySteer(spec *AppSpec, f control.DriveFrame) {
	steer := control.TurnPulseUs(f.Steering, spec.Config.SteerServo)
	if p.hostSteerActive {
		steer = p.hostSteerPulseUs
	}
	p.steerCh.writePulse(p.Servos, steer)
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

// ApplyAction 执行上位机延迟硬件动作：ch0 转向、ch1 声呐、ch2/ch3 云台严格分离，互不覆盖。
func (p *Peripherals) ApplyAction(caps control.Caps, spec *AppSpec, st *control.State, a *comm.Action) {
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE, comm.ACTION_STEERING_PULSE, comm.ACTION_STEERING_CENTER:
		if caps&control.CAP_STEER_SERVO != 0 {
			p.applySteerAction(spec, a)
		}
	case comm.ACTION_GIMBAL_ANGLE:
		if caps&control.CAP_GIMBAL != 0 {
			st.Gimbal.SetTargetPitch(int16(a.A), spec.Config.Gimbal)
			st.Gimbal.SetTargetYaw(int16(a.B), spec.Config.Gimbal)
		}
	case comm.ACTION_SONAR_ANGLE:
		if caps&control.CAP_SONAR_SERVO != 0 {
			pulse := control.AnglePulseUs(int16(a.A), spec.Config.SonarServo)
			p.hostSonarPulseUs = pulse
			p.hostSonarActive = true
			p.SonarSrv.SetPulse(p.Servos, &p.SonarFlt, pulse, p.LastInputs.NowMs)
		}
	case comm.ACTION_SONAR_PULSE:
		if caps&control.CAP_SONAR_SERVO != 0 {
			lo, hi := spec.Config.SonarServo.Bounds()
			pulse := clampUint16(a.A, lo, hi)
			p.hostSonarPulseUs = pulse
			p.hostSonarActive = true
			p.SonarSrv.SetPulse(p.Servos, &p.SonarFlt, pulse, p.LastInputs.NowMs)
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
func (p *Peripherals) applySteerAction(spec *AppSpec, a *comm.Action) {
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		turn := control.Clamp100((a.A - 90) * 100 / 90)
		pulse := control.TurnPulseUs(turn, spec.Config.SteerServo)
		p.hostSteerPulseUs = pulse
		p.hostSteerActive = true
		p.steerCh.writePulse(p.Servos, pulse)
	case comm.ACTION_STEERING_PULSE:
		lo, hi := spec.Config.SteerServo.Bounds()
		pulse := clampUint16(a.A, lo, hi)
		p.hostSteerPulseUs = pulse
		p.hostSteerActive = true
		p.steerCh.writePulse(p.Servos, pulse)
	case comm.ACTION_STEERING_CENTER:
		p.hostSteerActive = false
		p.steerCh.writePulse(p.Servos, control.TurnPulseUs(0, spec.Config.SteerServo))
	}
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
		if p.steerCh.set {
			snap.PitchDeg = control.PulseToSteerAngle(p.steerCh.lastUs, spec.Config.SteerServo)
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
	obs := ObstacleDetected(p.LastFrame, p.LastInputs, spec.Config.Avoid.ObstacleDistThresholdMM)
	t := BuildTelemetry(st, p.LastInputs, p.LastFrame, cpsL, cpsR, obs, snap)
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
