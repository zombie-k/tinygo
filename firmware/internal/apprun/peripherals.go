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

	// 阿克曼前轮转向舵机缓存（PCA9685 通道，仅在 Config.HasSteeringServo && Ext==nil 时启用）
	lastSteerPulse   int32 // 最近一次实际写入 PCA9685 的转向脉宽（ns），用于去重避免无意义 I2C 写入
	steerPulseSet    bool  // lastSteerPulse 是否已初始化
	hostSteerPulseNs int32 // 上位机 PERM_TUNE 下发的持久转向脉宽覆盖值（ns）
	hostSteerActive  bool  // 是否处于上位机转向舵机覆盖态（安全边沿或回中时自动清除）

	hostSonarAngle  int16 // 上位机 PERM_TUNE 下发的持久声呐扫描角覆盖值（0..180°）
	hostSonarActive bool  // 是否处于上位机声呐舵机覆盖态

	LastInputs control.Inputs     // 本拍采集的传感器快照（供遥测、OLED 与扩展钩子复用）
	LastFrame  control.DriveFrame // 本拍控制层输出的驾驶帧（供遥测与 OLED 展示）
}

// Setup 按 AppSpec 能力矩阵统一初始化全部板载外设。
//
//go:noinline
func (p *Peripherals) Setup(spec *AppSpec) {
	pins := spec.Pins
	cfg := spec.Config

	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()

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

	if spec.HasLine {
		p.Line = line.NewSensor(
			pins.Tracking1, pins.Tracking2, pins.Tracking3,
			pins.Tracking4, pins.Tracking5)
	}

	if cfg.HasEncoders {
		p.Enc.Left = encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
		p.Enc.Right = encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
		p.Enc.SignL = int32(cfg.Speed.EncoderSignL)
		p.Enc.SignR = int32(cfg.Speed.EncoderSignR)
	}

	p.SonarFlt.MaxGapMs = cfg.SonarValidWindowMs
	p.SonarSrv.Init(spec.SonarServoChan, spec.HasSonarServoPWM, spec.SonarServoBaseMs, spec.SonarServoMsPerDeg, spec.SonarMuteMaxMs)
	p.hostSonarAngle = control.SONAR_CENTER_DEG

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

	if spec.HasIR {
		pins.IRLeft.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		pins.IRRight.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	}

	p.PS2.Pad = ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

	InitI2C1(pins.I2CSCL, pins.I2CSDA)

	p.pca = pca9685.New(machine.I2C1, 0x40)
	p.pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	p.Servos = servo.New(&p.pca)

	if cfg.HasSteeringServo && spec.Ext == nil {
		p.setSteering(spec.SteeringServoChan, control.TurnPulseNs(0, cfg.Servo))
	}
	p.SonarSrv.Set(p.Servos, &p.SonarFlt, control.SONAR_CENTER_DEG, 0)

	if cfg.HasIMU {
		if dev, err := mpu6050.New(machine.I2C1); err == nil {
			p.MPU = dev
			sign := spec.IMUYawSign
			if sign == 0 {
				sign = 1
			}
			p.MPU.SetYawAxis(spec.IMUYawAxis, sign)
		}
	}

	if spec.Ext != nil && spec.Ext.OnSetup != nil {
		spec.Ext.OnSetup(p)
	}

	d := oled.New(machine.I2C1, 0x3C)
	d.Init()
	if spec.BootOLED != "" {
		d.ShowLineBytes(0, []byte(spec.BootOLED))
		d.Flush()
	}
	p.Disp.Init(d, spec.DrawIntervalMs, spec.FlushIntervalMs)
}

// ReadInputs 按 10ms 主节拍分频采集全部启用的传感器输入。
//
//go:noinline
func (p *Peripherals) ReadInputs(spec *AppSpec, tick uint32, nowMs int64) control.Inputs {
	var in control.Inputs
	in.NowMs = nowMs

	if tick%spec.SonarTriggerTicks == 0 {
		p.SonarSrv.Poll(&p.SonarFlt, nowMs)
	}
	in.SonarMM, in.SonarValid = p.SonarFlt.Reading(nowMs, spec.Config.SonarValidWindowMs)

	p.PS2.ClearPressed()
	if tick%spec.PS2ReadTicks == 0 {
		p.PS2.ReadFast(spec.PS2FailLimit)
	}

	if p.Line != nil {
		raw := p.Line.Read()
		for i := range raw {
			p.lineBits[i] = !raw[i]
		}
		in.Line = p.lineBits
	}

	if spec.HasIR {
		if tick%spec.IRReadTicks == 0 {
			p.irLeft = !spec.Pins.IRLeft.Get()
			p.irRight = !spec.Pins.IRRight.Get()
		}
		in.IRLeft = p.irLeft
		in.IRRight = p.irRight
	}

	if p.MPU != nil {
		if tick%spec.MPUUpdateTicks == 0 && i2cbus.EnterControl() {
			p.MPU.Update()
			i2cbus.LeaveControl()
			p.yawCentiDeg = p.MPU.GetYawCentiDeg()
		}
		in.YawCentiDeg = p.yawCentiDeg
		in.IMUOK = p.MPUCalibrated && p.MPU.Healthy()
	}

	if spec.Config.HasEncoders {
		if tick%spec.EncoderReadTicks == 0 {
			in.EncValid = p.Enc.Read(int32(spec.EncoderReadTicks * 10))
		}
		in.EncDeltaL, in.EncDeltaR = p.Enc.DeltaL, p.Enc.DeltaR
		in.EncLeft = int32(p.Enc.CPSL)
		in.EncRight = int32(p.Enc.CPSR)
	} else {
		// 无编码器开环车型（如 TT）：每 10ms 推进开环斜坡，降低航向保持纠偏滞后。
		in.EncValid = true
	}

	in.PS2 = p.PS2.Input(tick%spec.PS2ReadTicks == 0)

	p.LastInputs = in
	return in
}

// ClearHostOverrides 清除上位机持久舵机/云台覆盖。
func (p *Peripherals) ClearHostOverrides(spec *AppSpec) {
	p.hostSteerActive = false
	p.hostSonarActive = false
	if spec.Ext != nil && spec.Ext.OnClearOverrides != nil {
		spec.Ext.OnClearOverrides()
	}
}

// ApplyDrive 唯一电机写入点，同时更新标准转向/声呐舵机及车型扩展执行器。
//
//go:noinline
func (p *Peripherals) ApplyDrive(spec *AppSpec, st *control.State, f control.DriveFrame) {
	p.LastFrame = f
	ApplyMotor(p.Drive, st, f)

	if p.Ovr.ShouldClear(st) {
		p.ClearHostOverrides(spec)
	}

	hostTune := control.HostAllows(st, control.PERM_TUNE)

	if spec.Config.HasSteeringServo && spec.Ext == nil {
		steer := control.TurnPulseNs(f.Steering, spec.Config.Servo)
		if hostTune && p.hostSteerActive {
			steer = p.hostSteerPulseNs
		}
		p.setSteering(spec.SteeringServoChan, steer)
	}

	sonarAng := f.SonarAngle
	if hostTune && p.hostSonarActive {
		sonarAng = p.hostSonarAngle
	}
	if sonarAng >= 0 {
		p.SonarSrv.Set(p.Servos, &p.SonarFlt, sonarAng, p.LastInputs.NowMs)
	}

	if spec.Ext != nil && spec.Ext.OnApplyDrive != nil {
		spec.Ext.OnApplyDrive(p, st, p.LastInputs, f)
	}
}

// ApplyAction 执行上位机延迟硬件动作。
//
//go:noinline
func (p *Peripherals) ApplyAction(spec *AppSpec, a comm.Action) {
	if spec.Ext != nil && spec.Ext.OnApplyAction != nil {
		if spec.Ext.OnApplyAction(p, a) {
			return
		}
	}
	switch a.Kind {
	case comm.ACTION_STEERING_ANGLE:
		if !spec.Config.HasSteeringServo {
			return
		}
		turn := control.Clamp100((a.A - 90) * 100 / 90)
		pulse := control.TurnPulseNs(turn, spec.Config.Servo)
		p.hostSteerPulseNs = pulse
		p.hostSteerActive = true
		p.setSteering(spec.SteeringServoChan, pulse)
	case comm.ACTION_STEERING_PULSE:
		if !spec.Config.HasSteeringServo {
			return
		}
		pulse := a.A
		if pulse < spec.Config.Servo.MinPulseNs {
			pulse = spec.Config.Servo.MinPulseNs
		} else if pulse > spec.Config.Servo.MaxPulseNs {
			pulse = spec.Config.Servo.MaxPulseNs
		}
		p.hostSteerPulseNs = pulse
		p.hostSteerActive = true
		p.setSteering(spec.SteeringServoChan, pulse)
	case comm.ACTION_STEERING_CENTER:
		if !spec.Config.HasSteeringServo {
			return
		}
		p.hostSteerActive = false
		p.setSteering(spec.SteeringServoChan, control.TurnPulseNs(0, spec.Config.Servo))
	case comm.ACTION_SONAR_ANGLE:
		ang := int16(a.A)
		if ang < 0 {
			ang = 0
		} else if ang > 180 {
			ang = 180
		}
		p.hostSonarAngle = ang
		p.hostSonarActive = true
		p.SonarSrv.Set(p.Servos, &p.SonarFlt, p.hostSonarAngle, p.LastInputs.NowMs)
	case comm.ACTION_RESET_YAW:
		if p.MPU != nil && p.MPUCalibrated && p.MPU.Healthy() {
			p.MPU.ResetYaw()
			p.yawCentiDeg = 0
		}
	}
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
//
//go:noinline
func (p *Peripherals) SendTelemetry(spec *AppSpec, st *control.State, seq uint8) {
	pitchDeg := protocol.ANGLE_INVALID
	if spec.Config.HasSteeringServo && spec.Ext == nil {
		pitchDeg = 90
		if p.steerPulseSet {
			deg := (p.lastSteerPulse - 500_000) * 180 / 2_000_000
			if deg < 0 {
				deg = 0
			} else if deg > 180 {
				deg = 180
			}
			pitchDeg = uint8(deg)
		}
	}
	snap := ServoSnapshot{
		PitchDeg: pitchDeg,
		YawDeg:   protocol.ANGLE_INVALID,
		SonarDeg: p.SonarSrv.TelemetryAngle(),
	}
	if spec.Ext != nil && spec.Ext.ServoTelemetry != nil {
		snap = spec.Ext.ServoTelemetry(snap)
	}
	var cpsL, cpsR int16
	if spec.Config.HasEncoders {
		cpsL, cpsR = p.Enc.CPSL, p.Enc.CPSR
	}
	obs := ObstacleDetected(p.LastFrame, p.LastInputs, spec.Config.ObstacleDistThresholdMM)
	SendTelemetryUART(spec.Pins.UART, st, p.LastInputs, p.LastFrame, cpsL, cpsR, obs, snap, seq)
}

// ServiceDisplay 调度 OLED 重绘与 DMA 刷新。
func (p *Peripherals) ServiceDisplay(spec *AppSpec, nowMs int64, st *control.State, draw func(*oled.Device, *control.State)) {
	allowStart := !spec.PauseOLEDOnAvoid || st.Avoid.Phase == control.AVOID_IDLE
	p.Disp.ServiceWithState(nowMs, spec.DrawIntervalMs, spec.FlushIntervalMs, spec.DMAAbortMs, allowStart, st, draw)
}
