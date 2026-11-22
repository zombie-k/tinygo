package car

import "github.com/zombie-k/tinygo/pkg/pid"

// SpeedConfig 是编码器闭环速度环的参数。
// 目标速度以 -100..100 的百分比表示，实际速度为控制周期内的编码器脉冲数。
type SpeedConfig struct {
	Enabled         bool
	MaxPulsesL      int32 // 左轮 50ms 满速脉冲数
	MaxPulsesR      int32 // 右轮 50ms 满速脉冲数
	EncoderSignL    int8  // 编码器方向修正，1 或 -1
	EncoderSignR    int8
	MinPWM          int16 // 电机死区补偿
	Kp, Ki, Kd      int32 // 增量 PID 系数（内部放大 1000 倍）
	SlewLimit       int16 // 每个控制周期 PWM 最大变化量
	StallPWM        int16 // 触发堵转检测的 PWM 下限
	StallCycles     int   // 连续多少个周期无脉冲判定堵转
	ControlPeriodMs int   // 文档用途：速度环周期
}

// SpeedController 是双轮速度闭环控制器。
// 目标为轮速百分比，输出为 -100..100 的 PWM 百分比。
type SpeedController struct {
	cfg SpeedConfig

	pidL *pid.Controller
	pidR *pid.Controller

	targetL int16
	targetR int16
	pwmL    int16
	pwmR    int16

	speedL int32
	speedR int32

	stallL int
	stallR int
	locked bool
}

func NewSpeedController(cfg SpeedConfig) *SpeedController {
	if cfg.MaxPulsesL <= 0 {
		cfg.MaxPulsesL = 370
	}
	if cfg.MaxPulsesR <= 0 {
		cfg.MaxPulsesR = 370
	}
	if cfg.EncoderSignL == 0 {
		cfg.EncoderSignL = 1
	}
	if cfg.EncoderSignR == 0 {
		cfg.EncoderSignR = 1
	}
	if cfg.MinPWM < 0 {
		cfg.MinPWM = 0
	}
	if cfg.MinPWM > 100 {
		cfg.MinPWM = 100
	}
	if cfg.SlewLimit <= 0 {
		cfg.SlewLimit = 100
	}
	if cfg.SlewLimit > 100 {
		cfg.SlewLimit = 100
	}
	if cfg.StallPWM <= 0 {
		cfg.StallPWM = 60
	}
	if cfg.StallCycles <= 0 {
		cfg.StallCycles = 20
	}
	if cfg.ControlPeriodMs <= 0 {
		cfg.ControlPeriodMs = 50
	}
	return &SpeedController{
		cfg:  cfg,
		pidL: pid.New(cfg.Kp, cfg.Ki, cfg.Kd),
		pidR: pid.New(cfg.Kp, cfg.Ki, cfg.Kd),
	}
}

func (s *SpeedController) Enabled() bool { return s.cfg.Enabled }

func (s *SpeedController) SetEnabled(enabled bool) {
	s.cfg.Enabled = enabled
	s.locked = false
	s.stallL = 0
	s.stallR = 0
	s.pidL.Reset()
	s.pidR.Reset()
}

func (s *SpeedController) SetPID(kp, ki, kd int32) {
	s.cfg.Kp, s.cfg.Ki, s.cfg.Kd = kp, ki, kd
	s.pidL.Kp, s.pidL.Ki, s.pidL.Kd = kp, ki, kd
	s.pidR.Kp, s.pidR.Ki, s.pidR.Kd = kp, ki, kd
	s.pidL.Reset()
	s.pidR.Reset()
	s.stallL = 0
	s.stallR = 0
	s.locked = false
}

func (s *SpeedController) SetMaxPulses(left, right int32) {
	if left > 0 {
		s.cfg.MaxPulsesL = left
	}
	if right > 0 {
		s.cfg.MaxPulsesR = right
	}
	s.pidL.Reset()
	s.pidR.Reset()
	s.stallL = 0
	s.stallR = 0
	s.locked = false
}

func (s *SpeedController) SetEncoderSigns(left, right int8) {
	if left == 0 {
		left = 1
	}
	if right == 0 {
		right = 1
	}
	s.cfg.EncoderSignL = left
	s.cfg.EncoderSignR = right
}

func (s *SpeedController) SetTarget(left, right int16) {
	left = Clamp100(int32(left))
	right = Clamp100(int32(right))

	if s.targetL != 0 && left != 0 && (s.targetL > 0) != (left > 0) {
		s.pidL.Reset()
		s.stallL = 0
	}
	if s.targetR != 0 && right != 0 && (s.targetR > 0) != (right > 0) {
		s.pidR.Reset()
		s.stallR = 0
	}

	s.targetL = left
	s.targetR = right
	if left == 0 && right == 0 {
		s.Reset()
	}
}

func (s *SpeedController) Targets() (int16, int16) { return s.targetL, s.targetR }

func (s *SpeedController) Speeds() (int32, int32) { return s.speedL, s.speedR }

func (s *SpeedController) PWM() (int16, int16) { return s.pwmL, s.pwmR }

func (s *SpeedController) Locked() bool { return s.locked }

func (s *SpeedController) Reset() {
	s.targetL = 0
	s.targetR = 0
	s.pwmL = 0
	s.pwmR = 0
	s.speedL = 0
	s.speedR = 0
	s.stallL = 0
	s.stallR = 0
	s.locked = false
	s.pidL.Reset()
	s.pidR.Reset()
}

// Update 输入本周期左右编码器原始脉冲数，返回左右 PWM 百分比。
func (s *SpeedController) Update(rawL, rawR int32) (int16, int16) {
	s.speedL = rawL * int32(s.cfg.EncoderSignL)
	s.speedR = rawR * int32(s.cfg.EncoderSignR)

	if !s.cfg.Enabled {
		s.pwmL = s.openLoop(s.targetL)
		s.pwmR = s.openLoop(s.targetR)
		return s.pwmL, s.pwmR
	}

	if s.locked {
		s.pwmL = 0
		s.pwmR = 0
		return 0, 0
	}

	s.pwmL = s.step(s.targetL, s.speedL, s.pidL, &s.stallL, s.pwmL, s.cfg.MaxPulsesL)
	s.pwmR = s.step(s.targetR, s.speedR, s.pidR, &s.stallR, s.pwmR, s.cfg.MaxPulsesR)

	if s.stallL > s.cfg.StallCycles || s.stallR > s.cfg.StallCycles {
		s.locked = true
		s.pwmL = 0
		s.pwmR = 0
	}
	return s.pwmL, s.pwmR
}

func (s *SpeedController) openLoop(target int16) int16 {
	out := Clamp100(int32(target))
	return s.applyDeadzone(int32(out))
}

func (s *SpeedController) step(target int16, actual int32, ctrl *pid.Controller, stall *int, prev int16, maxPulses int32) int16 {
	if target == 0 {
		ctrl.Reset()
		*stall = 0
		return 0
	}

	setpoint := int32(target) * maxPulses / 100
	inc := ctrl.ComputeIncremental(setpoint, actual)
	out := int32(target) + inc/1000
	out = int32(Clamp100(out))

	limit := int32(s.cfg.SlewLimit)
	if out > int32(prev)+limit {
		out = int32(prev) + limit
	}
	if out < int32(prev)-limit {
		out = int32(prev) - limit
	}
	out = int32(s.applyDeadzone(out))

	stallThreshold := maxPulses / 10
	if stallThreshold < 1 {
		stallThreshold = 1
	}
	if abs32(out) >= int32(s.cfg.StallPWM) && abs32(actual) < stallThreshold {
		*stall++
	} else {
		*stall = 0
	}
	if *stall > s.cfg.StallCycles {
		return 0
	}
	return int16(out)
}

func (s *SpeedController) applyDeadzone(out int32) int16 {
	if out > 0 && out < int32(s.cfg.MinPWM) {
		out = int32(s.cfg.MinPWM)
	}
	if out < 0 && out > -int32(s.cfg.MinPWM) {
		out = -int32(s.cfg.MinPWM)
	}
	return Clamp100(out)
}

func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}
