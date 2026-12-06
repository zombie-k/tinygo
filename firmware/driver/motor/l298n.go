//go:build tinygo

package motor

import "machine"

// L298N 用一路 PWM 定时器的两个通道（ENA/ENB）和四个方向脚驱动两个直流电机。
//
// 引脚/电平：
//
//	ENA/ENB  左/右电机使能 PWM，必须属于同一个 machine.TIM
//	IN1/IN2  左电机方向；IN3/IN4 右电机方向
//
// 速度单位是百分比 [-100,100]，负值反转。方向真值表与 TB6612 相同，复用
// Direction/Duty/Calib。PWM 默认 1 kHz（PeriodNs=0 时取 PERIOD_1KHZ）：
// L298N 模块普遍跟不上 20 kHz；若驱动板更钝可改 PERIOD_100HZ。
// 安全边界：PWM 配置或通道查询失败会在构造时 panic。
//
// 与 TB6612 的差异：无 STBY 脚；Brake 时必须把 ENA/ENB 拉到满占空比，
// 否则 L298N 在 Enable=低时是自由滑行而不是短路刹车。
type L298N struct {
	in1, in2 machine.Pin // 左电机方向
	in3, in4 machine.Pin // 右电机方向

	pwm      *machine.TIM
	chA, chB uint8  // 左、右 PWM 通道号（ENA/ENB）
	top      uint32 // 构造时缓存的周期计数上限
	calib    Calib
}

// L298NConfig 是 L298N 的板级连接。PeriodNs 单位纳秒，0 表示默认 1 kHz。
type L298NConfig struct {
	PWM      *machine.TIM
	ENA      machine.Pin // 左电机 PWM 使能
	ENB      machine.Pin // 右电机 PWM 使能
	IN1      machine.Pin
	IN2      machine.Pin
	IN3      machine.Pin
	IN4      machine.Pin
	PeriodNs uint64
	Calib    Calib // 接线极性；与 TB6612 共用，见 docs/motor-calibration.md
}

// NewL298N 配置方向脚与 PWM 定时器，并立即滑行停车。
// ENA/ENB 必须属于 cfg.PWM 支持 PWM 的引脚；配置或通道查询失败会 panic。
func NewL298N(cfg L298NConfig) *L298N {
	for _, p := range [...]machine.Pin{cfg.IN1, cfg.IN2, cfg.IN3, cfg.IN4} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}

	if cfg.PWM == nil {
		panic("motor: L298N nil PWM timer")
	}
	period := cfg.PeriodNs
	if period == 0 {
		period = PERIOD_1KHZ
	}
	if err := cfg.PWM.Configure(machine.PWMConfig{Period: period}); err != nil {
		panic("motor: L298N PWM configure failed for " + pinName(cfg.ENA) + "/" + pinName(cfg.ENB) + ": " + err.Error())
	}
	chA, err := cfg.PWM.Channel(cfg.ENA)
	if err != nil {
		panic("motor: ENA pin " + pinName(cfg.ENA) + " has no PWM channel: " + err.Error())
	}
	chB, err := cfg.PWM.Channel(cfg.ENB)
	if err != nil {
		panic("motor: ENB pin " + pinName(cfg.ENB) + " has no PWM channel: " + err.Error())
	}

	m := &L298N{
		in1:   cfg.IN1,
		in2:   cfg.IN2,
		in3:   cfg.IN3,
		in4:   cfg.IN4,
		pwm:   cfg.PWM,
		chA:   chA,
		chB:   chB,
		top:   cfg.PWM.Top(),
		calib: cfg.Calib,
	}
	m.SetSpeed(0, 0)
	return m
}

// SetSpeed 同时设置左右轮速度，单位百分比；越界值夹到 ±100。
func (m *L298N) SetSpeed(left, right int16) {
	left, right = ApplyCalib(left, right, m.calib)
	m.set(m.in1, m.in2, m.chA, left)
	m.set(m.in3, m.in4, m.chB, right)
}

// SetSpeedLeft 只设置左轮速度，单位百分比，遵守 Calib 极性/对调/死区标定。
func (m *L298N) SetSpeedLeft(left int16) {
	if m.calib.SwapLR {
		if m.calib.InvertRight {
			left = -left
		}
		m.set(m.in3, m.in4, m.chB, applyDeadzone(left, m.calib.Deadzone))
		return
	}
	if m.calib.InvertLeft {
		left = -left
	}
	m.set(m.in1, m.in2, m.chA, applyDeadzone(left, m.calib.Deadzone))
}

// SetSpeedRight 只设置右轮速度，单位百分比，遵守 Calib 极性/对调/死区标定。
func (m *L298N) SetSpeedRight(right int16) {
	if m.calib.SwapLR {
		if m.calib.InvertLeft {
			right = -right
		}
		m.set(m.in1, m.in2, m.chA, applyDeadzone(right, m.calib.Deadzone))
		return
	}
	if m.calib.InvertRight {
		right = -right
	}
	m.set(m.in3, m.in4, m.chB, applyDeadzone(right, m.calib.Deadzone))
}

// Stop 让两个电机滑行：方向脚全低、使能占空比为 0。
func (m *L298N) Stop() {
	m.SetSpeed(0, 0)
}

// Brake 执行短路刹车：IN1=IN2（IN3=IN4）同为高，并使能满占空比。
// L298N 在 Enable 为低时是自由停车；必须拉高 ENA/ENB 才会真正短路制动。
func (m *L298N) Brake() {
	for _, p := range [...]machine.Pin{m.in1, m.in2, m.in3, m.in4} {
		p.High()
	}
	m.pwm.Set(m.chA, m.top)
	m.pwm.Set(m.chB, m.top)
}

func (m *L298N) set(p1, p2 machine.Pin, ch uint8, speed int16) {
	in1, in2, magnitude := Direction(speed)
	if in1 {
		p1.High()
	} else {
		p1.Low()
	}
	if in2 {
		p2.High()
	} else {
		p2.Low()
	}
	m.pwm.Set(ch, Duty(magnitude, m.top))
}
