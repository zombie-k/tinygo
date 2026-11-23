//go:build tinygo

// Package motor 的 TB6612FNG 双 H 桥实现。
package motor

import "machine"

/*
================================================================================
TB6612FNG 引脚/真值表（先看这里）
================================================================================
每个 H 桥：IN1/IN2 控制方向，PWM 控制占空比，STBY 为总使能（高有效）。
    IN1  IN2  PWM     结果
    1    0    PWM     正转
    0    1    PWM     反转
    0    0    X       滑行停止（coast）
    1    1    X       短路刹车（brake）
STBY=0：整片待机；STBY=1：正常工作。
--------------------------------------------------------------------------------
PWM 频率：TB6612 支持较高频率；默认 20kHz（PeriodNs=50,000），超出人耳听阈，
比 100Hz 更安静。可通过 TB6612Config.PeriodNs 调整。
STBY：如果模块 STBY 已在硬件上拉高，HasSTBY=false；若接了 GPIO，置 true 并给 Pin。
================================================================================
*/

// TB6612Config 是 TB6612FNG 的硬件配置。
type TB6612Config struct {
	PWM      machine.TIM
	PWMA     machine.Pin // 左电机 PWM
	PWMB     machine.Pin // 右电机 PWM
	AIN1     machine.Pin // 左电机方向 1
	AIN2     machine.Pin // 左电机方向 2
	BIN1     machine.Pin // 右电机方向 1
	BIN2     machine.Pin // 右电机方向 2
	STBY     machine.Pin // 可选待机引脚
	HasSTBY  bool        // false 表示 STBY 已硬件拉高，不控制
	PeriodNs uint64      // PWM 周期；0 使用 20kHz（50,000ns）
}

// TB6612 是 TB6612FNG 双路电机驱动。
type TB6612 struct {
	pwm      machine.TIM
	chA, chB uint8
	ain1     machine.Pin
	ain2     machine.Pin
	bin1     machine.Pin
	bin2     machine.Pin
	stby     machine.Pin
	hasSTBY  bool
}

// NewTB6612 初始化 TB6612。初始化后立即 Stop()，避免上电窜车。
func NewTB6612(cfg TB6612Config) *TB6612 {
	period := cfg.PeriodNs
	if period == 0 {
		period = 50_000 // 20kHz
	}

	cfg.AIN1.Configure(machine.PinConfig{Mode: machine.PinOutput})
	cfg.AIN2.Configure(machine.PinConfig{Mode: machine.PinOutput})
	cfg.BIN1.Configure(machine.PinConfig{Mode: machine.PinOutput})
	cfg.BIN2.Configure(machine.PinConfig{Mode: machine.PinOutput})
	cfg.AIN1.Low()
	cfg.AIN2.Low()
	cfg.BIN1.Low()
	cfg.BIN2.Low()

	cfg.PWMA.Configure(machine.PinConfig{Mode: machine.PinOutput})
	cfg.PWMB.Configure(machine.PinConfig{Mode: machine.PinOutput})
	cfg.PWM.Configure(machine.PWMConfig{Period: period})

	chA, _ := cfg.PWM.Channel(cfg.PWMA)
	chB, _ := cfg.PWM.Channel(cfg.PWMB)

	m := &TB6612{
		pwm:     cfg.PWM,
		chA:     chA,
		chB:     chB,
		ain1:    cfg.AIN1,
		ain2:    cfg.AIN2,
		bin1:    cfg.BIN1,
		bin2:    cfg.BIN2,
		stby:    cfg.STBY,
		hasSTBY: cfg.HasSTBY,
	}
	if m.hasSTBY {
		m.stby.Configure(machine.PinConfig{Mode: machine.PinOutput})
		m.stby.High()
	}
	m.Stop()
	return m
}

// SetSpeed 设置左右轮速度（-100..100）。
func (m *TB6612) SetSpeed(left, right int16) {
	m.setWheel(m.ain1, m.ain2, m.chA, left)
	m.setWheel(m.bin1, m.bin2, m.chB, right)
}

// SetSpeedLeft 只设置左轮。
func (m *TB6612) SetSpeedLeft(left int16) {
	m.setWheel(m.ain1, m.ain2, m.chA, left)
}

// SetSpeedRight 只设置右轮。
func (m *TB6612) SetSpeedRight(right int16) {
	m.setWheel(m.bin1, m.bin2, m.chB, right)
}

func (m *TB6612) setWheel(p1, p2 machine.Pin, ch uint8, speed int16) {
	out := Normalize(speed)
	switch out.Dir {
	case 1:
		p1.High()
		p2.Low()
	case -1:
		p1.Low()
		p2.High()
	default:
		p1.Low()
		p2.Low()
	}
	m.pwm.Set(ch, Duty(out.Magnitude, m.pwm.Top()))
}

// Stop 滑行停止：IN1=IN2=0，PWM=0。
func (m *TB6612) Stop() {
	m.ain1.Low()
	m.ain2.Low()
	m.bin1.Low()
	m.bin2.Low()
	m.pwm.Set(m.chA, 0)
	m.pwm.Set(m.chB, 0)
}

// Brake 短路刹车：IN1=IN2=1，PWM=0。
func (m *TB6612) Brake() {
	m.ain1.High()
	m.ain2.High()
	m.bin1.High()
	m.bin2.High()
	m.pwm.Set(m.chA, 0)
	m.pwm.Set(m.chB, 0)
}

// Standby 拉低 STBY（若由 GPIO 控制），整片进入待机。
func (m *TB6612) Standby() {
	if m.hasSTBY {
		m.stby.Low()
		m.Stop()
	}
}

// Wake 拉高 STBY（若由 GPIO 控制）。
func (m *TB6612) Wake() {
	if m.hasSTBY {
		m.stby.High()
	}
}
