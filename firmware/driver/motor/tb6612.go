//go:build tinygo

package motor

import "machine"

// TB6612 使用同一 TIM 的两路 PWM 通道与四个方向脚驱动双直流电机（默认 20 kHz）。
// 注意：在 STM32F103 上使用 TIM4 时必须先打 TinyGo TIM1 节拍补丁，并在构造后再次调用 board.DisableJTAG。
type TB6612 struct {
	ain1, ain2 machine.Pin
	bin1, bin2 machine.Pin

	pwm      *machine.TIM
	chA, chB uint8
	top      uint32
	calib    Calib
}

// Config 描述 TB6612 的板级连接；PeriodNs=0 默认 PERIOD_20KHZ。
type Config struct {
	PWM      *machine.TIM
	PWMA     machine.Pin
	PWMB     machine.Pin
	AIN1     machine.Pin
	AIN2     machine.Pin
	BIN1     machine.Pin
	BIN2     machine.Pin
	STBY     machine.Pin
	HasSTBY  bool
	PeriodNs uint64
	Calib    Calib
}

// NewTB6612 配置方向脚、可选 STBY 与 PWM 定时器，并立即滑行停车。
func NewTB6612(cfg Config) *TB6612 {
	for _, p := range [...]machine.Pin{cfg.AIN1, cfg.AIN2, cfg.BIN1, cfg.BIN2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}
	if cfg.HasSTBY {
		cfg.STBY.Configure(machine.PinConfig{Mode: machine.PinOutput})
		cfg.STBY.High()
	}
	if cfg.PWM == nil {
		panic("motor: nil PWM timer")
	}
	period := cfg.PeriodNs
	if period == 0 {
		period = PERIOD_20KHZ
	}
	if err := cfg.PWM.Configure(machine.PWMConfig{Period: period}); err != nil {
		panic("motor: PWM configure failed: " + err.Error())
	}
	chA, err := cfg.PWM.Channel(cfg.PWMA)
	if err != nil {
		panic("motor: PWMA channel failed: " + err.Error())
	}
	chB, err := cfg.PWM.Channel(cfg.PWMB)
	if err != nil {
		panic("motor: PWMB channel failed: " + err.Error())
	}

	m := &TB6612{
		ain1:  cfg.AIN1,
		ain2:  cfg.AIN2,
		bin1:  cfg.BIN1,
		bin2:  cfg.BIN2,
		pwm:   cfg.PWM,
		chA:   chA,
		chB:   chB,
		top:   cfg.PWM.Top(),
		calib: cfg.Calib,
	}
	m.Stop()
	return m
}

// SetSpeed 同时设置左右轮占空比（% ∈ [-100, 100]）。
func (m *TB6612) SetSpeed(left, right int16) {
	left, right = ApplyCalib(left, right, m.calib)
	m.set(m.ain1, m.ain2, m.chA, left)
	m.set(m.bin1, m.bin2, m.chB, right)
}

// Stop 让双电机滑行停车（IN1=IN2=0，PWM=0）。
func (m *TB6612) Stop() {
	m.SetSpeed(0, 0)
}

// Brake 执行短路制动（IN1=IN2=1，PWM=0），用于快速吸收惯性滑行。
func (m *TB6612) Brake() {
	for _, p := range [...]machine.Pin{m.ain1, m.ain2, m.bin1, m.bin2} {
		p.High()
	}
	m.pwm.Set(m.chA, 0)
	m.pwm.Set(m.chB, 0)
}

func (m *TB6612) set(p1, p2 machine.Pin, ch uint8, speed int16) {
	in1, in2, mag := Direction(speed)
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
	m.pwm.Set(ch, Duty(mag, m.top))
}
