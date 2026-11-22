// Package motor drives a dual H-bridge motor controller such as the L298N.
package motor

import "machine"

// PWM periods for machine.PWMConfig, in nanoseconds (at 72 MHz these are
// 720000, 72000, 7200 and 3600 timer ticks respectively).
const (
	Period100Hz = 10000000 // 10 ms
	Period1kHz  = 1000000  // 1 ms
	Period10kHz = 100000   // 100 µs
	Period20kHz = 50000    // 50 µs
)

// L298N drives two DC motors from one PWM timer and four direction pins.
// Speeds are percentages in [-100, 100]; negative values reverse the motor.
// The caller must ensure the timer and the enable pins are not used by any
// other peripheral.
type L298N struct {
	in1, in2 machine.Pin // left motor direction
	in3, in4 machine.Pin // right motor direction

	pwm      machine.TIM
	chA, chB uint8 // PWM channels of the left and right enable pins
	top      uint32
}

// NewL298N configures the direction pins and the PWM timer.
// enA and enB must be PWM-capable pins of pwmDevice.
func NewL298N(pwmDevice machine.TIM, enA, enB, in1, in2, in3, in4 machine.Pin) *L298N {
	for _, p := range [...]machine.Pin{in1, in2, in3, in4, enA, enB} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}

	pwmDevice.Configure(machine.PWMConfig{Period: Period100Hz})
	chA, _ := pwmDevice.Channel(enA)
	chB, _ := pwmDevice.Channel(enB)

	return &L298N{
		in1: in1,
		in2: in2,
		in3: in3,
		in4: in4,
		pwm: pwmDevice,
		chA: chA,
		chB: chB,
		top: pwmDevice.Top(),
	}
}

// SetSpeed sets both wheel speeds. Values outside [-100, 100] are clamped.
func (m *L298N) SetSpeed(left, right int16) {
	m.set(m.in1, m.in2, m.chA, left)
	m.set(m.in3, m.in4, m.chB, right)
}

// SetSpeedLeft sets the left wheel speed.
func (m *L298N) SetSpeedLeft(left int16) {
	m.set(m.in1, m.in2, m.chA, left)
}

// SetSpeedRight sets the right wheel speed.
func (m *L298N) SetSpeedRight(right int16) {
	m.set(m.in3, m.in4, m.chB, right)
}

// Stop coasts both motors: direction pins low and zero duty.
func (m *L298N) Stop() {
	m.SetSpeed(0, 0)
}

// set drives one motor. speed is clamped to [-100, 100] and negative values
// reverse the direction. There is no reserved speed value: -1 is a valid slow
// reverse (the legacy driver mistakenly treated 0xFFFF as a sentinel).
func (m *L298N) set(p1, p2 machine.Pin, ch uint8, speed int16) {
	if speed > 100 {
		speed = 100
	} else if speed < -100 {
		speed = -100
	}

	var mag int16
	switch {
	case speed > 0:
		p1.High()
		p2.Low()
		mag = speed
	case speed < 0:
		p1.Low()
		p2.High()
		mag = -speed
	default:
		p1.Low()
		p2.Low()
	}

	m.pwm.Set(ch, uint32(mag)*m.top/100)
}
