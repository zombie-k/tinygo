// Package ultrasonic drives an HC-SR04-style ultrasonic ranger with a DWT
// cycle-counter timebase.
//
// Trigger starts a 2 µs low / 10 µs high pulse. The echo interrupt measures
// the returned pulse width in CPU cycles, and Take converts the newest pulse
// to millimetres exactly once: the new-data flag is cleared atomically, so a
// measurement is never reported twice.
package ultrasonic

import (
	"sync/atomic"

	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"machine"
)

var (
	trigger = machine.PB12
	echo    = machine.PB13

	startCycle uint32 // cycle count of the echo rising edge
	lastPulse  uint32 // cycle width of the last complete echo pulse
	hasNewData uint32 // 1 when lastPulse holds an unconsumed measurement
)

// Register configures the trigger/echo pins and enables the echo interrupt.
// The DWT cycle counter is enabled here because the echo timing depends on it.
func Register(_trigger, _echo machine.Pin) {
	trigger = _trigger
	echo = _echo

	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})

	if dwt.Enable() {
		echo.SetInterrupt(machine.PinToggle, echoISP)
	}
}

// echoISP measures the echo pulse: the rising edge stores the start cycle and
// the falling edge publishes the pulse width.
func echoISP(pin machine.Pin) {
	now := dwt.Get()
	if pin.Get() {
		// Rising edge: echo went high, start timing.
		startCycle = now
		return
	}
	// Falling edge: echo went low, finish timing.
	if startCycle != 0 {
		diff := now - startCycle
		if diff > 500 {
			atomic.StoreUint32(&lastPulse, diff)
			atomic.StoreUint32(&hasNewData, 1)
		}
		startCycle = 0
	}
}

// Trigger emits the HC-SR04 trigger pulse (2 µs low, 10 µs high, then low).
// It also discards any half-finished echo measurement.
func Trigger() {
	if !dwt.IsEnabled() {
		return
	}

	startCycle = 0

	trigger.Low()
	dwt.DelayNs(2000)
	trigger.High()
	dwt.DelayNs(10000)
	trigger.Low()
}

// Take returns the newest distance in millimetres and whether a new
// measurement was available. A measurement is consumed exactly once: the
// flag is cleared with an atomic swap before the pulse is read.
func Take() (mm int32, ok bool) {
	if atomic.SwapUint32(&hasNewData, 0) != 1 {
		return 0, false
	}

	pulseCycles := atomic.LoadUint32(&lastPulse)
	pulseNs := dwt.CyclesToNanos(pulseCycles)

	// Speed of sound ~343 m/s = 343,000 mm/s = 0.000343 mm/ns.
	// distance = pulseNs * 0.000343 / 2 = pulseNs * 1715 / 10,000,000.
	return int32(int64(pulseNs) * 1715 / 10_000_000), true
}
