// Package servo writes hobby-servo pulses through a PCA9685 16-channel PWM
// expander (0x40 on the cars' I2C bus).
//
// Pulse widths are expressed in nanoseconds and clamped to the servo-safe
// MinPulseNs..MaxPulseNs range before conversion to a 12-bit PCA9685 tick.
// Channel numbers outside 0..15 are rejected instead of being passed to the
// expander.
package servo

import "tinygo.org/x/drivers/pca9685"

const (
	MinPulseNs int32 = 500_000   // 0.5 ms -> one end of travel
	MidPulseNs int32 = 1_500_000 // 1.5 ms -> centre
	MaxPulseNs int32 = 2_500_000 // 2.5 ms -> other end of travel

	// PeriodNs is the 50 Hz servo frame (period = 1e9/50 ns).
	PeriodNs uint64 = 20_000_000
	// PeriodUs is PeriodNs in microseconds for the tick conversion.
	PeriodUs uint32 = 20_000

	ChannelCount = 16
)

// Controller drives servo channels of one configured pca9685.Dev.
type Controller struct {
	dev *pca9685.Dev
}

// New wraps an already Configure'd pca9685.Dev. The caller keeps ownership of
// dev and must keep it alive for the controller's lifetime.
func New(dev *pca9685.Dev) *Controller {
	return &Controller{dev: dev}
}

// pulseToTick converts a pulse width to a PCA9685 off-tick after clamping it
// to MinPulseNs..MaxPulseNs.
func pulseToTick(pulseNs int32) uint32 {
	if pulseNs < MinPulseNs {
		pulseNs = MinPulseNs
	}
	if pulseNs > MaxPulseNs {
		pulseNs = MaxPulseNs
	}
	tick := uint32(pulseNs/1000) * 4096 / PeriodUs
	if tick > 4095 {
		tick = 4095
	}
	return tick
}

// SetPulse sets channel to a pulse width in nanoseconds, clamped to
// MinPulseNs..MaxPulseNs. Channels above 15 are ignored.
func (c *Controller) SetPulse(channel uint8, pulseNs int32) {
	if c == nil || c.dev == nil || channel >= ChannelCount {
		return
	}
	c.dev.SetPhased(channel, 0, pulseToTick(pulseNs))
}

// SetAngle maps an angle in degrees (clamped to 0..180) linearly onto
// MinPulseNs..MaxPulseNs; 90 degrees is the 1.5 ms centre.
func (c *Controller) SetAngle(channel uint8, angle int) {
	if channel >= ChannelCount {
		return
	}
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	pulse := int64(MinPulseNs) + int64(MaxPulseNs-MinPulseNs)*int64(angle)/180
	c.SetPulse(channel, int32(pulse))
}

// SetFromStick maps a stick position (clamped to -100..100) linearly onto
// MinPulseNs..MaxPulseNs; 0 is the 1.5 ms centre.
func (c *Controller) SetFromStick(channel uint8, stick int16) {
	if channel >= ChannelCount {
		return
	}
	if stick < -100 {
		stick = -100
	}
	if stick > 100 {
		stick = 100
	}
	pulse := int64(MinPulseNs) + int64(MaxPulseNs-MinPulseNs)*int64(stick+100)/200
	c.SetPulse(channel, int32(pulse))
}
