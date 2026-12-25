//go:build tinygo

package servo

import "tinygo.org/x/drivers/pca9685"

// Controller 封装已配置好 50 Hz 周期的 pca9685.Dev，对外统一按微秒脉宽或逻辑角驱动通道 0..15。
type Controller struct {
	dev *pca9685.Dev
}

// New 包装已配置好的 pca9685.Dev（调用方保留 dev 生命周期）。
func New(dev *pca9685.Dev) *Controller {
	return &Controller{dev: dev}
}

// SetPulse 按微秒脉宽驱动指定通道（安全夹紧至 [500, 2500] µs）；越界通道静默忽略。
func (c *Controller) SetPulse(channel uint8, pulseUs uint16) {
	if c == nil || c.dev == nil || channel >= CHANNEL_COUNT {
		return
	}
	c.dev.SetPhased(channel, 0, PulseToTick(pulseUs))
}

// SetAngle 将逻辑角 [0, 180]° 直接换算为 µs 后输出到指定通道（90° = 1500 µs）。
func (c *Controller) SetAngle(channel uint8, angle int) {
	c.SetPulse(channel, AngleToPulseUs(int16(angle)))
}
