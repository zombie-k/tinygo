// Package servoctrl 封装 PCA9685 舵机脉宽/角度换算（PCB V2 双车共用）。
package servoctrl

import "tinygo.org/x/drivers/pca9685"

const (
	TURN_MIN_PULSE_NS = 1_166_666 // 1.167ms -> 约60度
	TURN_MAX_PULSE_NS = 1_833_333 // 1.833ms -> 约120度

	MIN_PULSE_NS = 500_000
	MID_PULSE_NS = 1_500_000
	MAX_PULSE_NS = 2_500_000
	PERIOD_NS    = 20_000_000
	PERIOD_US    = 20_000

	TURN_CHANNEL       = 0
	ULTRASONIC_CHANNEL = 1
)

// Controller 舵机通道控制。
type Controller struct {
	Dev *pca9685.Dev
}

// New 包装已 Configure 的 pca9685.Dev（调用方保持 Dev 生命周期）。
func New(dev *pca9685.Dev) *Controller {
	return &Controller{Dev: dev}
}

func pulseToTick(pulseNs int) uint32 {
	if pulseNs > MAX_PULSE_NS {
		pulseNs = MAX_PULSE_NS
	}
	if pulseNs < MIN_PULSE_NS {
		pulseNs = MIN_PULSE_NS
	}
	val := uint32(pulseNs/1000) * 4096 / PERIOD_US
	if val > 4095 {
		val = 4095
	}
	return val
}

// SetPulse 按纳秒脉宽设置通道。
func (c *Controller) SetPulse(channel uint8, pulseNs int) {
	c.Dev.SetPhased(channel, 0, pulseToTick(pulseNs))
}

// SetAngle 0–180° 映射到 Min–Max 脉宽。
func (c *Controller) SetAngle(channel uint8, angle int) {
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	target := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(angle)/180
	c.SetPulse(channel, int(target))
}

// SetFromStick 将摇杆 -100..100 映射到 Min–Max 脉宽并写入通道。
func (c *Controller) SetFromStick(channel uint8, stick int16) {
	pulseNs := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(stick+100)/200
	if pulseNs > MAX_PULSE_NS {
		pulseNs = MAX_PULSE_NS
	}
	if pulseNs < MIN_PULSE_NS {
		pulseNs = MIN_PULSE_NS
	}
	c.SetPulse(channel, int(pulseNs))
}

// TurnPulseFromStick 转向舵机：摇杆 -100..100 → 限制在 TurnMin/TurnMax 的脉宽。
// offsetNs 为额外偏置（AkeMan 历史使用 +50_000）。
func TurnPulseFromStick(stick int16, offsetNs int64) int {
	pulseNs := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(stick+100)/200
	pulseNs += offsetNs
	if pulseNs > TURN_MAX_PULSE_NS {
		pulseNs = TURN_MAX_PULSE_NS
	}
	if pulseNs < TURN_MIN_PULSE_NS {
		pulseNs = TURN_MIN_PULSE_NS
	}
	return int(pulseNs)
}

// MidTick 中位脉宽对应的 PCA9685 tick。
func MidTick() uint32 {
	return pulseToTick(MID_PULSE_NS)
}

// PulseToTick 导出脉宽换算（Arcade 等自行 SetPhased 时可用）。
func PulseToTick(pulseNs int) uint32 {
	return pulseToTick(pulseNs)
}
