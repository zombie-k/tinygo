// Package servo 通过 PCA9685 16 通道 PWM 扩展器输出舵机脉冲（车上 I²C 0x40）。
// 硬件：PCA9685 12 位计数，50 Hz 帧 20 ms，tick 频率 4096/20 ms = 204.8 kHz，
// 1 tick≈4.88 µs。
// 换算：tick = pulse_us * 4096 / 20000，即脉宽（µs）占 20 ms 的比例。
// 单位/安全：脉宽统一用 µs，夹到 MIN_PULSE_US..MAX_PULSE_US（500–2500 µs）后才换算；
// 超出舵机行程会堵转发热，夹取即保护。
// 边界：通道 0..15，越界忽略；SetAngle 角度夹 0..180；
// dev 由调用方配置并保证生命周期。
package servo

import "tinygo.org/x/drivers/pca9685"

// MIN_PULSE_US、MID_PULSE_US、MAX_PULSE_US 是舵机安全行程对应的脉宽（µs）：
// 500 µs 一端、1500 µs 中位、2500 µs 另一端。
const (
	MIN_PULSE_US uint16 = 500  // 0.5 ms -> 行程一端
	MID_PULSE_US uint16 = 1500 // 1.5 ms -> 中位
	MAX_PULSE_US uint16 = 2500 // 2.5 ms -> 行程另一端

	// PERIOD_NS 是 50 Hz 舵机帧周期（1e9/50 ns = 20 ms），供 pca9685.PWMConfig 使用。
	PERIOD_NS uint64 = 20_000_000
	// PERIOD_US 是 PERIOD_NS 的微秒形式，供 tick 换算使用。
	PERIOD_US uint32 = 20_000

	// CHANNEL_COUNT 是 PCA9685 的通道数（通道号 0..15）。
	CHANNEL_COUNT = 16
)

// Controller 驱动一个已配置好的 pca9685.Dev 上的舵机通道。
type Controller struct {
	dev *pca9685.Dev
}

// New 包装一个已经 Configure 过的 pca9685.Dev。调用方保留 dev 的所有权，
// 并必须保证它在 Controller 生命周期内有效。
func New(dev *pca9685.Dev) *Controller {
	return &Controller{dev: dev}
}

// ClampPulseUs 把脉宽（µs）夹在安全行程 [MIN_PULSE_US, MAX_PULSE_US] 内。
func ClampPulseUs(pulseUs int32) uint16 {
	if pulseUs < int32(MIN_PULSE_US) {
		return MIN_PULSE_US
	}
	if pulseUs > int32(MAX_PULSE_US) {
		return MAX_PULSE_US
	}
	return uint16(pulseUs)
}

// pulseToTick 把脉宽（µs）换算成 PCA9685 的 off tick，换算前先夹到
// MIN_PULSE_US..MAX_PULSE_US。
//
// 按 tick = µs*4096/20000 线性映射：500 µs→102、1500 µs→307、2500 µs→512（向下取整）。
func pulseToTick(pulseUs uint16) uint32 {
	return uint32(ClampPulseUs(int32(pulseUs))) * 4096 / PERIOD_US
}

// SetPulse 把通道的脉宽设为 pulseUs（微秒），先夹到 MIN_PULSE_US..MAX_PULSE_US。
// 通道号 ≥16、Controller 或 dev 为 nil 时静默忽略。
// SetPhased 的 on=0 表示每帧从计数 0 开始拉高，off tick 决定下降沿位置。
func (c *Controller) SetPulse(channel uint8, pulseUs uint16) {
	if c == nil || c.dev == nil || channel >= CHANNEL_COUNT {
		return
	}
	c.dev.SetPhased(channel, 0, pulseToTick(pulseUs))
}

// AngleToPulseUs 把角度（先夹到 0..180）最近整数线性映射到 MIN_PULSE_US..MAX_PULSE_US；
// 纯 int32 运算（消 int64 软除），且对全部 0..180° 严格满足
// AngleToPulseUs(deg) + AngleToPulseUs(180-deg) == 3000。
func AngleToPulseUs(angle int) uint16 {
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return uint16(int32(MIN_PULSE_US) + (int32(MAX_PULSE_US-MIN_PULSE_US)*int32(angle)+90)/180)
}

// PulseUsToAngle 把脉宽（先夹到 MIN_PULSE_US..MAX_PULSE_US）四舍五入反算为 0..180°。
// 与 AngleToPulseUs 对所有整数角 0..180 精确可逆。
func PulseUsToAngle(pulseUs uint16) int16 {
	us := int32(ClampPulseUs(int32(pulseUs)))
	const span = int32(MAX_PULSE_US - MIN_PULSE_US)
	return int16(((us-int32(MIN_PULSE_US))*180 + span/2) / span)
}

// SetAngle 把角度（度，先夹到 0..180）线性映射到 MIN_PULSE_US..MAX_PULSE_US；
// 90° 正好是 1500 µs 中位。
func (c *Controller) SetAngle(channel uint8, angle int) {
	c.SetPulse(channel, AngleToPulseUs(angle))
}
