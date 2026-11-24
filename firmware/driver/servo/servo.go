// Package servo 通过 PCA9685 16 通道 PWM 扩展器输出舵机脉冲（车上 I²C 0x40）。
// 硬件：PCA9685 12 位计数，50 Hz 帧 20 ms，tick 频率 4096/20 ms = 204.8 kHz，
// 1 tick≈4.88 µs。
// 换算：tick = pulse_ns/1000 * 4096 / 20000，即脉宽（µs）占 20 ms 的比例。
// 单位/安全：脉宽用 ns，夹到 MIN_PULSE_NS..MAX_PULSE_NS（0.5–2.5 ms）后才换算；
// 超出舵机行程会堵转发热，夹取即保护。
// 边界：通道 0..15，越界忽略；SetAngle 角度夹 0..180；SetFromStick 夹 ±100；
// dev 由调用方配置并保证生命周期。
package servo

import "tinygo.org/x/drivers/pca9685"

// MIN_PULSE_NS、MID_PULSE_NS、MAX_PULSE_NS 是舵机安全行程对应的脉宽：
// 0.5 ms 一端、1.5 ms 中位、2.5 ms 另一端。
const (
	MIN_PULSE_NS int32 = 500_000   // 0.5 ms -> 行程一端
	MID_PULSE_NS int32 = 1_500_000 // 1.5 ms -> 中位
	MAX_PULSE_NS int32 = 2_500_000 // 2.5 ms -> 行程另一端

	// PERIOD_NS 是 50 Hz 舵机帧周期（1e9/50 ns = 20 ms）。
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

// pulseToTick 把脉宽换算成 PCA9685 的 off tick，换算前先夹到
// MIN_PULSE_NS..MAX_PULSE_NS。
//
// pulseNs/1000 先把 ns 截断成 µs，再按 tick = µs*4096/20000 线性映射。
// 例如 0.5 ms→102、1.5 ms→307、2.5 ms→512（均向下取整）。
func pulseToTick(pulseNs int32) uint32 {
	if pulseNs < MIN_PULSE_NS {
		pulseNs = MIN_PULSE_NS
	}
	if pulseNs > MAX_PULSE_NS {
		pulseNs = MAX_PULSE_NS
	}
	tick := uint32(pulseNs/1000) * 4096 / PERIOD_US
	// 防御性上限：正常夹取后最大只有 512，远小于 12 位满量程 4095。
	if tick > 4095 {
		tick = 4095
	}
	return tick
}

// SetPulse 把通道的脉宽设为 pulseNs（纳秒），先夹到 MIN_PULSE_NS..MAX_PULSE_NS。
// 通道号 ≥16、Controller 或 dev 为 nil 时静默忽略。
// SetPhased 的 on=0 表示每帧从计数 0 开始拉高，off tick 决定下降沿位置。
func (c *Controller) SetPulse(channel uint8, pulseNs int32) {
	if c == nil || c.dev == nil || channel >= CHANNEL_COUNT {
		return
	}
	c.dev.SetPhased(channel, 0, pulseToTick(pulseNs))
}

// SetAngle 把角度（度，先夹到 0..180）线性映射到 MIN_PULSE_NS..MAX_PULSE_NS；
// 90° 正好是 1.5 ms 中位。
// 用 int64 计算脉冲：角度夹取后中间值仅 3.6e8，int32 也放得下，这里用 int64
// 是防御性写法，避免以后放宽角度范围时溢出。
func (c *Controller) SetAngle(channel uint8, angle int) {
	if channel >= CHANNEL_COUNT {
		return
	}
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	pulse := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(angle)/180
	c.SetPulse(channel, int32(pulse))
}

// SetFromStick 把摇杆位置（先夹到 -100..100）线性映射到
// MIN_PULSE_NS..MAX_PULSE_NS；0 对应 1.5 ms 中位。
// 同样用 int64 做防御性计算：-100→0.5 ms、0→1.5 ms、+100→2.5 ms。
func (c *Controller) SetFromStick(channel uint8, stick int16) {
	if channel >= CHANNEL_COUNT {
		return
	}
	if stick < -100 {
		stick = -100
	}
	if stick > 100 {
		stick = 100
	}
	pulse := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(stick+100)/200
	c.SetPulse(channel, int32(pulse))
}
