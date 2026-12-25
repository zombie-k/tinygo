// Package servo 提供 PCA9685 50 Hz 舵机驱动与全栈唯一的微秒（µs）脉宽换算真相源。
//
// 核心约束：
//   - 脉宽统一以 µs 为唯一换算基准（硬件安全区间 [500, 2500] µs）；
//   - AngleToPulseUs 采用四舍五入 500 + (2000*deg + 90)/180，对全部 0..180° 严格镜像对称；
//   - 云台/声呐（AnglePulseUs）先逻辑域加 TrimUs 并夹紧 [MinPulseUs, MaxPulseUs]，再按 Invert 镜像 3000-us 护线；
//   - 前轮转向（TurnPulseUs）若启用 Invert，先对输入 turn 取反再做分段线性插值，避免非对称拉杆顶死物理端点；
//   - 全部换算使用纯 32 位整数，零浮点、零 64 位软除法、零堆分配。
package servo

const (
	MIN_PULSE_US uint16 = 500  // 0.5 ms 硬件安全下限（µs）
	MID_PULSE_US uint16 = 1500 // 1.5 ms 标准中位（µs）
	MAX_PULSE_US uint16 = 2500 // 2.5 ms 硬件安全上限（µs）

	PERIOD_NS     uint64 = 20_000_000 // 50 Hz 帧周期（ns），供 pca9685.PWMConfig 使用
	PERIOD_US     uint32 = 20_000     // 50 Hz 帧周期（µs），供 tick 换算使用
	CHANNEL_COUNT        = 16         // PCA9685 通道数（0..15）
)

// Config 描述单路 PCA9685 舵机的微秒级标定参数（ARM32 上 10B，align=2）。
// 零值安全约定：MinPulseUs==0 -> 500，MidPulseUs==0 -> 1500，MaxPulseUs==0 -> 2500。
type Config struct {
	MinPulseUs uint16 // 转向：物理左端点；声呐/云台：逻辑软下限（µs）
	MidPulseUs uint16 // 中位/回中脉宽（µs）
	MaxPulseUs uint16 // 转向：物理右端点；声呐/云台：逻辑软上限（µs）
	TrimUs     int16  // 机械中位微调（µs）
	Invert     bool   // 反装标志
}

// Normalized 返回经安全边界归一化后的 Config 副本（保证 500 <= Min <= Mid <= Max <= 2500）。
func (cfg Config) Normalized() Config {
	if cfg.MinPulseUs == 0 {
		cfg.MinPulseUs = MIN_PULSE_US
	}
	if cfg.MidPulseUs == 0 {
		cfg.MidPulseUs = MID_PULSE_US
	}
	if cfg.MaxPulseUs == 0 {
		cfg.MaxPulseUs = MAX_PULSE_US
	}
	if cfg.MinPulseUs < MIN_PULSE_US {
		cfg.MinPulseUs = MIN_PULSE_US
	}
	if cfg.MaxPulseUs > MAX_PULSE_US {
		cfg.MaxPulseUs = MAX_PULSE_US
	}
	if cfg.MinPulseUs > cfg.MaxPulseUs {
		cfg.MinPulseUs, cfg.MaxPulseUs = cfg.MaxPulseUs, cfg.MinPulseUs
	}
	if cfg.MidPulseUs < cfg.MinPulseUs {
		cfg.MidPulseUs = cfg.MinPulseUs
	} else if cfg.MidPulseUs > cfg.MaxPulseUs {
		cfg.MidPulseUs = cfg.MaxPulseUs
	}
	return cfg
}

// Bounds 返回归一化后的有效脉宽区间 [minUs, maxUs]（µs）。
func (cfg Config) Bounds() (minUs, maxUs uint16) {
	n := cfg.Normalized()
	return n.MinPulseUs, n.MaxPulseUs
}

// ClampPulseUs 将任意微秒脉宽夹紧至硬件安全行程 [MIN_PULSE_US, MAX_PULSE_US]。
func ClampPulseUs(pulseUs int32) uint16 {
	if pulseUs < int32(MIN_PULSE_US) {
		return MIN_PULSE_US
	}
	if pulseUs > int32(MAX_PULSE_US) {
		return MAX_PULSE_US
	}
	return uint16(pulseUs)
}

// PulseToTick 将脉宽（µs）先夹紧安全行程，再线性换算为 PCA9685 12 位 off tick（4096 / 20000 µs）。
func PulseToTick(pulseUs uint16) uint32 {
	return uint32(ClampPulseUs(int32(pulseUs))) * 4096 / PERIOD_US
}

// AngleToPulseUs 将逻辑角 [0, 180]° 四舍五入映射到 [500, 2500] µs。
// 对全部 181 个整数角严格满足 AngleToPulseUs(deg) + AngleToPulseUs(180-deg) == 3000，
// 且与 PulseUsToAngle 精确可逆。
func AngleToPulseUs(deg int16) uint16 {
	if deg < 0 {
		deg = 0
	} else if deg > 180 {
		deg = 180
	}
	return uint16(int32(MIN_PULSE_US) + (int32(MAX_PULSE_US-MIN_PULSE_US)*int32(deg)+90)/180)
}

// PulseUsToAngle 将脉宽 [500, 2500] µs 四舍五入反算为 [0, 180]°。
func PulseUsToAngle(pulseUs uint16) int16 {
	us := int32(ClampPulseUs(int32(pulseUs)))
	const span = int32(MAX_PULSE_US - MIN_PULSE_US)
	return int16(((us-int32(MIN_PULSE_US))*180 + span/2) / span)
}

// AnglePulseUs 将声呐/云台逻辑角 [0, 180]° 按 Config 映射为硬件脉宽（µs）。
// 严格顺序：逻辑角转 µs -> 叠加 TrimUs -> 夹紧逻辑软限位 [MinPulseUs, MaxPulseUs] ->
// 若 Invert 则镜像 3000-us（保护倒装舵机线束不越限） -> 硬件安全夹紧 [500, 2500]。
func AnglePulseUs(deg int16, cfg Config) uint16 {
	n := cfg.Normalized()
	us := int32(AngleToPulseUs(deg)) + int32(n.TrimUs)
	if us < int32(n.MinPulseUs) {
		us = int32(n.MinPulseUs)
	} else if us > int32(n.MaxPulseUs) {
		us = int32(n.MaxPulseUs)
	}
	if n.Invert {
		us = int32(MIN_PULSE_US+MAX_PULSE_US) - us
	}
	return ClampPulseUs(us)
}

// PulseToLogicalAngle 是 AnglePulseUs 的逆变换：将硬件脉宽（µs）反算为逻辑角 [0, 180]°。
func PulseToLogicalAngle(pulseUs uint16, cfg Config) int16 {
	n := cfg.Normalized()
	us := int32(ClampPulseUs(int32(pulseUs)))
	if n.Invert {
		us = int32(MIN_PULSE_US+MAX_PULSE_US) - us
	}
	us -= int32(n.TrimUs)
	return PulseUsToAngle(ClampPulseUs(us))
}

// TurnPulseUs 将转向指令 turn ∈ [-100, 100]（左负右正）映射为前轮转向硬件脉宽（µs）。
// 若启用 Invert，先对输入 turn 取反再围绕 center=clamp(Mid+Trim, Min, Max) 分段线性插值，
// 保证非对称拉杆的物理硬端点 [MinPulseUs, MaxPulseUs] 永不越界顶死。
func TurnPulseUs(turn int16, cfg Config) uint16 {
	n := cfg.Normalized()
	t := int32(turn)
	if t > 100 {
		t = 100
	} else if t < -100 {
		t = -100
	}
	if n.Invert {
		t = -t
	}
	center := int32(n.MidPulseUs) + int32(n.TrimUs)
	if center < int32(n.MinPulseUs) {
		center = int32(n.MinPulseUs)
	} else if center > int32(n.MaxPulseUs) {
		center = int32(n.MaxPulseUs)
	}

	var pulse int32
	switch {
	case t < 0:
		pulse = center + t*(center-int32(n.MinPulseUs))/100
	case t > 0:
		pulse = center + t*(int32(n.MaxPulseUs)-center)/100
	default:
		pulse = center
	}
	if pulse < int32(n.MinPulseUs) {
		pulse = int32(n.MinPulseUs)
	} else if pulse > int32(n.MaxPulseUs) {
		pulse = int32(n.MaxPulseUs)
	}
	return uint16(pulse)
}

// PulseToSteerAngle 是 TurnPulseUs 的分段线性逆映射：将前轮硬件脉宽（µs）还原为逻辑角
// [0, 180]°（0°=满左，90°=回中，180°=满右），供 Protocol v2 Telemetry.SteerDeg 使用。
func PulseToSteerAngle(pulseUs uint16, cfg Config) uint8 {
	n := cfg.Normalized()
	center := int32(n.MidPulseUs) + int32(n.TrimUs)
	if center < int32(n.MinPulseUs) {
		center = int32(n.MinPulseUs)
	} else if center > int32(n.MaxPulseUs) {
		center = int32(n.MaxPulseUs)
	}

	p := int32(pulseUs)
	if p < int32(n.MinPulseUs) {
		p = int32(n.MinPulseUs)
	} else if p > int32(n.MaxPulseUs) {
		p = int32(n.MaxPulseUs)
	}

	var delta int32
	if p < center {
		if span := center - int32(n.MinPulseUs); span > 0 {
			delta = -(((center-p)*90 + span/2) / span)
		}
	} else if p > center {
		if span := int32(n.MaxPulseUs) - center; span > 0 {
			delta = ((p-center)*90 + span/2) / span
		}
	}
	if n.Invert {
		delta = -delta
	}
	deg := 90 + delta
	if deg < 0 {
		return 0
	}
	if deg > 180 {
		return 180
	}
	return uint8(deg)
}
