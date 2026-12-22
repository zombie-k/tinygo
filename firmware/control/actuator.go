// 混控与舵机脉宽换算（纯函数）。
package control

// 本文件负责执行器数学：限幅、正交差速/阿克曼混控和四路 PCA9685 舵机 µs 脉宽映射。
// 输入/输出油门与轮速均为 [-100,100]；舵机脉宽统一为 µs（500..2500）。
// 中间量全部用 int32，避免 16 位溢出且消除 ARM32 上的 int64 软除法。

const (
	SERVO_MIN_PULSE_US uint16 = 500  // 0.5 ms 硬件安全下限（µs）
	SERVO_MID_PULSE_US uint16 = 1500 // 1.5 ms 标准中位（µs）
	SERVO_MAX_PULSE_US uint16 = 2500 // 2.5 ms 硬件安全上限（µs）
)

func clampPulseUs(us int32) uint16 {
	if us < int32(SERVO_MIN_PULSE_US) {
		return SERVO_MIN_PULSE_US
	}
	if us > int32(SERVO_MAX_PULSE_US) {
		return SERVO_MAX_PULSE_US
	}
	return uint16(us)
}

func (cfg ServoConfig) normalized() ServoConfig {
	if cfg.MinPulseUs == 0 {
		cfg.MinPulseUs = SERVO_MIN_PULSE_US
	}
	if cfg.MidPulseUs == 0 {
		cfg.MidPulseUs = SERVO_MID_PULSE_US
	}
	if cfg.MaxPulseUs == 0 {
		cfg.MaxPulseUs = SERVO_MAX_PULSE_US
	}
	if cfg.MinPulseUs < SERVO_MIN_PULSE_US {
		cfg.MinPulseUs = SERVO_MIN_PULSE_US
	}
	if cfg.MaxPulseUs > SERVO_MAX_PULSE_US {
		cfg.MaxPulseUs = SERVO_MAX_PULSE_US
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

// Bounds 返回归一化后的舵机有效脉宽区间 [minUs, maxUs]（µs），保证 500 <= minUs <= maxUs <= 2500。
func (cfg ServoConfig) Bounds() (minUs, maxUs uint16) {
	n := cfg.normalized()
	return n.MinPulseUs, n.MaxPulseUs
}

// Clamp100 将任意 int32 夹到执行器范围 [-100,100] 并转成 int16。
func Clamp100(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}

// ArcadeMix 为差速（滑移转向）底盘混合油门与转向：
// left = throttle + turn，right = throttle - turn。
// 若任一侧绝对值超过 100，则两侧按最大绝对值等比缩放到 100，保持转弯比例
// 而不是只截断一侧（例：50/100 -> 100/-33）。
func ArcadeMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	l := t + u
	r := t - u

	// max 取 |l|、|r| 的较大者，作为缩放分母。
	max := l
	if max < 0 {
		max = -max
	}
	if r > max {
		max = r
	} else if -r > max {
		max = -r
	}
	if max > 100 {
		l = l * 100 / max
		r = r * 100 / max
	}
	return Clamp100(l), Clamp100(r)
}

// AckermannMix 为阿克曼底盘混控：外侧轮保持油门，内侧轮按转向比例减速。
// turn > 0 为右转（右轮内侧）：left=t，right=t*(100-u)/100；
// turn < 0 为左转（左轮内侧）：left=t*(100+u)/100，right=t。
// 反转时 t 为负，公式按幅值同样成立（内轮绝对值更小）。
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	var l, r int32
	switch {
	case u > 0:
		l = t
		r = t * (100 - u) / 100
	case u < 0:
		l = t * (100 + u) / 100
		r = t
	default:
		l = t
		r = t
	}
	return Clamp100(l), Clamp100(r)
}

// mixSteer 按正交转向策略与物理能力位计算左右轮目标与前轮舵机转向指令：
//   - STEER_ACKERMANN（且具备 CAP_STEER_SERVO）：AckermannMix + 前轮打角；
//   - STEER_ARCADE（或无前轮转向舵机）：ArcadeMix + 前轮回中（Steering=0），
//     当 throttle==0 时天然退化为原地坦克旋转。
func mixSteer(strategy SteerStrategy, caps Caps, throttle, turn int16) (left, right, steering int16) {
	if caps&CAP_STEER_SERVO != 0 && strategy == STEER_ACKERMANN {
		left, right = AckermannMix(throttle, turn)
		return left, right, Clamp100(int32(turn))
	}
	left, right = ArcadeMix(throttle, turn)
	return left, right, 0
}

// TurnPulseUs 把转向量 turn [-100,100] 映射为前轮转向舵机脉宽（µs）。
// 若启用 cfg.Invert，先对输入 turn 取反再做分段线性插值，保证输出始终锁死在物理硬端点
// [MinPulseUs, MaxPulseUs] 内且 TrimUs 仅平移中位。
func TurnPulseUs(turn int16, cfg ServoConfig) uint16 {
	n := cfg.normalized()
	t := int32(Clamp100(int32(turn)))
	if n.Invert {
		t = -t
	}
	center := int32(n.MidPulseUs) + int32(n.TrimUs)
	if center < int32(n.MinPulseUs) {
		center = int32(n.MinPulseUs)
	}
	if center > int32(n.MaxPulseUs) {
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
	}
	if pulse > int32(n.MaxPulseUs) {
		pulse = int32(n.MaxPulseUs)
	}
	return uint16(pulse)
}

// PulseToSteerAngle 是 TurnPulseUs 的分段线性逆映射：将前轮转向脉宽（µs）按 cfg 物理端点
// 与中位微调还原为逻辑转向角 [0,180]°（0°=满左、90°=回中、180°=满右），供无云台车型遥测使用。
func PulseToSteerAngle(pulseUs uint16, cfg ServoConfig) uint8 {
	n := cfg.normalized()
	center := int32(n.MidPulseUs) + int32(n.TrimUs)
	if center < int32(n.MinPulseUs) {
		center = int32(n.MinPulseUs)
	}
	if center > int32(n.MaxPulseUs) {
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

// AngleToPulseUs 把逻辑角 [0,180]° 最近整数映射到 [500,2500] µs。
// 对全部 181 个整数角严格满足 AngleToPulseUs(deg) + AngleToPulseUs(180-deg) == 3000，
// 且与 PulseUsToAngle 精确可逆。
func AngleToPulseUs(deg int16) uint16 {
	if deg < 0 {
		deg = 0
	} else if deg > 180 {
		deg = 180
	}
	return uint16(int32(SERVO_MIN_PULSE_US) + (int32(SERVO_MAX_PULSE_US-SERVO_MIN_PULSE_US)*int32(deg)+90)/180)
}

// PulseUsToAngle 把脉宽 [500,2500] µs 四舍五入反算为 [0,180]°。
func PulseUsToAngle(pulseUs uint16) int16 {
	us := int32(clampPulseUs(int32(pulseUs)))
	const span = int32(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)
	return int16(((us-int32(SERVO_MIN_PULSE_US))*180 + span/2) / span)
}

// AnglePulseUs 将声呐/云台逻辑角（0..180°）按 ServoConfig 转换为硬件脉宽（µs）。
// 严格顺序：逻辑角转 µs -> 叠加 TrimUs 并夹紧逻辑软限位 [MinPulseUs, MaxPulseUs] ->
// 若 Invert 则以 3000-us 镜像 -> 硬件安全夹紧 [500,2500]。
func AnglePulseUs(deg int16, cfg ServoConfig) uint16 {
	n := cfg.normalized()
	us := int32(AngleToPulseUs(deg)) + int32(n.TrimUs)
	if us < int32(n.MinPulseUs) {
		us = int32(n.MinPulseUs)
	} else if us > int32(n.MaxPulseUs) {
		us = int32(n.MaxPulseUs)
	}
	if n.Invert {
		us = int32(SERVO_MIN_PULSE_US+SERVO_MAX_PULSE_US) - us
	}
	return clampPulseUs(us)
}

// PulseToLogicalAngle 是 AnglePulseUs 的逆变换：将硬件脉宽（µs）反算回声呐/云台逻辑角 [0,180]°。
func PulseToLogicalAngle(pulseUs uint16, cfg ServoConfig) int16 {
	n := cfg.normalized()
	us := int32(clampPulseUs(int32(pulseUs)))
	if n.Invert {
		us = int32(SERVO_MIN_PULSE_US+SERVO_MAX_PULSE_US) - us
	}
	us -= int32(n.TrimUs)
	return PulseUsToAngle(clampPulseUs(us))
}
