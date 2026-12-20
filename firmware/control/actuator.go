// 混控与舵机脉宽换算（纯函数）。
package control

// 本文件负责执行器数学：限幅、正交差速/阿克曼混控和转向舵机脉宽映射。
// 输入/输出油门与轮速均为 [-100,100]；舵机脉宽统一为 ns。
// 中间量用 int32/int64，避免增益相乘在 16 位上溢出。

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

// TurnPulseNs 把转向量 turn [-100,100] 映射为舵机脉宽（ns）。
// 中位取 MID_PULSE_NS+TrimNs；负向线性插值到 MIN_PULSE_NS，正向插值到
// MAX_PULSE_NS，公式：
//
//	t<0: center + t*(center-MIN_PULSE_NS)/100
//	t>0: center + t*(MAX_PULSE_NS-center)/100
//
// 最后再夹到 [MIN_PULSE_NS,MAX_PULSE_NS]，保证 Trim 再大也不会越过机械端点。
func TurnPulseNs(turn int16, cfg ServoConfig) int32 {
	t := int64(Clamp100(int32(turn)))
	center := int64(cfg.MidPulseNs) + int64(cfg.TrimNs)
	if center < int64(cfg.MinPulseNs) {
		center = int64(cfg.MinPulseNs)
	}
	if center > int64(cfg.MaxPulseNs) {
		center = int64(cfg.MaxPulseNs)
	}

	var pulse int64
	switch {
	case t < 0:
		pulse = center + t*(center-int64(cfg.MinPulseNs))/100
	case t > 0:
		pulse = center + t*(int64(cfg.MaxPulseNs)-center)/100
	default:
		pulse = center
	}

	if pulse < int64(cfg.MinPulseNs) {
		pulse = int64(cfg.MinPulseNs)
	}
	if pulse > int64(cfg.MaxPulseNs) {
		pulse = int64(cfg.MaxPulseNs)
	}
	return int32(pulse)
}
