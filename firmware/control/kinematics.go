// 底盘运动学混控与舵机换算入口（纯函数，脉宽换算统一委托 firmware/driver/servo）。
package control

import "github.com/zombie-k/tinygo/firmware/driver/servo"

// ackermannInnerDropPct 定义阿克曼满舵（|turn|=100）时内侧轮相对外侧轮的最大降速比例（45%）：
// 满舵内轮保持 55%（k≈0.45 几何下界，对应 ±30° 实车轮距/轴距比），确保转向时内侧轮持续滚动不拖胎。
const ackermannInnerDropPct int32 = 45

// Clamp100 将任意 int32 饱和夹紧至 [-100, 100]。
func Clamp100(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}

// ArcadeMix 差速底盘混控（turn > 0 右转 CW，turn < 0 左转 CCW）：
// left = throttle + turn，right = throttle - turn；任一侧超 100 时等比缩放保持转弯比。
func ArcadeMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	l := t + u
	r := t - u

	maxAbs := l
	if maxAbs < 0 {
		maxAbs = -maxAbs
	}
	if r > maxAbs {
		maxAbs = r
	} else if -r > maxAbs {
		maxAbs = -r
	}
	if maxAbs > 100 {
		l = l * 100 / maxAbs
		r = r * 100 / maxAbs
	}
	return Clamp100(l), Clamp100(r)
}

// AckermannMix 阿克曼底盘混控（外轮保油门，内轮按几何下界 k=0.45 线性减速至最低 55%）：
//   - turn > 0（右转）：left = t, right = t * (10000 - 45*u) / 10000
//   - turn < 0（左转）：left = t * (10000 + 45*u) / 10000, right = t
//
// 倒车（t < 0）时保持内轮幅值更小且符号不变。
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	var l, r int32
	switch {
	case u > 0:
		l = t
		r = t * (10000 - ackermannInnerDropPct*u) / 10000
	case u < 0:
		l = t * (10000 + ackermannInnerDropPct*u) / 10000
		r = t
	default:
		l = t
		r = t
	}
	return Clamp100(l), Clamp100(r)
}

// mixSteer 按编译期能力 caps 与运行期转向策略计算左右轮目标与前轮转向指令。
// 无 CAP_STEER_SERVO 时 LLVM 常量折叠彻底裁剪 AckermannMix 与转向输出。
func mixSteer(strategy SteerStrategy, caps Caps, throttle, turn int16) (left, right, steering int16) {
	if caps&CAP_STEER_SERVO != 0 && strategy == STEER_ACKERMANN {
		left, right = AckermannMix(throttle, turn)
		return left, right, Clamp100(int32(turn))
	}
	left, right = ArcadeMix(throttle, turn)
	return left, right, 0
}

// 以下舵机换算函数统一委托 firmware/driver/servo（全仓唯一 µs 真相源，避免重复公式）。

func TurnPulseUs(turn int16, cfg ServoConfig) uint16 {
	return servo.TurnPulseUs(turn, cfg)
}

func PulseToSteerAngle(pulseUs uint16, cfg ServoConfig) uint8 {
	return servo.PulseToSteerAngle(pulseUs, cfg)
}

func AnglePulseUs(deg int16, cfg ServoConfig) uint16 {
	return servo.AnglePulseUs(deg, cfg)
}

func PulseToLogicalAngle(pulseUs uint16, cfg ServoConfig) int16 {
	return servo.PulseToLogicalAngle(pulseUs, cfg)
}

func AngleToPulseUs(deg int16) uint16 {
	return servo.AngleToPulseUs(deg)
}

func PulseUsToAngle(pulseUs uint16) int16 {
	return servo.PulseUsToAngle(pulseUs)
}
