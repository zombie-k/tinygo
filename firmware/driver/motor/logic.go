// Package motor 驱动双路 H 桥直流电机（TB6612FNG，默认 20 kHz PWM）。
//
// 本文件包含主机可单测的纯逻辑：速度限幅、H 桥方向真值表、占空比换算与极性标定。
// 约定：输入 speed ∈ [-100, 100]（%，正=前进，负=反转，0=滑行；短路刹车由 Brake 显式触发）。
package motor

// PWM 周期常量（单位 ns），供 machine.PWMConfig 使用。
const (
	PERIOD_1KHZ  = 1_000_000 // 1 ms（调试可用）
	PERIOD_10KHZ = 100_000   // 100 µs
	PERIOD_20KHZ = 50_000    // 50 µs（TB6612 默认，超声频无啸叫）
)

// Normalize 将任意 int16 速度夹紧至 [-100, 100]。
func Normalize(speed int16) int16 {
	switch {
	case speed > 100:
		return 100
	case speed < -100:
		return -100
	default:
		return speed
	}
}

// Direction 按 TB6612 H 桥真值表将带符号速度拆为 (in1, in2, magnitude)：
//   - speed > 0: in1=true,  in2=false, mag=speed  （正转）
//   - speed < 0: in1=false, in2=true,  mag=-speed （反转）
//   - speed = 0: in1=false, in2=false, mag=0      （滑行）
func Direction(speed int16) (in1, in2 bool, magnitude int16) {
	s := Normalize(speed)
	switch {
	case s > 0:
		return true, false, s
	case s < 0:
		return false, true, -s
	default:
		return false, false, 0
	}
}

// Duty 将幅值百分比 [0, 100] 换算为定时器比较值（纯 uint32 运算，零溢出）。
func Duty(magnitude int16, top uint32) uint32 {
	if magnitude <= 0 || top == 0 {
		return 0
	}
	if magnitude > 100 {
		magnitude = 100
	}
	return uint32(magnitude) * top / 100
}

// Calib 是电机接线极性与静摩擦死区标定；极性问题只改此表，不改控制层符号。
type Calib struct {
	InvertLeft  bool  // 左轮前进方向与约定相反
	InvertRight bool  // 右轮前进方向与约定相反
	SwapLR      bool  // 左右电机接线对调
	Deadzone    int16 // |v| < Deadzone 归零，抑制低速爬行
}

// ApplyCalib 依次执行限幅、可选左右对调、单轮取反与死区归零。
func ApplyCalib(left, right int16, c Calib) (int16, int16) {
	left = Normalize(left)
	right = Normalize(right)
	if c.SwapLR {
		left, right = right, left
	}
	if c.InvertLeft {
		left = -left
	}
	if c.InvertRight {
		right = -right
	}
	return applyDeadzone(left, c.Deadzone), applyDeadzone(right, c.Deadzone)
}

func applyDeadzone(v, dz int16) int16 {
	v = Normalize(v)
	if dz > 0 && v > -dz && v < dz {
		return 0
	}
	return v
}
