// Package motor 驱动 TB6612FNG 双路 H 桥电机控制器。
//
// 本文件只包含可在主机上单测的纯逻辑：速度限幅、方向真值表与占空比换算。
// 硬件寄存器操作在 tb6612.go（//go:build tinygo），避免主机测试依赖 machine。
//
// 全局约定（先看这里）：
//
//	输入 speed ∈ [-100, 100]（百分比，正=前进，负=反转）
//	        │
//	        ├─ Normalize：夹到 [-100,100]，-1 是合法的 1% 反转
//	        │
//	        ├─ Direction：按 TB6612 真值表给出 (IN1, IN2, |speed|)
//	        │     speed > 0 : IN1=1 IN2=0  → 正转
//	        │     speed < 0 : IN1=0 IN2=1  → 反转
//	        │     speed = 0 : IN1=0 IN2=0  → 滑行（coast）
//	        │
//	        └─ Duty：duty = |speed| × top / 100，top 是当前 PWM 周期计数上限
//
// 刹车不是 SetSpeed(0) 的语义：TB6612 的短路刹车要求 IN1=IN2=1，由
// TB6612.Brake 显式执行；SetSpeed(0) 一律滑行。
package motor

// PWM 周期常量，单位纳秒，供 machine.PWMConfig 使用。tb6612 默认 20 kHz：
// 高于人耳可闻范围，电流纹波也比旧 L298N 的 100 Hz 小得多。
const (
	PERIOD_100HZ = 10_000_000 // 10 ms
	PERIOD_1KHZ  = 1_000_000  // 1 ms
	PERIOD_10KHZ = 100_000    // 100 µs
	PERIOD_20KHZ = 50_000     // 50 µs（默认）
)

// Normalize 把任意 int16 速度夹到 [-100,100]。
// 注意 -1 是合法的低速反转，不能当作“无效/停止”的哨兵值。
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

// Direction 按 TB6612 真值表把带符号速度拆成两路方向电平和幅值。
//
// 真值表：
//
//	speed > 0 : in1=true,  in2=false, magnitude=speed   （正转）
//	speed < 0 : in1=false, in2=true,  magnitude=-speed  （反转）
//	speed = 0 : in1=false, in2=false, magnitude=0       （滑行）
//
// 刹车（in1=in2=true）不在这里产生，必须由 Brake 显式请求。调用方只能用
// Normalize 之后的输入；本函数内部仍会再夹一次，防止直接调用时越界。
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

// Duty 把幅值百分比换算成定时器比较值：duty = magnitude × top / 100。
// magnitude 先夹到 0..100；top 为 0（PWM 尚未配置）时返回 0。使用 uint32
// 乘法，100×top 在 16 位 PWM 定时器上不会溢出。
func Duty(magnitude int16, top uint32) uint32 {
	if magnitude < 0 {
		magnitude = 0
	}
	if magnitude > 100 {
		magnitude = 100
	}
	if top == 0 {
		return 0
	}
	return uint32(magnitude) * top / 100
}

// Calib 是 TB6612 接线/机械极性标定。固件默认全 false/0；实车若左轮反转、
// 左右对调或低速爬行，只改这里，不必改控制层混控符号。
type Calib struct {
	InvertLeft  bool  // 左轮前进方向与约定相反
	InvertRight bool  // 右轮前进方向与约定相反
	SwapLR      bool  // 左右电机接线对调
	Deadzone    int16 // |v|<Deadzone 当作 0，抑制爬行
}

// ApplyCalib 先可选对调左右，再按轮取反，最后加死区并限幅。
func ApplyCalib(left, right int16, c Calib) (int16, int16) {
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
	if dz <= 0 {
		return Normalize(v)
	}
	if v > -dz && v < dz {
		return 0
	}
	return Normalize(v)
}
