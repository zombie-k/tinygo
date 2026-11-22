// Package car 提供与硬件无关的小车运动控制纯逻辑。
//
// 本包是纯逻辑包：
//   - 不导入 machine 包，不做任何 I/O，控制路径上不分配堆内存；
//   - 所有函数要么是纯函数，要么只读写自身结构体字段，给定相同输入
//     与相同内部状态，输出完全确定（deterministic）；
//   - 两个小车入口固件共用这里的混控、限幅、避障和速度环算法，
//     因此不需要真实硬件即可在宿主机上通过 go test 覆盖全部控制路径。
//
// 全包统一的坐标与量纲约定：
//   - 油门 throttle：-100..100，正为前进、负为后退、0 为停止；
//   - 转向 turn：-100..100，负为左转、正为右转；
//   - 角度：以 0.01 度（centi-degree）为单位，右转为正；
//   - 轮速：-100..100 的百分比，符号表示方向；
//   - 时间：状态机使用调用方提供的毫秒时钟，全部为整数运算。
package car

/*
================================================================================
运动学混控速查（先看这里）
================================================================================
坐标：throttle -100（后退）..+100（前进）；turn -100（左）..+100（右）。
--------------------------------------------------------------------------------
1) 差速/街机混控 ArcadeMix：
     left  = clamp(throttle + turn)
     right = clamp(throttle - turn)
   例：throttle=50, turn=20 → left=70, right=30（右转，左轮更快）。

2) 阿克曼混控 AckermannMix（外侧轮保持，内侧轮按 |turn| 降速）：
     turn > 0：left = throttle,           right = throttle×(100-turn)/100
     turn < 0：left = throttle×(100+turn)/100, right = throttle
     例：throttle=100, turn=50 → left=100, right=50。

3) 轮速反解 WheelToArcade：
     throttle = clamp((left+right)/2)
     turn     = clamp((left-right)/2)

4) 舵机脉宽：
     转向 -100..100 → MinPulseNs..MaxPulseNs
     角度   0..180  → MinPulseNs..MaxPulseNs
     PCA9685 tick = pulse_us × TickResolution / PeriodUs
     反向安装可交换 Min/Max；PulseToTick 会先归一化 lo/hi 再夹紧。
================================================================================
*/

// ===========================================================================
// 基础限幅与速度归一化
// ===========================================================================

// ServoConfig 描述一路舵机的脉宽范围与 PCA9685 周期。
// MinPulseNs/MaxPulseNs 是两个端点对应的脉宽（纳秒）；反向安装时
// 可把两者对调，此时数值上 Min > Max。PeriodUs 是 PWM 周期（微秒，
// 常见为 20000 即 20ms），TickResolution 是 PCA9685 的计数值
// （12 位对应 4096）。
type ServoConfig struct {
	MinPulseNs     int
	MaxPulseNs     int
	PeriodUs       int
	TickResolution uint32
}

// Clamp100 将任意整数限制在 -100..100，超出范围时饱和到边界。
//
// 输入用 int32、输出用 int16：混控中间量（如油门+转向）可能短暂超出
// [-100,100]，先用较宽的 int32 承载再统一夹紧，既避免中间加法溢出，
// 又让下游电机/舵机接口拿到固定范围的 int16。
func Clamp100(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}

// NormalizeMotorSpeed 把 -100..100 的带符号速度拆成方向和幅值。
//
// 先夹紧到 [-100,100]，再按符号拆分：
//   - dir=1 前进，dir=-1 后退，dir=0 停止；
//   - magnitude 为 0..100 的绝对值，可直接作为 PWM 占空比。
//
// 注意：这里绝不能把 -1 当作“停止”哨兵值。速度是有符号量，-1 表示
// “以 1% 的占空比后退”；若与停止混用，电机指令就无法区分微速后退和
// 停车。把方向和幅值分开后，幅值始终非负，停止由 dir=0/mag=0 明确
// 表达，H 桥的方向引脚和 PWM 引脚也能各取所需。
func NormalizeMotorSpeed(speed int16) (dir int8, magnitude int16) {
	if speed > 100 {
		speed = 100
	}
	if speed < -100 {
		speed = -100
	}
	switch {
	case speed > 0:
		return 1, speed
	case speed < 0:
		return -1, -speed
	default:
		return 0, 0
	}
}

// ===========================================================================
// 混控（油门 + 转向 -> 左右轮）
// ===========================================================================

// ArcadeMix 差速混控（坦克/差速底盘）：左轮 = 油门 + 转向，
// 右轮 = 油门 - 转向，两轮分别 Clamp100 饱和。
//
// 原理：转向量可看作两轮的速度差。turn>0（右转）时左轮加速、右轮
// 减速，车体绕弯向右；turn<0（左转）时相反；turn=0 时两轮等速直行。
// 差速混控原地转向容易（油门为 0 时两轮反向），代价是转弯时外侧轮
// 被提速、内侧轮被降速，整车的合速度会随转向量变化。
//
// 饱和是逐轮进行的：例如 throttle=100、turn=100 时右轮为 0，
// 车仍能沿最大弧线右转，而不会让右轮越过 -100..100 的范围。
func ArcadeMix(throttle, turn int16) (left, right int16) {
	return Clamp100(int32(throttle) + int32(turn)),
		Clamp100(int32(throttle) - int32(turn))
}

// AckermannMix 阿克曼混控：前轮由舵机打角，后轮只对内侧轮降速、
// 外侧轮保持油门，避免像差速混控那样给外侧轮“加速”。
//
// 公式（t 为夹紧后的油门，s 为夹紧后的转向量）：
//   - s>0（右转）：左轮 = t，右轮 = t*(100-s)/100；
//   - s<0（左转）：左轮 = t*(100+s)/100，右轮 = t；
//   - s=0：两轮都等于 t。
//
// 为什么内侧轮要降速：车辆转弯时内侧轮走过的圆弧半径比外侧轮小
// （半径差约为轮距），若两轮同速，轮胎只能靠打滑“抹平”这个路程差。
// 按 (100-|s|)/100 缩放内侧轮速度，使其线速度与转向几何近似匹配，
// 减少轮胎侧滑和转向阻力。s=±100 时内侧轮降为 0，外侧轮仍保持
// 原油门；因为缩放直接乘在带符号的 t 上，倒车转向与前进转向保持
// 镜像一致，且外侧轮始终不会超过给定油门。
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := Clamp100(int32(throttle))
	s := Clamp100(int32(turn))
	switch {
	case s > 0:
		return t, int16(int32(t) * int32(100-s) / 100)
	case s < 0:
		return int16(int32(t) * int32(100+s) / 100), t
	default:
		return t, t
	}
}

// WheelToArcade 把左右轮速度反解为油门/转向，便于 Link 模式使用。
//
// 反解来自 ArcadeMix 的正向定义（未饱和时）：
//
//	left  = throttle + turn
//	right = throttle - turn
//
// 两式相加得 left+right = 2*throttle，所以 throttle=(left+right)/2；
// 两式相减得 left-right = 2*turn，所以 turn=(left-right)/2。
// 先对输入逐轮 Clamp100，再对结果二次夹紧。注意：若正向混控时发生过
// 饱和，反解只能得到近似值，无法还原当时被削掉的转向分量。
// 整除向零取整，残余的 1 个单位误差在控制周期内可忽略。
func WheelToArcade(left, right int16) (throttle, turn int16) {
	l := int32(Clamp100(int32(left)))
	r := int32(Clamp100(int32(right)))
	return Clamp100((l + r) / 2), Clamp100((l - r) / 2)
}

// ===========================================================================
// 舵机脉宽映射与 PCA9685 tick 换算
// ===========================================================================

// ServoTurnPulse 把 -100..100 的转向量线性映射为舵机脉宽（纳秒）。
//
// 公式：pulse = Min + (Max-Min)*(turn+100)/200。
// turn+100 把双极性的 [-100,100] 平移到 [0,200]，再按比例插值：
// turn=-100 得到 Min，turn=0 得到中点，turn=+100 得到 Max。
// 中间量用 int64：Min/Max 以纳秒计可达数百万，乘以 200 后用 int64
// 可对任意合理配置免疫溢出。
// 若舵机反向安装，只需把 ServoConfig 的 Min/Max 对调，公式本身
// 会自动产生递减映射（Max-Min 为负），无需额外分支。
func ServoTurnPulse(turn int16, cfg ServoConfig) int {
	t := int64(Clamp100(int32(turn)))
	return int(int64(cfg.MinPulseNs) +
		int64(cfg.MaxPulseNs-cfg.MinPulseNs)*(t+100)/200)
}

// ServoAnglePulse 把 0..180 的角度线性映射为舵机脉宽（纳秒）。
//
// 公式：pulse = Min + (Max-Min)*angle/180。angle 先夹紧到 [0,180]：
// angle=0 对应 Min，angle=90 对应中点，angle=180 对应 Max。
// 与 ServoTurnPulse 一样，Min/Max 对调即可实现反向安装。
func ServoAnglePulse(angle int, cfg ServoConfig) int {
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	return int(int64(cfg.MinPulseNs) +
		int64(cfg.MaxPulseNs-cfg.MinPulseNs)*int64(angle)/180)
}

// PulseToTick 把纳秒脉宽换算为 PCA9685 的 12 位比较值（tick）。
//
// PCA9685 以 PeriodUs 为一个 PWM 周期，把周期均分为 TickResolution
// 份，因此先换算成微秒（整除会丢掉亚微秒部分）再按比例取整：
//
//	tick = (pulseNs/1000) * TickResolution / PeriodUs
//
// 例如 PeriodUs=20000（20ms）、TickResolution=4096 时，
// 1500us 对应 1500*4096/20000 = 307.2，整除后为 307。
//
// 反向安装时 ServoConfig 的 Min/Max 会对调（数值上 Min > Max）。
// 这里先取数值上下界 lo/hi 归一化，再把脉宽夹紧到 [lo,hi]，
// 保证两个端点各自映射到正确的 tick，而不是都被夹到同一端。
// 最后把 tick 限制在 TickResolution-1 以内，防止 12 位寄存器回绕。
// TickResolution 或 PeriodUs 非正说明配置无效，直接返回 0。
func PulseToTick(pulseNs int, cfg ServoConfig) uint32 {
	if cfg.TickResolution == 0 || cfg.PeriodUs <= 0 {
		return 0
	}
	lo, hi := cfg.MinPulseNs, cfg.MaxPulseNs
	if lo > hi {
		lo, hi = hi, lo
	}
	if pulseNs < lo {
		pulseNs = lo
	}
	if pulseNs > hi {
		pulseNs = hi
	}
	tick := uint32(pulseNs/1000) * cfg.TickResolution / uint32(cfg.PeriodUs)
	if tick >= cfg.TickResolution {
		tick = cfg.TickResolution - 1
	}
	return tick
}
