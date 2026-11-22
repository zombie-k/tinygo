package pid

// ==========================================
// 2. PID 算法部分
// ==========================================

/*
PID 控制器原理详解 (Proportional-Integral-Derivative)

PID 是一种闭环控制算法，广泛用于工业控制（如温度、电机速度、无人机姿态）。
它的核心思想是通过不断计算“误差”（目标值 - 实际值），利用三个不同维度的修正项来调整输出，使系统快速且稳定地达到目标。

公式 (连续域): u(t) = Kp*e(t) + Ki*∫e(t)dt + Kd*de(t)/dt

三个核心组成部分：

1. 比例项 (P - Proportional): "着眼当前"
   - 公式: P_term = Kp * error
   - 含义: 现在的误差有多大？
   - 作用: 误差越大，修正力度越大。这是控制的主力。
   - 缺点: 单纯靠 P 控制通常无法完全消除误差（存在静差）。比如为了维持 50 的速度需要 50% 的油门，但当误差为 0 时，P项输出为 0，油门没了，速度就掉下来了，所以永远达不到目标。

2. 积分项 (I - Integral): "积累过去"
   - 公式: I_term = Ki * ∑error (代码中累加误差)
   - 含义: 过去一段时间的误差总和是多少？
   - 作用: 只要误差存在（哪怕很小），积分项就会随着时间不断累积变大，最终输出足够的力量来消除那个“静差”。它是用来兜底的。
   - 风险: 积分饱和 (Integral Windup)。如果电机卡住，误差一直很大，积分项会变成天文数字。当障碍消失时，电机可能会发疯一样猛冲（超调）。
   - 解决: 代码中使用了 maxInteg 进行积分限幅 (Anti-windup)。

3. 微分项 (D - Derivative): "预测未来"
   - 公式: D_term = Kd * (error - prevError)
   - 含义: 误差变化的有多快？
   - 作用: 如果误差正在快速减小（说明车子正在冲向目标），D项会得出一个负值，相当于提前“踩刹车”，防止冲过头导致震荡。
   - 效果: 增加系统的阻尼，抑制震荡，提高稳定性。

代码实现 (离散化):
由于单片机是离散采样的（例如每 20ms 一次），我们把积分变成累加，微分变成差分。
并且为了效率，我们全部使用整数运算（将系数放大 1000 倍存储，最后输出时再除以 1000）。


PID 控制器 (增量式实现)

增量式 PID 计算的是输出的【变化量】(Delta)，而不是最终输出值。
公式: Δu(k) = Kp * [e(k) - e(k-1)] + Ki * e(k) + Kd * [e(k) - 2e(k-1) + e(k-2)]

优势:
1. 没有积分累加过大的问题 (天然抗饱和)。
2. 误动作影响小。
3. 运算量小。

*/

type Controller struct {
	// PID系数（放大1000倍）
	Kp, Ki, Kd int32

	prevError     int32 // 上一次的误差
	prevPrevError int32
	integral      int32 // 积分,误差累计值
	maxIntegral   int32 // 积分限幅
}

func New(kp, ki, kd int32) *Controller {
	return &Controller{
		Kp: kp,
		Ki: ki,
		Kd: kd,
	}
}

// ComputeIncremental 计算输出的【增量】
// target: 目标值
// current: 当前值
// 返回值: PWM 的变化量 (需要除以 1000)
func (pid *Controller) ComputeIncremental(target, current int32) int32 {
	err := target - current

	outputInc := pid.Kp*(err-pid.prevError) + pid.Ki*err + pid.Kd*(err-2*pid.prevError+pid.prevPrevError)

	pid.prevPrevError = pid.prevError
	pid.prevError = err

	return outputInc
}

// Compute 计算 PID 输出
// target: 目标值 (Setpoint)
// current: 当前实际值 (Process Variable)
// 返回值: 修正量 (Output)，注意该值放大了 1000 倍
func (pid *Controller) Compute(target, current int32) int32 {
	// 1. 计算误差
	err := target - current

	// 2. 计算积分项 (Integral)
	pid.integral += err

	// [积分抗饱和]
	if pid.integral > pid.maxIntegral {
		pid.integral = pid.maxIntegral
	} else if pid.integral < -pid.maxIntegral {
		pid.integral = -pid.maxIntegral
	}

	// 3. 计算微分项 (Derivative)
	derivative := err - pid.prevError
	pid.prevError = err

	// 4. 计算总输出
	// 使用 int64 中间量：Ki 与积分都可能较大，int32 相乘会溢出；
	// 结果在返回前饱和到 int32 范围。
	output := int64(pid.Kp)*int64(err) +
		int64(pid.Ki)*int64(pid.integral) +
		int64(pid.Kd)*int64(derivative)
	const maxInt32 = int64(1<<31 - 1)
	const minInt32 = int64(-1 << 31)
	if output > maxInt32 {
		return int32(maxInt32)
	}
	if output < minInt32 {
		return int32(minInt32)
	}
	return int32(output)
}

// Reset 重置内部状态 (积分和历史误差)
func (pid *Controller) Reset() {
	pid.integral = 0
	pid.prevError = 0
	pid.prevPrevError = 0
}

// SetLimits 设置积分限幅
func (pid *Controller) SetMaxIntegral(max int32) {
	pid.maxIntegral = max
}
