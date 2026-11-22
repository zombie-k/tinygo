// Package pid 提供定点整数实现的 PID 控制器，支持位置式（Compute）与
// 增量式（ComputeIncremental）两种形式，适用于 MCU 上的电机速度/方向闭环。
//
// # 连续与离散形式
//
// 连续域理想 PID：
//
//	u(t) = Kp*e(t) + Ki*∫e(t)dt + Kd*de(t)/dt
//
// 单片机按固定周期采样，因此把积分离散为累加、微分离散为差分
// （采样周期 T 已吸收进 Ki、Kd 的标定值）：
//
//	积分 -> sumE += e
//	微分 -> de = e - e_prev
//
// 位置式输出（绝对控制量）：
//
//	u = Kp*e + Ki*sumE + Kd*(e - e_prev)
//
// 对相邻两次位置式输出作差，积分项只剩当前误差，即得增量式：
//
//	Δu = Kp*(e - e1) + Ki*e + Kd*(e - 2*e1 + e2)
//
// 其中 e 为本次误差，e1 为上次误差，e2 为上上次误差。
//
// # 定点缩放与防溢出
//
// 系数 Kp/Ki/Kd 以 1000 倍定点存储（例如 Kp=0.5 存 500），输出同样放大
// 1000 倍，使用方最后除以 1000 得到实际控制量。乘法与累加使用 int64
// 中间量，最后饱和到 int32 范围：Ki 与积分累加值都可能很大，直接用
// int32 相乘会回绕成相反符号，造成执行器反向猛冲。
//
// # 积分抗饱和
//
// 位置式的积分项被 maxIntegral 双向限幅（anti-windup）：执行器卡死或
// 长时间无法消除误差时，积分不会无限累积，避免恢复瞬间产生巨大超调。
//
// # 两种形式的取舍
//
// Compute 输出绝对控制量，积分显式累加、便于限幅；ComputeIncremental
// 只输出增量，天然没有积分饱和问题、误动作影响小、运算量小，但需要
// 执行器侧自行累加增量。
package pid

/*
================================================================================
PID 速查（先看这里）
================================================================================
        target ──>(-)──> e ──> ┌─────────┐
                    ^         │ P: Kp*e │
                    │         │ I: Ki*Σe│──> u ──> 执行器 ──> 传感器
                    │         │ D: Kd*de│                    │
                    └─────────┴─────────┘ <──────────────────┘
--------------------------------------------------------------------------------
符号：e=本次误差，e1=上次误差，e2=上上次误差；系数已放大 1000 倍。
位置式：u   = Kp*e + Ki*Σe + Kd*(e-e1)          （绝对控制量）
增量式：Δu  = Kp*(e-e1) + Ki*e + Kd*(e-2e1+e2)  （只输出变化量）
实际量：u_real = u / 1000（或 Δu_real = Δu / 1000）
--------------------------------------------------------------------------------
P 管“现在”，I 管“过去累计”，D 管“变化趋势”。
I 项用 maxIntegral 双向限幅，防止执行器卡死时积分饱和（windup）。
int64 中间量 + int32 饱和：避免大 Ki/大积分回绕成反号导致执行器猛冲。
================================================================================
*/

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

// Controller 保存 PID 参数和两份历史误差，必须长期持有以保持状态连续。
// 同一个 Controller 不可被多个 goroutine 并发调用。
type Controller struct {
	// PID系数（放大1000倍）
	Kp, Ki, Kd int32

	prevError     int32 // 上一次的误差 e1，位置式微分和增量式都要用
	prevPrevError int32 // 上上次的误差 e2，仅增量式的二阶微分项使用
	integral      int32 // 积分,误差累计值 ∑e（位置式）
	maxIntegral   int32 // 积分限幅（双向），0 会在首次 Compute 时把积分钳到 0
}

// New 创建 PID 控制器。系数须为放大 1000 倍的定点值，
// 例如 Kp=1.2 传 1200；历史误差与积分从 0 开始。
func New(kp, ki, kd int32) *Controller {
	return &Controller{
		Kp: kp,
		Ki: ki,
		Kd: kd,
	}
}

// ComputeIncremental 计算输出的【增量】Δu，即本次相对上次输出应增加多少。
// target: 目标值
// current: 当前值
// 返回值: PWM 的变化量 (需要除以 1000)
//
// 公式：Δu = Kp*(e-e1) + Ki*e + Kd*(e-2*e1+e2)。
// 由于只输出变化量，积分项不会累加存储，天然不会积分饱和；
// 执行器侧需自行执行 u += Δu/1000 并做自身限幅。
func (pid *Controller) ComputeIncremental(target, current int32) int32 {
	err := target - current

	// 比例项看误差变化，积分项只看当前误差，微分项是误差的二阶差分。
	outputInc := pid.Kp*(err-pid.prevError) + pid.Ki*err + pid.Kd*(err-2*pid.prevError+pid.prevPrevError)

	// 历史误差整体后移，供下一次计算使用。
	pid.prevPrevError = pid.prevError
	pid.prevError = err

	return outputInc
}

// Compute 计算位置式 PID 输出（绝对控制量）
// target: 目标值 (Setpoint)
// current: 当前实际值 (Process Variable)
// 返回值: 修正量 (Output)，注意该值放大了 1000 倍
//
// 公式：u = Kp*e + Ki*∑e + Kd*(e-e1)，
// 每次调用都会更新积分累加值和历史误差，因此必须按固定周期调用。
func (pid *Controller) Compute(target, current int32) int32 {
	// 1. 计算误差
	err := target - current

	// 2. 计算积分项 (Integral)
	pid.integral += err

	// [积分抗饱和]
	// 双向钳位：正反两个方向都不允许积分超过 maxIntegral，
	// 防止执行器饱和期间误差持续累积，恢复时产生大幅超调。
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
// 在切换目标、重新使能闭环或故障恢复时调用，避免旧积分/旧误差
// 导致输出突跳。
func (pid *Controller) Reset() {
	pid.integral = 0
	pid.prevError = 0
	pid.prevPrevError = 0
}

// SetLimits 设置积分限幅
// max 为积分累加值 ∑e 的正负边界（不是输出边界）；
// 应根据输出量程与 Ki 的量级选取，过小会削弱消除静差的能力。
func (pid *Controller) SetMaxIntegral(max int32) {
	pid.maxIntegral = max
}
