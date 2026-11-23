package motor

/*
================================================================================
电机输出纯逻辑（与芯片无关，可主机测试）
================================================================================
输入 speed -100..100：
    speed > 0：Dir=+1, Magnitude=speed   （正转）
    speed < 0：Dir=-1, Magnitude=-speed  （反转）
    speed = 0：Dir= 0, Magnitude=0       （停止）
超出范围先夹紧到 ±100。
--------------------------------------------------------------------------------
PWM 占空比：
    duty = Magnitude × Top / 100
    Top = 定时器 ARR+1（machine.TIM.Top()）
    100% 对应 duty=Top（定时器比较值等于 Top 时输出常高）。
================================================================================
*/

// Output 是某一路电机的方向与幅值。
type Output struct {
	Dir       int8  // +1 正转，-1 反转，0 停止
	Magnitude int16 // 0..100 的绝对值
}

// Normalize 把带符号速度拆成方向与幅值，并夹紧到 ±100。
func Normalize(speed int16) Output {
	if speed > 100 {
		speed = 100
	}
	if speed < -100 {
		speed = -100
	}
	switch {
	case speed > 0:
		return Output{Dir: 1, Magnitude: speed}
	case speed < 0:
		return Output{Dir: -1, Magnitude: -speed}
	default:
		return Output{Dir: 0, Magnitude: 0}
	}
}

// Duty 把 0..100 的幅值换算为定时器比较值；top 为 PWM 周期上限。
func Duty(magnitude int16, top uint32) uint32 {
	if magnitude <= 0 || top == 0 {
		return 0
	}
	if magnitude > 100 {
		magnitude = 100
	}
	value := uint32(magnitude) * top / 100
	if value > top {
		value = top
	}
	return value
}
