// Package motor 驱动 L298N 双 H 桥直流电机模块，提供单路/双路速度控制与差速转向
// （Arcade Drive / 街机模式）。
//
// 硬件结构：
//   - L298N 内部集成两个独立的 H 桥，分别接左、右电机；
//   - 每个 H 桥有两路方向输入（左：IN1/IN2，右：IN3/IN4）和一路使能端
//     （左：ENA，右：ENB）。使能端接单片机定时器 PWM 输出，占空比决定平均电压，
//     从而决定转速；方向输入决定电流方向，从而决定正转/反转。
//
// 方向真值表（以左电机 IN1/IN2 为例，右电机 IN3/IN4 完全相同）：
//
//	IN1 IN2 ENA(PWM)      电机状态
//	 1   0   占空比 d>0     正转，平均电压 ≈ d × 电源电压
//	 0   1   占空比 d>0     反转，平均电压 ≈ d × 电源电压
//	 0   0   ENA=1（100%）  刹车：两下管导通，输出低，电机绕组短路
//	 1   1   ENA=1（100%）  刹车：两上管导通，输出高，电机绕组短路
//	 x   x   ENA=0（0%）    停止/滑行：H 桥禁用，绕组与电源/地断开
//
// 也就是说，“刹车”需要方向输入相同且 ENA 保持高；“滑行”靠关断 ENA。
// 本驱动对 speed==0 采用“停止/滑行”（两路输入均拉低、占空比 0），不主动使用
// 1/1 或 0/0+100% 的刹车组合。
//
// 速度接口约定：有符号速度 -100..100，符号表示方向，绝对值表示 PWM 占空比百分比。
// 不存在单独的 -1 哨兵值：0 就是停止，-1 就是“以 1% 占空比反转”。
package motor

import (
	"machine"

	"github.com/zombie-k/tinygo/pkg/car"
)

// PWM 周期，单位纳秒（TinyGo 的 machine.PWMConfig.Period）。对应频率：
//   - 100Hz  -> 10ms  周期
//   - 1kHz   -> 1ms   周期
//   - 10kHz  -> 100µs 周期
//   - 20kHz  -> 50µs  周期
//
// 直流电机常用 1kHz~20kHz：频率过低低速有抖动和可闻噪声，频率过高会增加
// L298N 的开关损耗；20kHz 以上超出人耳听阈，运行更安静。
const (
	Period100Hz = 10000000 // 100Hz
	Period1kHz  = 1000000  // 1000Hz
	Period10kHz = 100000   // 10kHz
	Period20kHz = 50000    // 20kHz
)

// L298N 表示一块 L298N 双 H 桥电机驱动板。
type L298N struct {
	in1, in2 machine.Pin // left motor 方向输入 IN1/IN2
	in3, in4 machine.Pin // right motor 方向输入 IN3/IN4

	pwm machine.TIM
	chA uint8 // left pwm：ENA 在定时器中的通道号
	chB uint8 // right pwm：ENB 在定时器中的通道号
}

// NewL298N 初始化驱动器
// pwmDevice: 例如 machine.TIM2
// enA, enB: PWM 引脚 (必须属于 pwmDevice)
// in1-4: 方向引脚
//
// 初始化顺序：先把方向引脚和使能引脚全部拉低（电机处于停止状态，避免上电瞬间
// 乱转），再配置定时器 PWM，最后查表得到 ENA/ENB 对应的定时器通道。
// 注意：Channel() 在引脚不属于该定时器时会返回 0 通道，PWM 将无效，因此硬件
// 接线必须与所选定时器匹配（如 TIM2 的 PA0->CH1、PA1->CH2）。
func NewL298N(pwmDevice machine.TIM, enA, enB, in1, in2, in3, in4 machine.Pin) *L298N {
	// 1. 配置方向引脚
	in1.Configure(machine.PinConfig{Mode: machine.PinOutput})
	in2.Configure(machine.PinConfig{Mode: machine.PinOutput})
	in3.Configure(machine.PinConfig{Mode: machine.PinOutput})
	in4.Configure(machine.PinConfig{Mode: machine.PinOutput})
	in1.Low()
	in2.Low()
	in3.Low()
	in4.Low()
	enA.Low()
	enB.Low()

	// 2. 配置 PWM
	// 设置 PWM 引脚
	enA.Configure(machine.PinConfig{Mode: machine.PinOutput})
	enB.Configure(machine.PinConfig{Mode: machine.PinOutput})

	// 配置定时器
	// 这里实际使用 100Hz (10ms 周期)。直流电机常见 PWM 频率为 1~20kHz：
	// 频率太低（如 100Hz）低速时会有可闻噪声和抖动，但兼容性好、便于调试；
	// 若需要安静运行，可改用 Period20kHz（超出人耳听阈）。
	// 不同的 TinyGo 版本/板子，Configure 方法可能略有不同，这里使用标准写法
	pwmDevice.Configure(machine.PWMConfig{Period: Period100Hz})

	// 获取通道
	// 这里假设 enA 对应 Channel 1, enB 对应 Channel 2
	// 具体的通道映射取决于 STM32 的硬件连接
	// 对于 TIM2: PA0 -> CH1, PA1 -> CH2
	chA, _ := pwmDevice.Channel(enA)
	chB, _ := pwmDevice.Channel(enB)

	return &L298N{
		in1: in1,
		in2: in2,
		in3: in3,
		in4: in4,
		pwm: pwmDevice,
		chA: chA,
		chB: chB,
	}
}

// SetArcadeDrive 差速控制混合算法 (Arcade Drive / 街机模式)
// throttle (油门): -100(后退) ~ 100(前进)
// turn (转向):     -100(左旋) ~ 100(右旋)
// 混合算法
// 左轮 = 油门 + 转向
// 右轮 = 油门 - 转向
//
// 原理：差速转向靠左右轮的速度差产生车体旋转。turn>0（右转）时左轮加速、
// 右轮减速，车体绕两轮中点向右偏转；turn<0（左转）时相反。throttle=0 且
// turn≠0 即为原地旋转（左右轮等速反向）。
// 混合结果可能超出 ±100（例如 100+50=150），由 NormalizeMotorSpeed 统一夹紧，
// 因此边前进边转向时直行分量会被自动削弱，属正常的开环混控行为。
func (m *L298N) SetArcadeDrive(throttle, turn int16) {
	left := throttle + turn
	right := throttle - turn
	m.SetSpeedLeft(left)
	m.SetSpeedRight(right)
}

// SetSpeed 设置双电机速度
// speed: -100 (全速后退) 到 100 (全速前进)，0 为停止
// left 对应 IN1/IN2 + ENA，right 对应 IN3/IN4 + ENB。
func (m *L298N) SetSpeed(left, right int16) {
	m.SetSingleMotor(left, m.in1, m.in2, m.chA)
	m.SetSingleMotor(right, m.in3, m.in4, m.chB)
}

// SetSpeedLeft 只设置左电机速度（-100..100），右电机保持当前状态。
func (m *L298N) SetSpeedLeft(left int16) {
	m.SetSingleMotor(left, m.in1, m.in2, m.chA)
}

// SetSpeedRight 只设置右电机速度（-100..100），左电机保持当前状态。
func (m *L298N) SetSpeedRight(right int16) {
	m.SetSingleMotor(right, m.in3, m.in4, m.chB)
}

// Stop 双电机停止（滑行）。
// 注意这不是“刹车”：SetSingleMotor(0) 会把两路方向输入都拉低、占空比设为 0，
// 使能端等效为低，H 桥关断，电机绕组与电源/地断开，仅靠摩擦自然减速。
// 若需快速制动，应令 IN1=IN2（同为高或同为低）且保持 ENA 为高，使 H 桥上下管
// 把电机绕组短路，产生制动转矩。
func (m *L298N) Stop() {
	m.SetSpeed(0, 0)
}

// SetSingleMotor 控制一路 H 桥：先按速度符号设置方向引脚，再按速度绝对值输出 PWM。
//
// 方向与输出对应关系（p1=INx，p2=INy）：
//
//	p1 p2  speed 符号  PWM 占空比  电机状态
//	 1  0      >0       mag%       正转
//	 0  1      <0       mag%       反转
//	 0  0       0       0%         停止/滑行（ENA 等效为低）
//	 1  1       -       本函数不输出  刹车（需 ENA 保持高）
//
// 注意：若方向输入同为低（或同为高）但 ENA 仍为高，L298N 会进入 fast stop
// 刹车状态；本函数在 speed==0 时同时把占空比设为 0，因此实际是滑行而非刹车。
//
// 参数归一化：car.NormalizeMotorSpeed 先把 speed 夹紧到 -100..100，再拆成
// dir（1 前进 / -1 后退 / 0 停止）与 mag（0..100 的绝对值），所以传入超范围值
// 不会溢出或反向。
//
// 占空比公式：val = mag * top / 100。
//   - top 是定时器一个 PWM 周期的计数上限（由 PWMConfig.Period 换算而来），
//     Set(ch, top) 表示整周期高电平，即 100% 占空比；
//   - mag=0 时 val=0，输出恒低，配合方向引脚 0/0 即停止；
//   - 100% 占空比是合法的：L298N 的 ENA/ENB 是纯逻辑使能输入，内部不含需要
//     自举电容的高边驱动，允许长时间保持高电平；此时电机两端接近电源电压，
//     获得最大转速，PWM 只在调速时起作用。
//   - 整数百分比占空比使低速档位以 1% 为步进，小占空比时实际转速受电机死区
//     和电池电压影响，属于开环控制的正常现象。
func (m *L298N) SetSingleMotor(speed int16, p1, p2 machine.Pin, ch uint8) {
	dir, mag := car.NormalizeMotorSpeed(speed)
	switch dir {
	case 1:
		p1.High()
		p2.Low()
	case -1:
		p1.Low()
		p2.High()
	default:
		p1.Low()
		p2.Low()
	}

	top := m.pwm.Top()
	val := uint32(mag) * top / 100
	m.pwm.Set(ch, val)
}
