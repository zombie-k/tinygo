// Package motor 驱动 L298N 风格的双路 H 桥电机控制器。
//
// 硬件接口：EN A/EN B 接同一个定时器的两个 PWM 通道，IN1/IN2、IN3/IN4 为
// 推挽方向脚；构造时四路方向脚先拉低并把 PWM 定为 100 Hz。
// 单位：速度是百分比 -100..100，负数表示反转，0 表示两方向脚低电平（滑行，
// 不是刹车）。边界：超出范围会夹到 ±100；-1 是合法的低速反转，不是哨兵值。
// 安全：PWM 配置或通道查询失败会在构造时 panic（接错引脚不能静默驱动错误
// 通道）；调用方仍须保证该定时器与六个引脚未被其他外设占用。PWM 的 top 值
// 在构造时缓存，运行期不再查询。
package motor

import "machine"

// Period100Hz、Period1kHz、Period10kHz、Period20kHz 是 PWM 周期常量，
// 单位纳秒，供 machine.PWMConfig 使用。在 72 MHz 定时器时钟下依次为
// 720000、72000、7200、3600 个计数。
const (
	Period100Hz = 10000000 // 10 ms
	Period1kHz  = 1000000  // 1 ms
	Period10kHz = 100000   // 100 µs
	Period20kHz = 50000    // 50 µs
)

// L298N 用一路 PWM 定时器和四个方向脚驱动两个直流电机。
// 速度单位为百分比 [-100, 100]；负值反转。目前构造固定使用 100 Hz 周期，
// 其他 Period 常量供调用方自行配置时参考。
type L298N struct {
	in1, in2 machine.Pin // 左电机方向脚
	in3, in4 machine.Pin // 右电机方向脚

	pwm      machine.TIM
	chA, chB uint8 // 左、右 EN 脚对应的 PWM 通道号
	top      uint32
}

// NewL298N 配置方向脚和 PWM 定时器，并把所有输出置为低电平（电机滑行）。
// enA、enB 必须是 pwmDevice 支持 PWM 的引脚；四个方向脚为普通推挽输出。
// PWM 配置或通道查询失败会 panic：引脚接错/不属于该定时器时继续运行只会
// 静默驱动错误通道，启动期直接失败更容易定位。
func NewL298N(pwmDevice machine.TIM, enA, enB, in1, in2, in3, in4 machine.Pin) *L298N {
	for _, p := range [...]machine.Pin{in1, in2, in3, in4, enA, enB} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}

	if err := pwmDevice.Configure(machine.PWMConfig{Period: Period100Hz}); err != nil {
		panic("motor: PWM configure failed for EN pins " + pinName(enA) + "/" + pinName(enB) + ": " + err.Error())
	}
	// 通道号必须来自 enA/enB 本身：失败时 Channel 返回 0，若忽略错误就会
	// 用通道 0 驱动一个无关引脚。
	chA, err := pwmDevice.Channel(enA)
	if err != nil {
		panic("motor: EN A pin " + pinName(enA) + " has no PWM channel: " + err.Error())
	}
	chB, err := pwmDevice.Channel(enB)
	if err != nil {
		panic("motor: EN B pin " + pinName(enB) + " has no PWM channel: " + err.Error())
	}

	return &L298N{
		in1: in1,
		in2: in2,
		in3: in3,
		in4: in4,
		pwm: pwmDevice,
		chA: chA,
		chB: chB,
		// Top() 只在这里读一次：它是当前周期的计数上限，用于把百分比换算
		// 成比较值，运行期不会再改变。
		top: pwmDevice.Top(),
	}
}

// pinName 把 STM32 的 machine.Pin 编码（端口序号*16 + 引脚号）格式化成
// PA8/PB12 这类短名，仅用于启动期 panic 信息；避免为一句报错引入 fmt。
func pinName(p machine.Pin) string {
	port := byte('A' + int(p)/16)
	n := int(p) % 16
	if n < 10 {
		return string([]byte{'P', port, byte('0' + n)})
	}
	return string([]byte{'P', port, '1', byte('0' + n - 10)})
}

// SetSpeed 同时设置左右轮速度，单位百分比；超出 [-100, 100] 的值会被夹取。
func (m *L298N) SetSpeed(left, right int16) {
	m.set(m.in1, m.in2, m.chA, left)
	m.set(m.in3, m.in4, m.chB, right)
}

// SetSpeedLeft 只设置左轮速度，单位百分比，越界夹取。
func (m *L298N) SetSpeedLeft(left int16) {
	m.set(m.in1, m.in2, m.chA, left)
}

// SetSpeedRight 只设置右轮速度，单位百分比，越界夹取。
func (m *L298N) SetSpeedRight(right int16) {
	m.set(m.in3, m.in4, m.chB, right)
}

// Stop 让两个电机滑行：方向脚全低、占空比为 0。L298N 的刹车需要两方向脚
// 同时为高，这里刻意不这么做，避免停车瞬间的电流冲击。
func (m *L298N) Stop() {
	m.SetSpeed(0, 0)
}

// set 驱动单个电机。speed 先夹到 [-100, 100]，然后按符号设置方向：
//
//	speed > 0: p1=高, p2=低, 占空比 = speed
//	speed < 0: p1=低, p2=高, 占空比 = -speed
//	speed = 0: p1=p2=低, 占空比 = 0（滑行）
//
// -1 是合法的低速反转，不是哨兵；旧驱动把 0xFFFF 当哨兵是错误做法。
func (m *L298N) set(p1, p2 machine.Pin, ch uint8, speed int16) {
	if speed > 100 {
		speed = 100
	} else if speed < -100 {
		speed = -100
	}

	var mag int16
	switch {
	case speed > 0:
		p1.High()
		p2.Low()
		mag = speed
	case speed < 0:
		p1.Low()
		p2.High()
		mag = -speed
	default:
		p1.Low()
		p2.Low()
	}

	// duty = |speed| * Top / 100；mag ≤ 100，uint32 乘法不会溢出。
	m.pwm.Set(ch, uint32(mag)*m.top/100)
}
