package motor

import (
	"machine"
)

const (
	PERIOD_100HZ = 10000000 // 100Hz
	PERIOD1K_HZ  = 1000000  // 1000Hz
	PERIOD10K_HZ = 100000   // 10kHz
	PERIOD20K_HZ = 50000    // 20kHz
)

type L298N struct {
	in1, in2 machine.Pin // left motor
	in3, in4 machine.Pin // right motor

	pwm machine.TIM
	chA uint8 // left pwm
	chB uint8 // right pwm
}

// NewL298N 初始化驱动器
// pwmDevice: 例如 machine.TIM2
// enA, enB: PWM 引脚 (必须属于 pwmDevice)
// in1-4: 方向引脚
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
	// 频率设为 1000Hz (1ms 周期)，对直流电机比较合适
	// 不同的 TinyGo 版本/板子，Configure 方法可能略有不同，这里使用标准写法
	pwmDevice.Configure(machine.PWMConfig{Period: PERIOD_100HZ})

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
func (m *L298N) SetArcadeDrive(throttle, turn int16) {
	left := throttle + turn
	right := throttle - turn
	m.SetSpeedLeft(left)
	m.SetSpeedRight(right)
}

// SetSpeed 设置双电机速度
// speed: -100 (全速后退) 到 100 (全速前进)，0 为停止
func (m *L298N) SetSpeed(left, right int16) {
	m.SetSingleMotor(left, m.in1, m.in2, m.chA)
	m.SetSingleMotor(right, m.in3, m.in4, m.chB)
}

func (m *L298N) SetSpeedLeft(left int16) {
	m.SetSingleMotor(left, m.in1, m.in2, m.chA)
}

func (m *L298N) SetSpeedRight(right int16) {
	m.SetSingleMotor(right, m.in3, m.in4, m.chB)
}

func (m *L298N) Stop() {
	m.SetSpeed(0, 0)
}

func (m *L298N) SetSingleMotor(speed int16, p1, p2 machine.Pin, ch uint8) {
	if 0xFFFF == uint16(speed) {
		return
	}
	//if speed > 100 || speed < -100 {
	//	return
	//}
	if speed > 100 {
		speed = 99
	}
	if speed < -100 {
		speed = -99
	}

	if speed > 0 {
		// 前进
		p1.High()
		p2.Low()
	} else if speed < 0 {
		// 后退
		p1.Low()
		p2.High()
		speed = -speed
	} else {
		// Stop
		p1.Low()
		p2.Low()
	}

	// 控制 PWM 占空比
	// Top() 返回计数器的最大值
	top := m.pwm.Top()
	val := (uint32(speed) * top) / 100

	m.pwm.Set(ch, val)
}
