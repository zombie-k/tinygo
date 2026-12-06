//go:build tinygo

package motor

import "machine"

// TB6612 用一路 PWM 定时器的两个通道和四个方向脚驱动两个直流电机。
//
// 引脚/电平：
//
//	PWMA/PWMB  左/右电机 PWM，必须属于同一个 machine.TIM（板上是 TIM4）
//	AIN1/AIN2  左电机方向；BIN1/BIN2 右电机方向
//	STBY       高电平使能；HasSTBY=false 表示模块 STBY 已在硬件上拉高
//
// 速度单位是百分比 [-100,100]，负值反转。PWM 默认 20 kHz（PeriodNs=0 时取
// PERIOD_20KHZ）。本板 PWM 用 TIM4：必须先打 TinyGo 节拍补丁（TIM4→TIM1），
// 否则 Configure 会覆盖系统节拍，time.Sleep 偏短甚至像卡死。
// 安全边界：PWM 配置或通道查询失败会在构造时 panic，因为引脚接错时继续
// 运行只会静默驱动错误通道；调用方仍须保证该定时器与六个引脚未被占用。
type TB6612 struct {
	ain1, ain2 machine.Pin // 左电机方向
	bin1, bin2 machine.Pin // 右电机方向

	pwm      *machine.TIM
	chA, chB uint8  // 左、右 PWM 通道号
	top      uint32 // 构造时缓存的周期计数上限
	calib    Calib
}

// Config 是 TB6612 的板级连接。PeriodNs 单位纳秒，0 表示默认 20 kHz。
// HasSTBY=false 时 STBY 引脚不会被配置或驱动，适用于 STBY 焊死接 3.3V 的
// 模块；若模块把 STBY 引出到 GPIO，必须置 true，否则电机不会转。
type Config struct {
	PWM      *machine.TIM
	PWMA     machine.Pin
	PWMB     machine.Pin
	AIN1     machine.Pin
	AIN2     machine.Pin
	BIN1     machine.Pin
	BIN2     machine.Pin
	STBY     machine.Pin
	HasSTBY  bool
	PeriodNs uint64
	Calib    Calib // 接线极性；见 docs/motor-calibration.md
}

// NewTB6612 配置方向脚、STBY 与 PWM 定时器，并立即滑行停车。
// PWMA/PWMB 必须属于 cfg.PWM 支持 PWM 的引脚；配置或通道查询失败会 panic。
func NewTB6612(cfg Config) *TB6612 {
	// 方向脚先拉低：上电到第一次 SetSpeed 之间保持滑行。
	for _, p := range [...]machine.Pin{cfg.AIN1, cfg.AIN2, cfg.BIN1, cfg.BIN2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}
	if cfg.HasSTBY {
		cfg.STBY.Configure(machine.PinConfig{Mode: machine.PinOutput})
		cfg.STBY.High() // STBY 低电平会让 H 桥进入待机，电机不转
	}

	if cfg.PWM == nil {
		panic("motor: nil PWM timer")
	}
	period := cfg.PeriodNs
	if period == 0 {
		period = PERIOD_20KHZ
	}
	if err := cfg.PWM.Configure(machine.PWMConfig{Period: period}); err != nil {
		panic("motor: PWM configure failed for " + pinName(cfg.PWMA) + "/" + pinName(cfg.PWMB) + ": " + err.Error())
	}
	// 通道号必须来自引脚本身：Channel 失败返回 0，忽略错误会用通道 0
	// 驱动一个无关引脚。
	chA, err := cfg.PWM.Channel(cfg.PWMA)
	if err != nil {
		panic("motor: PWMA pin " + pinName(cfg.PWMA) + " has no PWM channel: " + err.Error())
	}
	chB, err := cfg.PWM.Channel(cfg.PWMB)
	if err != nil {
		panic("motor: PWMB pin " + pinName(cfg.PWMB) + " has no PWM channel: " + err.Error())
	}

	m := &TB6612{
		ain1:  cfg.AIN1,
		ain2:  cfg.AIN2,
		bin1:  cfg.BIN1,
		bin2:  cfg.BIN2,
		pwm:   cfg.PWM,
		chA:   chA,
		chB:   chB,
		top:   cfg.PWM.Top(),
		calib: cfg.Calib,
	}
	m.SetSpeed(0, 0)
	return m
}

// pinName 把 STM32 的 machine.Pin 编码（端口序号*16 + 引脚号）格式化为
// PA8/PB12 这类短名，仅用于启动期 panic 信息；避免为一句报错引入 fmt。
func pinName(p machine.Pin) string {
	port := byte('A' + int(p)/16)
	n := int(p) % 16
	if n < 10 {
		return string([]byte{'P', port, byte('0' + n)})
	}
	return string([]byte{'P', port, '1', byte('0' + n - 10)})
}

// SetSpeed 同时设置左右轮速度，单位百分比；越界值夹到 ±100。
func (m *TB6612) SetSpeed(left, right int16) {
	left, right = ApplyCalib(left, right, m.calib)
	m.set(m.ain1, m.ain2, m.chA, left)
	m.set(m.bin1, m.bin2, m.chB, right)
}

// SetSpeedLeft 只设置左轮速度，单位百分比，遵守 Calib 极性/对调/死区标定。
func (m *TB6612) SetSpeedLeft(left int16) {
	if m.calib.SwapLR {
		if m.calib.InvertRight {
			left = -left
		}
		m.set(m.bin1, m.bin2, m.chB, applyDeadzone(left, m.calib.Deadzone))
		return
	}
	if m.calib.InvertLeft {
		left = -left
	}
	m.set(m.ain1, m.ain2, m.chA, applyDeadzone(left, m.calib.Deadzone))
}

// SetSpeedRight 只设置右轮速度，单位百分比，遵守 Calib 极性/对调/死区标定。
func (m *TB6612) SetSpeedRight(right int16) {
	if m.calib.SwapLR {
		if m.calib.InvertLeft {
			right = -right
		}
		m.set(m.ain1, m.ain2, m.chA, applyDeadzone(right, m.calib.Deadzone))
		return
	}
	if m.calib.InvertRight {
		right = -right
	}
	m.set(m.bin1, m.bin2, m.chB, applyDeadzone(right, m.calib.Deadzone))
}

// Stop 让两个电机滑行：方向脚全低、占空比为 0。
// 需要短路刹车时调用 Brake，而不是 Stop。
func (m *TB6612) Stop() {
	m.SetSpeed(0, 0)
}

// Brake 执行短路刹车：两路方向脚同时为高，占空比为 0。
// TB6612 真值表 IN1=IN2=1 时 H 桥下桥臂同时导通，电机反电动势被短路，
// 比滑行停得更快，但瞬态电流更大，只在需要快速制动时使用。
func (m *TB6612) Brake() {
	for _, p := range [...]machine.Pin{m.ain1, m.ain2, m.bin1, m.bin2} {
		p.High()
	}
	m.pwm.Set(m.chA, 0)
	m.pwm.Set(m.chB, 0)
}

// set 驱动单个电机：先由 Direction 按真值表给出方向与幅值，再用 Duty
// 把幅值百分比换算成定时器比较值。speed=0 时方向脚全低，输出滑行。
func (m *TB6612) set(p1, p2 machine.Pin, ch uint8, speed int16) {
	in1, in2, magnitude := Direction(speed)
	if in1 {
		p1.High()
	} else {
		p1.Low()
	}
	if in2 {
		p2.High()
	} else {
		p2.Low()
	}
	m.pwm.Set(ch, Duty(magnitude, m.top))
}
