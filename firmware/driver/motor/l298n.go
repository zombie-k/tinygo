//go:build tinygo

package motor

import "machine"

// L298N 用一路 PWM 定时器的两个通道（ENA/ENB）和四个方向脚驱动两个直流电机。
//
// 引脚/电平：
//
//	ENA/ENB  左/右电机使能 PWM，必须属于同一个 machine.TIM
//	IN1/IN2  左电机方向；IN3/IN4 右电机方向
//
// 速度单位是百分比 [-100,100]，负值反转。方向真值表与 TB6612 相同，内嵌
// *TB6612 复用 PWM/方向/标定逻辑。PWM 默认 1 kHz（PeriodNs=0 时取 PERIOD_1KHZ）：
// L298N 模块普遍跟不上 20 kHz。
// 安全边界：PWM 配置或通道查询失败会在构造时 panic。
//
// 与 TB6612 的差异：无 STBY 脚；Brake 时必须把 ENA/ENB 拉到满占空比，
// 否则 L298N 在 Enable=低时是自由滑行而不是短路刹车。
type L298N struct {
	*TB6612
}

// L298NConfig 是 L298N 的板级连接。PeriodNs 单位纳秒，0 表示默认 1 kHz。
type L298NConfig struct {
	PWM      *machine.TIM
	ENA      machine.Pin // 左电机 PWM 使能
	ENB      machine.Pin // 右电机 PWM 使能
	IN1      machine.Pin
	IN2      machine.Pin
	IN3      machine.Pin
	IN4      machine.Pin
	PeriodNs uint64
	Calib    Calib // 接线极性；与 TB6612 共用，见 docs/motor-calibration.md
}

// NewL298N 配置方向脚与 PWM 定时器，并立即滑行停车。
// ENA/ENB 必须属于 cfg.PWM 支持 PWM 的引脚；配置或通道查询失败会 panic。
func NewL298N(cfg L298NConfig) *L298N {
	period := cfg.PeriodNs
	if period == 0 {
		period = PERIOD_1KHZ
	}
	return &L298N{
		TB6612: NewTB6612(Config{
			PWM:      cfg.PWM,
			PWMA:     cfg.ENA,
			PWMB:     cfg.ENB,
			AIN1:     cfg.IN1,
			AIN2:     cfg.IN2,
			BIN1:     cfg.IN3,
			BIN2:     cfg.IN4,
			HasSTBY:  false,
			PeriodNs: period,
			Calib:    cfg.Calib,
		}),
	}
}

// Brake 执行短路刹车：IN1=IN2（IN3=IN4）同为高，并使能满占空比。
// L298N 在 Enable 为低时是自由停车；必须拉高 ENA/ENB 才会真正短路制动。
func (m *L298N) Brake() {
	for _, p := range [...]machine.Pin{m.ain1, m.ain2, m.bin1, m.bin2} {
		p.High()
	}
	m.pwm.Set(m.chA, m.top)
	m.pwm.Set(m.chB, m.top)
}
