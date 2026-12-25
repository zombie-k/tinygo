// 编码器速度闭环与开环 50ms 固定斜坡控制器（纯 32 位整数，零堆分配，零 64 位软除法）。
//
// 核心设计不变量：
//   - 误差统一归一化至千分比 ‰（targetPermille = target*10，actualPermille = actual*1000/maxPulses），
//     使 Kp/Ki/Kd 彻底与 MaxPulses（电机减速比/编码器线数）解耦：Kp=1000 等效 1% PWM / 1% 速度误差；
//   - 全程纯 int32 运算（零 int64），在 Cortex-M3 上单周期硬件 SDIV 完成；
//   - 开环与闭环统一采用固定 50ms 斜坡节拍（与 SpeedTick 对齐），保证双车加减速手感一致；
//   - 保留前馈 + 位置式 P/D + 条件积分抗饱和 + 禁反接制动（anti-plugging）+ 死区抬升 + 方向敏感堵转保护。
package control

// SpeedConfig 是速度环冷标定参数（MaxPulses 对应 50ms 满速脉冲数）。
type SpeedConfig struct {
	Enabled      bool  // 默认是否开启编码器速度闭环
	MaxPulsesL   int32 // 左轮 50ms 满速脉冲基准
	MaxPulsesR   int32 // 右轮 50ms 满速脉冲基准
	EncoderSignL int8  // 左编码器方向修正（前进递增=1，递减=-1）
	EncoderSignR int8  // 右编码器方向修正
	MinPWM       int16 // 静摩擦死区补偿最小占空比 [0, 100]
	Kp, Ki, Kd   int32 // 归一化千分比量纲 PID 增益（×1000；Kp=1000 -> 1.0 %PWM/%SpeedErr）
	SlewLimit    int16 // 每 50ms 周期最大 PWM 变化量 [1, 100]
	StallPWM     int16 // 堵转判定 PWM 门限 [0, 100]
	StallCycles  int   // 连续多少个 50ms 周期低脉冲判定堵转
}

// SpeedState 是双轮速度环热状态（必须通过 NewSpeedState 初始化）。
type SpeedState struct {
	cfg SpeedConfig

	targetL, targetR int16
	pwmL, pwmR       int16
	speedL, speedR   int32 // 方向修正后的 50ms 实测脉冲数

	// corr 保存条件积分累加器（单位 0.001% PWM，纯 int32）；
	// err1 保存上一拍千分比误差（‰）；hasPrev 标记是否已建立微分历史。
	corrL, corrR       int32
	err1L, err1R       int32
	hasPrevL, hasPrevR bool

	stallL, stallR int
	locked         bool
}

// NewSpeedState 构造速度环状态并对边界做安全归一化。
func NewSpeedState(cfg SpeedConfig) SpeedState {
	if cfg.MaxPulsesL <= 0 {
		cfg.MaxPulsesL = 370
	}
	if cfg.MaxPulsesR <= 0 {
		cfg.MaxPulsesR = 370
	}
	if cfg.EncoderSignL == 0 {
		cfg.EncoderSignL = 1
	}
	if cfg.EncoderSignR == 0 {
		cfg.EncoderSignR = 1
	}
	if cfg.MinPWM < 0 {
		cfg.MinPWM = 0
	} else if cfg.MinPWM > 100 {
		cfg.MinPWM = 100
	}
	if cfg.SlewLimit <= 0 || cfg.SlewLimit > 100 {
		cfg.SlewLimit = 100
	}
	if cfg.StallPWM <= 0 {
		cfg.StallPWM = 60
	}
	if cfg.StallCycles <= 0 {
		cfg.StallCycles = 20
	}
	return SpeedState{cfg: cfg}
}

func (s *SpeedState) Enabled() bool         { return s.cfg.Enabled }
func (s *SpeedState) HasOpenLoopSlew() bool { return s.cfg.SlewLimit > 0 && s.cfg.SlewLimit < 100 }
func (s *SpeedState) PID() (int32, int32, int32) {
	return s.cfg.Kp, s.cfg.Ki, s.cfg.Kd
}
func (s *SpeedState) MaxPulses() (int32, int32)  { return s.cfg.MaxPulsesL, s.cfg.MaxPulsesR }
func (s *SpeedState) EncoderSigns() (int8, int8) { return s.cfg.EncoderSignL, s.cfg.EncoderSignR }
func (s *SpeedState) Speeds() (int32, int32)     { return s.speedL, s.speedR }
func (s *SpeedState) PWM() (int16, int16)        { return s.pwmL, s.pwmR }
func (s *SpeedState) Locked() bool               { return s.locked }
func (s *SpeedState) Moving() bool {
	return s.pwmL != 0 || s.pwmR != 0 || s.targetL != 0 || s.targetR != 0
}

// SetEnabled 启停闭环并清空运行态，避免带着旧占空比切入反馈环。
func (s *SpeedState) SetEnabled(enabled bool) {
	s.cfg.Enabled = enabled
	s.resetRuntime()
}

// SetPID 在线更新归一化 PID 增益（×1000）并清零反馈历史。
func (s *SpeedState) SetPID(kp, ki, kd int32) {
	s.cfg.Kp, s.cfg.Ki, s.cfg.Kd = kp, ki, kd
	s.resetFeedback()
}

// SetMaxPulses 更新左右轮满速 50ms 脉冲基准并复位反馈历史（非正忽略）。
func (s *SpeedState) SetMaxPulses(left, right int32) {
	if left > 0 {
		s.cfg.MaxPulsesL = left
	}
	if right > 0 {
		s.cfg.MaxPulsesR = right
	}
	s.resetFeedback()
}

// SetTarget 更新左右轮目标百分比（[-100, 100]）；单轮归零或换向立即清该轮反馈态，双轮归零整体 Reset。
func (s *SpeedState) SetTarget(left, right int16) {
	left = Clamp100(int32(left))
	right = Clamp100(int32(right))

	resetWheelOnTarget(s.targetL, left, &s.pwmL, &s.corrL, &s.err1L, &s.hasPrevL, &s.stallL)
	resetWheelOnTarget(s.targetR, right, &s.pwmR, &s.corrR, &s.err1R, &s.hasPrevR, &s.stallR)

	s.targetL = left
	s.targetR = right
	if left == 0 && right == 0 {
		s.Reset()
	}
}

func resetWheelOnTarget(prev, next int16, pwm *int16, corr, err1 *int32, hasPrev *bool, stall *int) {
	if next == 0 {
		*pwm = 0
	} else if prev == 0 || (prev > 0) == (next > 0) {
		return
	}
	*corr = 0
	*err1 = 0
	*hasPrev = false
	*stall = 0
}

// Reset 清空目标、输出、反馈与堵转锁存（保留配置）。
func (s *SpeedState) Reset() {
	s.targetL, s.targetR = 0, 0
	s.resetRuntime()
}

func (s *SpeedState) resetRuntime() {
	s.pwmL, s.pwmR = 0, 0
	s.speedL, s.speedR = 0, 0
	s.resetFeedback()
}

func (s *SpeedState) resetFeedback() {
	s.corrL, s.corrR = 0, 0
	s.err1L, s.err1R = 0, 0
	s.hasPrevL, s.hasPrevR = false, false
	s.stallL, s.stallR = 0, 0
	s.locked = false
}

// Update 在固定 50ms 节拍推进双轮速度环（闭环启用时用 rawL/rawR 反馈，关闭时走 50ms 开环斜坡）。
func (s *SpeedState) Update(rawL, rawR int32) (int16, int16) {
	s.speedL = rawL * int32(s.cfg.EncoderSignL)
	s.speedR = rawR * int32(s.cfg.EncoderSignR)

	if !s.cfg.Enabled {
		s.pwmL = s.openLoop(s.targetL, s.pwmL)
		s.pwmR = s.openLoop(s.targetR, s.pwmR)
		return s.pwmL, s.pwmR
	}

	if s.locked {
		s.pwmL, s.pwmR = 0, 0
		return 0, 0
	}

	s.pwmL = s.step(s.targetL, s.speedL, &s.corrL, &s.err1L, &s.hasPrevL, &s.stallL, s.pwmL, s.cfg.MaxPulsesL)
	s.pwmR = s.step(s.targetR, s.speedR, &s.corrR, &s.err1R, &s.hasPrevR, &s.stallR, s.pwmR, s.cfg.MaxPulsesR)

	if s.stallL >= s.cfg.StallCycles || s.stallR >= s.cfg.StallCycles {
		s.locked = true
		s.pwmL, s.pwmR = 0, 0
	}
	return s.pwmL, s.pwmR
}

func (s *SpeedState) openLoop(target, prev int16) int16 {
	if target == 0 {
		return 0
	}
	out := int32(Clamp100(int32(target)))
	limit := int32(s.cfg.SlewLimit)
	if out > int32(prev)+limit {
		out = int32(prev) + limit
	} else if out < int32(prev)-limit {
		out = int32(prev) - limit
	}
	return s.applyDeadzone(out)
}

func (s *SpeedState) step(
	target int16,
	actual int32,
	corr, err1 *int32,
	hasPrev *bool,
	stall *int,
	prev int16,
	maxPulses int32,
) int16 {
	if target == 0 {
		*corr = 0
		*err1 = 0
		*hasPrev = false
		*stall = 0
		return 0
	}

	// 误差归一化至千分比 ‰（[-2000, +2000] 夹紧，防止异常脉冲尖峰导致 int32 乘法溢出）。
	targetPermille := int32(target) * 10
	actualPermille := clampInt32(actual, -maxPulses*2, maxPulses*2) * 1000 / maxPulses
	e := clampInt32(targetPermille-actualPermille, -2000, 2000)

	var d int32
	if *hasPrev {
		d = e - *err1
	}
	*err1 = e
	*hasPrev = true

	// 增益上限 10000，|e| <= 2000 -> |gain * e| <= 20,000,000 << MaxInt32，纯 int32 运算。
	// pMillis 单位 0.001% PWM：1% 误差 (10‰) × Kp(1000) / 10 = 1000 (1.000% PWM)。
	const maxTerm int32 = 200_000
	pMillis := clampInt32(s.cfg.Kp*e/10, -maxTerm, maxTerm)
	iMillis := clampInt32(s.cfg.Ki*e/10, -maxTerm, maxTerm)
	dMillis := clampInt32(s.cfg.Kd*d/10, -maxTerm, maxTerm)

	limit := int32(s.cfg.SlewLimit)
	maxAllowed := int32(prev) + limit
	if maxAllowed > 100 {
		maxAllowed = 100
	}
	minAllowed := int32(prev) - limit
	if minAllowed < -100 {
		minAllowed = -100
	}

	effMinAllowed := minAllowed
	effMaxAllowed := maxAllowed
	minI := (-100 - int32(target)) * 1000
	maxI := (100 - int32(target)) * 1000
	if target > 0 {
		if effMinAllowed < 0 {
			effMinAllowed = 0
		}
		minI = -int32(target) * 1000
	} else {
		if effMaxAllowed > 0 {
			effMaxAllowed = 0
		}
		maxI = -int32(target) * 1000
	}

	// 条件积分抗饱和：输出顶到有效斜坡/饱和/防反接边界且继续同向推挤时冻结积分。
	tentative := int32(target)*1000 + *corr + pMillis + iMillis + dMillis
	if (tentative > effMaxAllowed*1000 && iMillis > 0) ||
		(tentative < effMinAllowed*1000 && iMillis < 0) {
		iMillis = 0
	}
	nextI := clampInt32(*corr+iMillis, minI, maxI)
	*corr = nextI

	totalMillis := int32(target)*1000 + pMillis + nextI + dMillis
	out := clampInt32(totalMillis, -100_000, 100_000) / 1000

	// 防反接制动（anti-plugging）：超速时最多降占空比至 0 滑行，禁止反转硬刹拉垮电源。
	if target > 0 && out < 0 {
		out = 0
	} else if target < 0 && out > 0 {
		out = 0
	}
	out = clampInt32(out, minAllowed, maxAllowed)
	out = int32(s.applyDeadzone(out))

	// 方向敏感堵转检测：输出达到 StallPWM 但实际转速低于 10% 满速（100 ‰）。
	const stallPermille int32 = 100
	stalled := (out >= int32(s.cfg.StallPWM) && actualPermille < stallPermille) ||
		(out <= -int32(s.cfg.StallPWM) && actualPermille > -stallPermille)
	if stalled {
		*stall++
	} else {
		*stall = 0
	}
	if *stall >= s.cfg.StallCycles {
		return 0
	}
	return int16(out)
}

func (s *SpeedState) applyDeadzone(out int32) int16 {
	if out > 0 && out < int32(s.cfg.MinPWM) {
		out = int32(s.cfg.MinPWM)
	} else if out < 0 && out > -int32(s.cfg.MinPWM) {
		out = -int32(s.cfg.MinPWM)
	}
	return Clamp100(out)
}

func clampInt32(v, lo, hi int32) int32 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}
