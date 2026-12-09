// 本文件是编码器闭环速度环：把“轮速百分比目标”换算成每 50ms 的编码器
// 脉冲目标，用前馈 + 位置式 P/D + 持久化条件积分修正 PWM，再施加防反接制动、
// 限幅、斜率、死区与堵转保护。
//
// 全局数据流（先看这里）：
//
//	目标轮速 target ∈ [-100,100]（百分比，来自 DriveFrame.Left/Right）
//	    │
//	    ├─ setpoint = target × MaxPulses / 100   （每 50ms 期望脉冲数）
//	    │
//	编码器原始增量 raw（50ms，硬件 4 倍频）
//	    │
//	    ├─ actual = raw × EncoderSign            （±1 方向修正）
//	    │
//	    └─ 增量 PID：Δu = Kp·(e-e₁) + Ki·e + Kd·(e-2e₁+e₂)
//	         e = setpoint - actual；系数放大 1000 倍
//	    │
//	    ├─ u = target + Δu/1000                   （前馈 + 反馈修正）
//	    ├─ 限幅 ±100
//	    ├─ 斜率限制：|u - u_prev| ≤ SlewLimit
//	    ├─ 死区补偿：0<|u|<MinPWM 时抬到 ±MinPWM
//	    └─ 堵转：|u|≥StallPWM 且 |actual|<MaxPulses/10，连续 StallCycles 次
//	         → 锁定双轮输出 0，控制层撤销武装并锁存 FAILSAFE_STALL
//
// 为什么 50ms：低速时每周期脉冲少，窗口太短会得到 0/1 的量化噪声；50ms
// 有足够分辨率，20Hz 也远快于车体机械响应。
// 为什么前馈 + 增量 PID：PWM 与转速近似成正比，target 作为前馈让响应快；
// 增量式 PID 只修正变化量，天然抗积分饱和，适合电池电压/地面摩擦变化。
// 单位：target/PWM 为百分比，actual/setpoint 为每控制周期脉冲数；增益 ×1000。
// 本文件不 import machine/time，可在主机上直接单元测试。

package control

// SpeedConfig 是编码器闭环速度环的标定参数。MaxPulses 必须与
// ControlPeriodMs 对应：满速直行一个控制周期（默认 50ms）的编码器脉冲数，
// 两车默认 370（JBG520 估算），必须实车测量。
type SpeedConfig struct {
	Enabled         bool  // 默认是否开启闭环；false 时目标直通为 PWM
	MaxPulsesL      int32 // 左轮满速每控制周期脉冲数
	MaxPulsesR      int32 // 右轮满速每控制周期脉冲数
	EncoderSignL    int8  // 编码器方向修正：前进计数递增填 1，递减填 -1
	EncoderSignR    int8
	MinPWM          int16 // 电机死区补偿的最小 PWM 百分比 [0,100]
	Kp, Ki, Kd      int32 // 增量 PID 系数（×1000）
	SlewLimit       int16 // 每个控制周期 PWM 最大变化量 [1,100]
	StallPWM        int16 // 触发堵转检测的 PWM 下限 [0,100]
	StallCycles     int   // 连续多少个周期无脉冲判定堵转
	ControlPeriodMs int   // 速度环周期（ms），仅用于文档/校验；实际由调度器决定
}

// SpeedState 是双轮速度环的完整状态：配置 + 目标 + PID 误差历史 + 输出 +
// 堵转计数。零值不可用，必须用 NewSpeedState 初始化。
//
// 左右轮误差历史分开保存，互不影响；堵转任一触发即锁存双轮，避免单侧顶死时
// 另一侧继续硬推。
type SpeedState struct {
	cfg SpeedConfig

	targetL int16 // 左轮目标百分比
	targetR int16 // 右轮目标百分比
	pwmL    int16 // 左轮 PWM 百分比（含方向符号）
	pwmR    int16 // 右轮 PWM 百分比
	speedL  int32 // 左轮方向修正后的实测脉冲数
	speedR  int32

	// 增量式 PID 的反馈修正累加器（单位 0.001% PWM，即 ×1000 精度）与两级误差历史：
	// corr 逐周期累加未截断的 Δu 并在输出饱和边界内抗饱和限幅，避免小误差被 /1000 截断为 0；
	// e1=上一周期误差，e2=上上周期误差。
	corrL, corrR int32
	err1L, err2L int32
	err1R, err2R int32

	stallL int  // 左轮连续堵转周期计数
	stallR int  // 右轮连续堵转周期计数
	locked bool // 堵转锁存：true 时双轮输出 0
}

// NewSpeedState 构造速度环状态，并对配置做边界归一化：
//
//   - MaxPulses 非正时取 370（50ms 满速约 370 脉冲）；
//   - EncoderSign 为 0 时按 1 处理（未配置视为正向）；
//   - MinPWM 夹到 0..100；
//   - SlewLimit 非正时取 100，并夹到不超过 100；
//   - StallPWM 非正时取 60，StallCycles 非正时取 20；
//   - ControlPeriodMs 非正时取 50（仅文档用途）。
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
	}
	if cfg.MinPWM > 100 {
		cfg.MinPWM = 100
	}
	if cfg.SlewLimit <= 0 {
		cfg.SlewLimit = 100
	}
	if cfg.SlewLimit > 100 {
		cfg.SlewLimit = 100
	}
	if cfg.StallPWM <= 0 {
		cfg.StallPWM = 60
	}
	if cfg.StallCycles <= 0 {
		cfg.StallCycles = 20
	}
	if cfg.ControlPeriodMs <= 0 {
		cfg.ControlPeriodMs = 50
	}
	return SpeedState{cfg: cfg}
}

// Enabled 返回闭环是否启用；false 时 Update 退化为开环（支持死区与斜坡限幅）。
func (s *SpeedState) Enabled() bool { return s.cfg.Enabled }

// HasOpenLoopSlew 报告开环模式下是否配置了小于满幅的斜坡限制（SlewLimit < 100）。
func (s *SpeedState) HasOpenLoopSlew() bool { return s.cfg.SlewLimit > 0 && s.cfg.SlewLimit < 100 }

// SetEnabled 启停闭环，并清空 PID 历史、堵转计数、锁存与输出。切换控制律时
// 旧状态没有意义；输出清零让下一次闭环更新从静止 PWM 开始，避免带着开环
// 期间的高占空比直接进入反馈。
func (s *SpeedState) SetEnabled(enabled bool) {
	s.cfg.Enabled = enabled
	s.resetRuntime()
}

// SetPID 在线更新增量 PID 系数（×1000），并复位误差历史与锁存。
// 改变系数后旧误差历史不再适用，复位可避免下一周期出现异常大增量。
func (s *SpeedState) SetPID(kp, ki, kd int32) {
	s.cfg.Kp, s.cfg.Ki, s.cfg.Kd = kp, ki, kd
	s.corrL, s.corrR = 0, 0
	s.err1L, s.err2L = 0, 0
	s.err1R, s.err2R = 0, 0
	s.stallL, s.stallR = 0, 0
	s.locked = false
}

// SetMaxPulses 更新满速脉冲基准，非正值忽略。setpoint 与堵转阈值都依赖该
// 值，因此更新后要复位误差历史与锁存，避免用旧量纲继续计算。
func (s *SpeedState) SetMaxPulses(left, right int32) {
	if left > 0 {
		s.cfg.MaxPulsesL = left
	}
	if right > 0 {
		s.cfg.MaxPulsesR = right
	}
	s.corrL, s.corrR = 0, 0
	s.err1L, s.err2L = 0, 0
	s.err1R, s.err2R = 0, 0
	s.stallL, s.stallR = 0, 0
	s.locked = false
}

// SetTarget 设置左右轮目标百分比，先夹到 [-100,100]。
//
// 若某轮目标方向反转（旧目标和新目标都非零且符号不同），复位该轮误差历史
// 与堵转计数：反转瞬间误差方向剧变，保留旧历史会产生反向冲击；清计数则
// 避免把正常换向误判为堵转。两轮目标都为 0 时调用 Reset，停车即清空全部
// 状态（含锁存），下一次起步不会因旧锁存而无法驱动。
func (s *SpeedState) SetTarget(left, right int16) {
	left = Clamp100(int32(left))
	right = Clamp100(int32(right))

	// 单轮目标归零时立即清零该轮 PWM 与控制器状态，避免差速原地转或单轮停转滞后 40ms。
	if left == 0 {
		s.pwmL = 0
		s.corrL = 0
		s.err1L, s.err2L = 0, 0
		s.stallL = 0
	} else if s.targetL != 0 && (s.targetL > 0) != (left > 0) {
		s.corrL = 0
		s.err1L, s.err2L = 0, 0
		s.stallL = 0
	}
	if right == 0 {
		s.pwmR = 0
		s.corrR = 0
		s.err1R, s.err2R = 0, 0
		s.stallR = 0
	} else if s.targetR != 0 && (s.targetR > 0) != (right > 0) {
		s.corrR = 0
		s.err1R, s.err2R = 0, 0
		s.stallR = 0
	}

	s.targetL = left
	s.targetR = right
	if left == 0 && right == 0 {
		s.Reset()
	}
}

// PID 返回当前速度环增量 PID 系数（×1000），供状态查询/测试使用。
func (s *SpeedState) PID() (kp, ki, kd int32) { return s.cfg.Kp, s.cfg.Ki, s.cfg.Kd }

// MaxPulses 返回当前左右轮满速每周期脉冲基准。
func (s *SpeedState) MaxPulses() (left, right int32) { return s.cfg.MaxPulsesL, s.cfg.MaxPulsesR }

// Targets 返回当前左右轮目标百分比。
func (s *SpeedState) Targets() (int16, int16) { return s.targetL, s.targetR }

// Speeds 返回最近一次 Update 方向修正后的实测每周期脉冲数。
func (s *SpeedState) Speeds() (int32, int32) { return s.speedL, s.speedR }

// PWM 返回最近一次 Update 计算出的左右 PWM 百分比。
func (s *SpeedState) PWM() (int16, int16) { return s.pwmL, s.pwmR }

// Locked 返回是否处于堵转锁存。锁存后输出为 0，直到目标清零、重新启用、
// 更新 PID/量程或显式 Reset。
func (s *SpeedState) Locked() bool { return s.locked }

// Reset 清空目标、输出、实测速度、堵转计数、锁存和 PID 历史，但保留配置。
// 用于停车或模式切换，保证下一次 Update 从确定状态开始。
func (s *SpeedState) Reset() {
	s.targetL, s.targetR = 0, 0
	s.resetRuntime()
}

// resetRuntime 清空运行期状态，保留目标与配置。SetEnabled 用它切换控制律。
func (s *SpeedState) resetRuntime() {
	s.pwmL, s.pwmR = 0, 0
	s.speedL, s.speedR = 0, 0
	s.corrL, s.corrR = 0, 0
	s.err1L, s.err2L = 0, 0
	s.err1R, s.err2R = 0, 0
	s.stallL, s.stallR = 0, 0
	s.locked = false
}

// Update 输入本控制周期左右编码器原始脉冲数，返回左右 PWM 百分比。
//
// 流程：
//  1. 编码器原值乘以 ±1 方向修正，统一成“正=前进”；
//  2. 未启用闭环时退化为开环：目标百分比直接作为 PWM（只做死区补偿）；
//  3. 已堵转锁存时双轮输出 0，直到 Reset/目标清零/重新配置；
//  4. 每轮独立执行 step；任一堵转计数超过 StallCycles 就锁存双轮。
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

	s.pwmL = s.step(s.targetL, s.speedL, &s.corrL, &s.err1L, &s.err2L, &s.stallL, s.pwmL, s.cfg.MaxPulsesL)
	s.pwmR = s.step(s.targetR, s.speedR, &s.corrR, &s.err1R, &s.err2R, &s.stallR, s.pwmR, s.cfg.MaxPulsesR)

	if s.stallL >= s.cfg.StallCycles || s.stallR >= s.cfg.StallCycles {
		s.locked = true
		s.pwmL, s.pwmR = 0, 0
	}
	return s.pwmL, s.pwmR
}

// openLoop 把目标百分比作为 PWM，施加斜坡限制与死区补偿（target=0 时立即停机）。
// 开环车型（如 TT）同样受 SlewLimit 保护，抑制起步电流浪涌拉跌 3.3V 电源。
func (s *SpeedState) openLoop(target, prev int16) int16 {
	if target == 0 {
		return 0
	}
	out := int32(Clamp100(int32(target)))
	limit := int32(s.cfg.SlewLimit)
	if out > int32(prev)+limit {
		out = int32(prev) + limit
	}
	if out < int32(prev)-limit {
		out = int32(prev) - limit
	}
	return s.applyDeadzone(out)
}

// step 执行单轮一个控制周期的闭环计算，返回该轮 PWM。
//
//  1. target=0：立即清空误差历史与堵转计数，输出 0。
//  2. setpoint = target × maxPulses / 100：把百分比目标换算成“本周期应有的脉冲数”。
//  3. 前馈 + 位置式 P/D + 持久化条件积分（corr 仅保存积分项 ×1000 精度）：
//     - pMillis = Kp·e（无记忆，绝不写入持久累加器，彻底杜绝起步饱和截断后加速期反向急刹）；
//     - dMillis = Kd·(e - e₁)（首拍无历史时为 0，避免阶跃微分冲击）；
//     - iMillis = Ki·e，在输出触及 ±100 或 SlewLimit 斜坡上限且继续推向饱和侧时冻结（Conditional Integration）；
//     - out = target + (pMillis + corr + dMillis) / 1000。
//  4. 斜率限制：相对上一周期最多变化 ±SlewLimit，限制电流冲击。
//  5. 死区补偿：小幅非零输出抬到 MinPWM。
//  6. 方向敏感堵转：|out|≥StallPWM 且轮子在指令方向上未取得足够正进展（含编码器反接），
//     连续达到 StallCycles 即触发锁存，由 Update 锁存双轮。
func (s *SpeedState) step(target int16, actual int32, corr, err1, err2 *int32, stall *int, prev int16, maxPulses int32) int16 {
	if target == 0 {
		*corr = 0
		*err1, *err2 = 0, 0
		*stall = 0
		return 0
	}

	setpoint := int32(target) * maxPulses / 100
	e := setpoint - actual
	// err2 复用为“已有上拍误差”标志（1=有效，0=首拍/复位后），保持结构体零扩容。
	var d int32
	if *err2 != 0 {
		d = e - *err1
	}
	*err1 = e
	*err2 = 1

	pMillis := int64(s.cfg.Kp) * int64(e)
	iMillis := int64(s.cfg.Ki) * int64(e)
	dMillis := int64(s.cfg.Kd) * int64(d)

	limit := int32(s.cfg.SlewLimit)
	maxAllowed := int32(prev) + limit
	if maxAllowed > 100 {
		maxAllowed = 100
	}
	minAllowed := int32(prev) - limit
	if minAllowed < -100 {
		minAllowed = -100
	}

	// 条件积分抗饱和：同步纳入防反接制动（plugging）零钳位边界，避免超速滑行期积分负向深卷。
	effMinAllowed := minAllowed
	effMaxAllowed := maxAllowed
	minI := int64(-100-int32(target)) * 1000
	maxI := int64(100-int32(target)) * 1000
	if target > 0 {
		if effMinAllowed < 0 {
			effMinAllowed = 0
		}
		minI = -int64(target) * 1000
	} else if target < 0 {
		if effMaxAllowed > 0 {
			effMaxAllowed = 0
		}
		maxI = -int64(target) * 1000
	}

	tentativeOut := int64(target)*1000 + int64(*corr) + pMillis + iMillis + dMillis
	if (tentativeOut > int64(effMaxAllowed)*1000 && iMillis > 0) ||
		(tentativeOut < int64(effMinAllowed)*1000 && iMillis < 0) {
		iMillis = 0
	}

	nextI := int64(*corr) + iMillis
	if nextI > maxI {
		nextI = maxI
	} else if nextI < minI {
		nextI = minI
	}
	*corr = int32(nextI)

	totalMillis := int64(target)*1000 + pMillis + nextI + dMillis
	var out int32
	switch {
	case totalMillis >= 100_000:
		out = 100
	case totalMillis <= -100_000:
		out = -100
	default:
		// 范围已收窄至 [-99999, 99999]，用 Cortex-M3 单周期硬件 int32 SDIV 替代 64 位软除法。
		out = int32(totalMillis) / 1000
	}
	// 禁止超调时反向反接制动（plugging）：正转目标只允许降占空比至 0 滑行（反转对称），
	// 防止高速超调瞬间 H 桥反向导通叠加反电动势产生大电流浪涌拉垮电源。
	if target > 0 && out < 0 {
		out = 0
	} else if target < 0 && out > 0 {
		out = 0
	}

	if out > maxAllowed {
		out = maxAllowed
	}
	if out < minAllowed {
		out = minAllowed
	}
	out = int32(s.applyDeadzone(out))

	stallThreshold := maxPulses / 10
	if stallThreshold < 1 {
		stallThreshold = 1
	}
	// 方向敏感堵转检测：正向输出需看到 >=stallThreshold，反向输出需看到 <=-stallThreshold；
	// 编码器反接时也会触发保护，避免正反馈飞车。
	stalled := (out >= int32(s.cfg.StallPWM) && actual < stallThreshold) ||
		(out <= -int32(s.cfg.StallPWM) && actual > -stallThreshold)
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

// applyDeadzone 做电机死区补偿：正向小输出抬到 MinPWM，负向小输出压到
// -MinPWM，0 与已达到死区以上的值不变。
//
// 死区来自电机静摩擦与驱动压降：PWM 太小时电机不转，闭环会误以为“给了
// 输出没反应”而继续加大修正；先抬过死区能让反馈尽早生效。
func (s *SpeedState) applyDeadzone(out int32) int16 {
	if out > 0 && out < int32(s.cfg.MinPWM) {
		out = int32(s.cfg.MinPWM)
	}
	if out < 0 && out > -int32(s.cfg.MinPWM) {
		out = -int32(s.cfg.MinPWM)
	}
	return Clamp100(out)
}

// abs32 返回 int32 的绝对值。仅用于小范围正数比较，不处理 MinInt32 溢出。
func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}
