package car

import "github.com/zombie-k/tinygo/pkg/pid"

/*
================================================================================
速度环总览（先看这里）
================================================================================
目标（-100..100%）
    │
    ├─ setpoint = target% × MaxPulses / 100      （每 50ms 期望脉冲数）
    │
实测编码器增量 raw
    │
    ├─ actual = raw × EncoderSign               （方向修正，±1）
    │
    └─ 增量 PID：ΔPWM = Kp*(e-e1) + Ki*e + Kd*(e-2e1+e2)
         e = setpoint - actual；系数放大 1000 倍
         PWM = target + ΔPWM/1000
    │
    ├─ 限幅 ±100
    ├─ 斜率限制：|PWM - prevPWM| ≤ SlewLimit
    ├─ 死区补偿：|PWM| < MinPWM 时抬到 ±MinPWM
    ├─ 堵转检测：|PWM| ≥ StallPWM 且 |actual| 很小，连续 StallCycles 次 → 锁定
    └─ 写 TB6612
--------------------------------------------------------------------------------
关键公式：
  setpointL = targetL × MaxPulsesL / 100
  setpointR = targetR × MaxPulsesR / 100
  Δu(k)     = Kp·[e(k)-e(k-1)] + Ki·e(k) + Kd·[e(k)-2e(k-1)+e(k-2)]
  u(k)      = target + Δu(k)/1000
--------------------------------------------------------------------------------
为什么是 50ms：低速时每周期脉冲少，窗口太短会得到 0/1 的量化噪声；
50ms 有足够分辨率，20Hz 控制频率仍远快于车体机械响应。
为什么前馈 + 增量 PID：PWM 与转速近似成正比，target 作为前馈让响应快；
增量式 PID 只修正变化量，天然抗积分饱和，适合电池电压/地面摩擦变化。
================================================================================
*/

// ===========================================================================
// 速度环配置
// ===========================================================================

// SpeedConfig 是编码器闭环速度环的参数。
// 目标速度以 -100..100 的百分比表示，实际速度为控制周期内的编码器脉冲数。
//
// 速度环把“百分比目标”换算成“每周期脉冲数目标”（setpoint），再用
// 增量式 PID 修正 PWM。MaxPulses 与 ControlPeriodMs 必须和调用方的
// 采样周期一致，否则 setpoint 和堵转阈值都会失准。
type SpeedConfig struct {
	Enabled         bool
	MaxPulsesL      int32 // 左轮 50ms 满速脉冲数
	MaxPulsesR      int32 // 右轮 50ms 满速脉冲数
	EncoderSignL    int8  // 编码器方向修正，1 或 -1
	EncoderSignR    int8
	MinPWM          int16 // 电机死区补偿
	Kp, Ki, Kd      int32 // 增量 PID 系数（内部放大 1000 倍）
	SlewLimit       int16 // 每个控制周期 PWM 最大变化量
	StallPWM        int16 // 触发堵转检测的 PWM 下限
	StallCycles     int   // 连续多少个周期无脉冲判定堵转
	ControlPeriodMs int   // 文档用途：速度环周期
}

// ===========================================================================
// 速度环控制器
// ===========================================================================

// SpeedController 是双轮速度闭环控制器。
// 目标为轮速百分比，输出为 -100..100 的 PWM 百分比。
//
// 每轮的控制结构：
//   - 前馈：目标百分比本身作为基础 PWM（PWM 与转速近似成正比）；
//   - 反馈：增量式 PID 根据 setpoint 与实测脉冲数的误差给出修正量，
//     除以 1000 后叠加到前馈上；
//   - 依次施加斜率限制、死区补偿和堵转保护。
//
// Update 需按 ControlPeriodMs（默认 50ms）周期调用。选 50ms 的原因：
// 低速时脉冲间隔大，采样窗口太短会得到 0/1 的量化值，速度环会抖动；
// 50ms 在常见编码器上已有足够分辨率，同时约 20Hz 的控制频率仍远快于
// 车体的机械响应，兼顾了分辨率与实时性。
type SpeedController struct {
	cfg SpeedConfig

	pidL *pid.Controller // 左轮增量 PID（历史状态独立）
	pidR *pid.Controller // 右轮增量 PID

	targetL int16 // 左轮目标百分比
	targetR int16 // 右轮目标百分比
	pwmL    int16 // 左轮 PWM 百分比（含方向符号）
	pwmR    int16 // 右轮 PWM 百分比

	speedL int32 // 左轮校正方向后的实测脉冲数
	speedR int32

	stallL int  // 左轮连续堵转周期计数
	stallR int  // 右轮连续堵转周期计数
	locked bool // 堵转锁存：任一周期触发后两轮输出 0
}

// NewSpeedController 创建双轮速度控制器，并对配置做边界归一化。
//
// 默认/归一化规则：
//   - MaxPulses 非正时取 370（50ms 满速约 370 脉冲）；
//   - EncoderSign 为 0 时视为未配置，按 1 处理；
//   - MinPWM 夹到 0..100；
//   - SlewLimit 非正时取 100（接近不限制，仅在 -100 与 +100 之间
//     的极端反向切换时分两周期完成），并夹到不超过 100；
//   - StallPWM 非正时取 60，StallCycles 非正时取 20；
//   - ControlPeriodMs 非正时取 50（仅文档用途，调用方保证实际周期）。
//
// 两个 PID 控制器共享系数但各自保存历史状态，因此左右轮互不影响。
func NewSpeedController(cfg SpeedConfig) *SpeedController {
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
	return &SpeedController{
		cfg:  cfg,
		pidL: pid.New(cfg.Kp, cfg.Ki, cfg.Kd),
		pidR: pid.New(cfg.Kp, cfg.Ki, cfg.Kd),
	}
}

// Enabled 返回闭环是否启用；false 时 Update 退化为开环直通。
func (s *SpeedController) Enabled() bool { return s.cfg.Enabled }

// SetEnabled 启停闭环。切换时清空堵转计数、锁存和 PID 历史：
// 从开环切到闭环（或反之）时旧状态没有意义，必须从干净状态开始，
// 否则可能带着开环期间积累的误差历史产生冲击。
func (s *SpeedController) SetEnabled(enabled bool) {
	s.cfg.Enabled = enabled
	s.locked = false
	s.stallL = 0
	s.stallR = 0
	s.pidL.Reset()
	s.pidR.Reset()
}

// SetPID 在线更新增量 PID 系数（放大 1000 倍），并复位历史与锁存。
// 改变系数后旧误差历史不再适用，复位可避免下一个周期出现异常大增量。
func (s *SpeedController) SetPID(kp, ki, kd int32) {
	s.cfg.Kp, s.cfg.Ki, s.cfg.Kd = kp, ki, kd
	s.pidL.Kp, s.pidL.Ki, s.pidL.Kd = kp, ki, kd
	s.pidR.Kp, s.pidR.Ki, s.pidR.Kd = kp, ki, kd
	s.pidL.Reset()
	s.pidR.Reset()
	s.stallL = 0
	s.stallR = 0
	s.locked = false
}

// SetMaxPulses 更新满速脉冲基准，非正值忽略。
// setpoint 和堵转阈值都依赖该值，因此更新后要复位 PID 和锁存，
// 避免用旧的误差历史去适配新的速度量纲。
func (s *SpeedController) SetMaxPulses(left, right int32) {
	if left > 0 {
		s.cfg.MaxPulsesL = left
	}
	if right > 0 {
		s.cfg.MaxPulsesR = right
	}
	s.pidL.Reset()
	s.pidR.Reset()
	s.stallL = 0
	s.stallR = 0
	s.locked = false
}

// SetEncoderSigns 设置编码器方向修正（1 或 -1），0 按 1 处理。
// 电机/编码器接线相反时用它把“前进”统一成正脉冲；
// 新符号从下一次 Update 起生效，不改动 PID 历史。
func (s *SpeedController) SetEncoderSigns(left, right int8) {
	if left == 0 {
		left = 1
	}
	if right == 0 {
		right = 1
	}
	s.cfg.EncoderSignL = left
	s.cfg.EncoderSignR = right
}

// SetTarget 设置左右轮目标速度百分比，先夹紧到 -100..100。
//
// 若某个轮的目标方向发生反转（旧目标和新目标都非零且符号不同），
// 复位该轮 PID 和堵转计数：反转瞬间误差方向剧变，保留旧历史会产生
// 反向冲击；清零堵转计数则避免把正常的方向切换误判为堵转。
// 两轮目标都为 0 时调用 Reset，停车即清空全部状态（含锁存），
// 下一次起步不会因旧锁存而无法驱动。
func (s *SpeedController) SetTarget(left, right int16) {
	left = Clamp100(int32(left))
	right = Clamp100(int32(right))

	if s.targetL != 0 && left != 0 && (s.targetL > 0) != (left > 0) {
		s.pidL.Reset()
		s.stallL = 0
	}
	if s.targetR != 0 && right != 0 && (s.targetR > 0) != (right > 0) {
		s.pidR.Reset()
		s.stallR = 0
	}

	s.targetL = left
	s.targetR = right
	if left == 0 && right == 0 {
		s.Reset()
	}
}

// Targets 返回当前左右轮目标速度百分比。
func (s *SpeedController) Targets() (int16, int16) { return s.targetL, s.targetR }

// Speeds 返回最近一次 Update 校正方向后的实测脉冲数。
func (s *SpeedController) Speeds() (int32, int32) { return s.speedL, s.speedR }

// PWM 返回最近一次 Update 计算出的左右 PWM 百分比。
func (s *SpeedController) PWM() (int16, int16) { return s.pwmL, s.pwmR }

// Locked 返回是否处于堵转锁存。锁存后输出为 0，直到目标清零、
// 重新启用、更新 PID/量程或显式 Reset。
func (s *SpeedController) Locked() bool { return s.locked }

// Reset 清空目标、输出、实测速度、堵转计数、锁存和 PID 历史。
// 用于停车或模式切换，保证下一次 Update 从确定状态开始。
func (s *SpeedController) Reset() {
	s.targetL = 0
	s.targetR = 0
	s.pwmL = 0
	s.pwmR = 0
	s.speedL = 0
	s.speedR = 0
	s.stallL = 0
	s.stallR = 0
	s.locked = false
	s.pidL.Reset()
	s.pidR.Reset()
}

// Update 输入本周期左右编码器原始脉冲数，返回左右 PWM 百分比。
//
// 流程：
//  1. 编码器原值乘以 ±1 方向修正，统一成“正=前进”；
//  2. 未启用闭环时退化为开环：目标百分比直接作为 PWM（只做死区补偿）；
//  3. 已堵转锁存时两轮输出 0，直到 Reset/目标清零/重新配置；
//  4. 每轮独立执行 step；任一堵转计数超过 StallCycles 就锁存双轮，
//     这样单侧顶死时另一侧也不会继续硬推，避免打滑或烧电机。
func (s *SpeedController) Update(rawL, rawR int32) (int16, int16) {
	s.speedL = rawL * int32(s.cfg.EncoderSignL)
	s.speedR = rawR * int32(s.cfg.EncoderSignR)

	if !s.cfg.Enabled {
		s.pwmL = s.openLoop(s.targetL)
		s.pwmR = s.openLoop(s.targetR)
		return s.pwmL, s.pwmR
	}

	if s.locked {
		s.pwmL = 0
		s.pwmR = 0
		return 0, 0
	}

	s.pwmL = s.step(s.targetL, s.speedL, s.pidL, &s.stallL, s.pwmL, s.cfg.MaxPulsesL)
	s.pwmR = s.step(s.targetR, s.speedR, s.pidR, &s.stallR, s.pwmR, s.cfg.MaxPulsesR)

	if s.stallL > s.cfg.StallCycles || s.stallR > s.cfg.StallCycles {
		s.locked = true
		s.pwmL = 0
		s.pwmR = 0
	}
	return s.pwmL, s.pwmR
}

// openLoop 把目标百分比直接当作 PWM，并做死区补偿。
// 没有编码器反馈时只能靠标定好的“PWM 百分比 ≈ 速度百分比”关系驱动。
func (s *SpeedController) openLoop(target int16) int16 {
	out := Clamp100(int32(target))
	return s.applyDeadzone(int32(out))
}

// step 执行单轮一个周期的闭环计算，返回该轮 PWM。
//
// 算法：
//
//  1. 目标为 0：立即复位 PID 和堵转计数，输出 0。
//
//  2. setpoint = target% * maxPulses / 100：把百分比目标换算成
//     “本控制周期应有的编码器脉冲数”；maxPulses 是满速时每周期
//     （默认 50ms）的脉冲数，因此 50% 目标对应一半脉冲。
//
//  3. inc = PID.ComputeIncremental(setpoint, actual)：增量式 PID
//     计算 PWM 的修正增量（系数放大 1000 倍）：
//
//     Δu = Kp*(e-e1) + Ki*e + Kd*(e-2*e1+e2)
//
//     其中 e 为本周误差，e1/e2 为前两周误差。增量式不保存显式积分
//     累加器：积分作用隐含在“每个周期都计入 Ki*e”中，把 Δu 逐周期
//     累加就等价于对误差求和，因此不会出现积分累计失控（天然抗饱和）；
//     Kp 项差分后相当于对误差变化做阻尼，Kd 项的二阶差分进一步抑制
//     加速度突变。
//
//  4. out = target + inc/1000：前馈（目标百分比）+ 反馈修正。
//     这里把修正量叠加在固定前馈基准上，而不是累加到上一周期输出：
//     误差稳定后修正项不漂移，输出回到前馈值；Ki 项则提供与当前
//     误差成比例的稳态修正。
//
//  5. 斜率限制：本周期输出相对上一周期最多变化 ±SlewLimit，
//     限制电流冲击和机械抖动，相当于一个一阶低通。
//
//  6. 死区补偿：小非零输出抬到 MinPWM（见 applyDeadzone）。
//
//  7. 堵转检测：|out| >= StallPWM 但 |actual| 不足满速的 1/10
//     （maxPulses/10）连续超过 StallCycles 个周期，判定堵转并返回 0；
//     Update 随后锁存双轮。
func (s *SpeedController) step(target int16, actual int32, ctrl *pid.Controller, stall *int, prev int16, maxPulses int32) int16 {
	if target == 0 {
		ctrl.Reset()
		*stall = 0
		return 0
	}

	setpoint := int32(target) * maxPulses / 100
	inc := ctrl.ComputeIncremental(setpoint, actual)
	out := int32(target) + inc/1000
	out = int32(Clamp100(out))

	limit := int32(s.cfg.SlewLimit)
	if out > int32(prev)+limit {
		out = int32(prev) + limit
	}
	if out < int32(prev)-limit {
		out = int32(prev) - limit
	}
	out = int32(s.applyDeadzone(out))

	stallThreshold := maxPulses / 10
	if stallThreshold < 1 {
		stallThreshold = 1
	}
	if abs32(out) >= int32(s.cfg.StallPWM) && abs32(actual) < stallThreshold {
		*stall++
	} else {
		*stall = 0
	}
	if *stall > s.cfg.StallCycles {
		return 0
	}
	return int16(out)
}

// applyDeadzone 做电机死区补偿：
//   - 正的小输出（0<out<MinPWM）抬到 MinPWM；
//   - 负的小输出（-MinPWM<out<0）压到 -MinPWM；
//   - 0 和已达到死区以上的值保持不变。
//
// 死区来自电机静摩擦和驱动压降：PWM 太小时电机不转，闭环会误以为
// “给了输出没反应”而继续加大修正；先把小幅输出抬过死区，能让反馈
// 尽早生效，也保证低速时轮子能真正转动。
func (s *SpeedController) applyDeadzone(out int32) int16 {
	if out > 0 && out < int32(s.cfg.MinPWM) {
		out = int32(s.cfg.MinPWM)
	}
	if out < 0 && out > -int32(s.cfg.MinPWM) {
		out = -int32(s.cfg.MinPWM)
	}
	return Clamp100(out)
}

// abs32 返回 int32 的绝对值。仅用于 StallPWM 等小范围正数比较，
// 不处理 math.MinInt32 的溢出边界。
func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}
