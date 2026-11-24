// Package car 是双车共用的薄控制核心（武装/模式/混控/循迹/速度环）。
// 不 import machine；主机可 go test。最终输出必经 ApplySafety。
package car

// ---- from types.go ----
// Package control 是 AkeMan 与 Arcade 共用的纯控制核心。
//
// 输入是与硬件无关的一帧快照 Inputs（PS2、五路循迹、IR、声呐、IMU、编码器、
// 上位机命令），时间由调用方以毫秒注入；输出是 DriveFrame（油门/转向/左右
// 轮速/舵机角/标志），执行器量纲统一为 [-100,100]。
// 本包不 import machine、driver 或 time，必须保持可在主机上单元测试。
// 关键不变量：任何模式输出都必须经过 ApplySafety 最终门控；模式切换一律
// disarm；安全状态优先级为 FAILSAFE > READY > DISARMED。

// Mode 是顶层运行模式。
type Mode uint8

const (
	// ModeManual 手动：PS2 直接驾驶，前向 IR 只限制前进速度。
	ModeManual Mode = iota
	// ModeTracker 循迹：五路传感器误差 + PID 转向。
	ModeTracker
	// ModeAuto 自动避障：定速巡航 + 非阻塞扫描避障 FSM（需 AllowAuto）。
	ModeAuto
	// ModeLink 上位机接管：只接受 Host 的 DriveSet/WheelSet（需 AllowLink）。
	ModeLink
)

// ChassisKind 选择该车的驱动混控方式。
type ChassisKind uint8

const (
	// ChassisAckermann 阿克曼式：外侧轮保持油门，内侧轮按转向比例减速。
	ChassisAckermann ChassisKind = iota
	// ChassisArcade 差速式：left=throttle+turn，right=throttle-turn。
	ChassisArcade
)

// LineOrder 描述 Tracking1 在五路阵列中的物理位置。
type LineOrder uint8

const (
	// LineTracking1Leftmost Tracking1 在最左，权重从左到右为正方向。
	LineTracking1Leftmost LineOrder = iota
	// LineTracking1Rightmost Tracking1 在最右，权重整体取反以保持“正=线在右”。
	LineTracking1Rightmost
)

// LostLinePolicy 决定丢线后的行为。
type LostLinePolicy uint8

const (
	// LostLineSearchThenStop 沿最后方向搜索，超过 TrackerLostLineMs 后停车。
	LostLineSearchThenStop LostLinePolicy = iota
	// LostLineContinue 一直沿最后方向搜索，不停车。
	LostLineContinue
	// LostLineStop 一丢线就停车。
	LostLineStop
)

// AvoidTurnMode 选择自动避障转向的执行方式。
type AvoidTurnMode uint8

const (
	// AvoidTurnTank 坦克转向：左右轮反向等速，舵机保持中位。
	AvoidTurnTank AvoidTurnMode = iota
	// AvoidTurnArc 弧线转向：前轮打角 + 阿克曼混控前进。
	AvoidTurnArc
)

// FailsafeReason 记录停车/失联的原因，供显示与上位机诊断。
type FailsafeReason uint8

const (
	// FailsafeNone 无故障。
	FailsafeNone FailsafeReason = iota
	// FailsafeDisarmed 操作员经 Stop 原语锁存（PS2 SELECT 或上位机 Stop）；
	// 上电未武装是 Failsafe=false/Reason=None，不在本状态。
	FailsafeDisarmed
	// FailsafePS2Lost PS2 连续读取失败（曾成功连接过才锁存）。
	FailsafePS2Lost
	// FailsafeLinkLost Link 模式下上位机超时。
	FailsafeLinkLost
	// FailsafeModeChange SetMode 收到越界模式号（>ModeLink）并回退 Manual 时锁存。
	FailsafeModeChange
	// FailsafeProtocol 上位机协议错误（预留给 comm 层；control 当前不设置）。
	FailsafeProtocol
	// FailsafeStall 编码器闭环检测到堵转：PWM 持续偏高但轮子没有脉冲。
	// 由 control.Update 在 SpeedState 锁存后设置，并立即撤销武装；只有
	// START/SetReady(true) 能清除。
	FailsafeStall
)

// ServoConfig 保存转向舵机的脉宽标定，单位全部为 ns。
// MinPulseNs/MaxPulseNs 是机械端点，MidPulseNs 是中位，TrimNs 只平移中位
// （中位 = MidPulseNs + TrimNs），不改变两端点。
type ServoConfig struct {
	MinPulseNs int32 // 左端点脉宽（ns）
	MidPulseNs int32 // 中位脉宽（ns）
	MaxPulseNs int32 // 右端点脉宽（ns）
	TrimNs     int32 // 中位微调（ns）
}

// Config 是每辆车的调参集合，由各固件 config.go 提供；control 包不猜默认值。
// 零值配置只适合测试：阈值为 0 时声呐条件永不触发（IR 仍可触发），
// 超时为 0 时对应 FSM 阶段会立刻推进。
type Config struct {
	DefaultMode      Mode        // 上电初始模式
	Chassis          ChassisKind // 驱动混控方式
	AllowAuto        bool        // 是否允许进入 Auto
	AllowLink        bool        // 是否允许进入 Link
	HasSteeringServo bool        // 是否有转向舵机
	HasIMU           bool        // 是否有 MPU6050

	MaxLevel        int16 // 手动/循迹/巡航的最大速度档 [0,100]
	SteeringGainPct int16 // 手动转向增益百分比
	Servo           ServoConfig
	IRThrottleLimit int16 // IR 触发时的前进限速 [0,100]

	ObstacleDistThresholdMM   int32 // 避障触发距离阈值（mm），等于阈值仍可通行
	SonarValidWindowMs        int64 // 声呐读数有效期（ms），由调用方判定
	ScanSettleMs              int64 // 扫描舵机到位后的稳定时间（ms）
	AvoidCooldownMs           int64 // 避障结束后的冷却（ms）
	AvoidPrefer45HysteresisMM int32 // 90° 扇区优先时允许 45° 落后的容差（mm）
	AvoidTurnMode             AvoidTurnMode
	TankTurnSpeedPct          int16 // 坦克转向轮速幅值
	ArcTurnThrottlePct        int16 // 弧线转向的巡航油门
	Turn45TimeoutMs           int64 // 45° 转向时间兜底（ms）
	Turn90TimeoutMs           int64 // 90° 转向时间兜底（ms）
	Turn180TimeoutMs          int64 // 180° 转向时间兜底（ms）
	TurnToleranceCentiDeg     int32 // 到达判据容差（0.01°）
	YawSign                   int32 // +1/-1 对齐 yaw 与转向方向；0 关闭 yaw 判据

	TrackerKp          int32 // 循迹 PID 比例增益，×1000
	TrackerKi          int32 // 积分增益，×1000
	TrackerKd          int32 // 微分增益，×1000
	TrackerMaxIntegral int32 // 积分项绝对值限幅
	TrackerLostLineMs  int64 // 丢线后允许搜索的时长（ms）
	LostLinePolicy     LostLinePolicy
	LineOrder          LineOrder

	// Speed 是编码器闭环速度环的标定。零值关闭闭环（Enabled=false），
	// 其余量在 NewSpeedState 中归一化；两车 config.go 显式给出标定值。
	Speed SpeedConfig

	StopOnLinkLoss bool  // PS2 掉线锁存时是否额外 disarm；Link 超时总是 disarm
	LinkTimeoutMs  int64 // Link 无格式正确驾驶帧的超时（ms）；<=0 时使用默认 500ms
}

// Safety 是锁存式安全门。Armed 表示操作员意图；Failsafe 锁存一个停车原因。
// START/SetReady(true) 清除全部锁存并武装；进入 Link 只清除 PS2Lost 但不武装；
// PS2 恢复只清除 PS2Lost，且不会自动重新武装。
type Safety struct {
	Armed    bool           // 操作员已武装
	Failsafe bool           // 有锁存的故障/停车原因
	Reason   FailsafeReason // 锁存原因
	PS2OK    bool           // 最近一次 PS2 读取是否成功
	HostOK   bool           // Link 模式下上位机是否在线
}

// PS2Input 是一帧 PS2 接收机采样。Buttons 是当前按下的按钮，Pressed 是自
// 上一帧以来新按下的按钮，二者都是逻辑高有效的掩码，使用 Btn* 常量。
// Pressed 是边沿数据，必须是单 tick 脉冲：硬件层在未读到新帧的 tick 上清零。
//
// 摇杆值已归一化：RY 前向为正（硬件层已反转原始 Y 轴），LX 右向为正，
// 名义范围 [-100,100]。手动模式下 LY 驱动声呐舵机。
type PS2Input struct {
	Attempted bool   // 本 tick 是否尝试读取
	Present   bool   // 是否读到有效帧
	LX, LY    int16  // 左摇杆，右正/前正
	RX, RY    int16  // 右摇杆，右正/前正
	Buttons   uint16 // 当前按下的按钮掩码
	Pressed   uint16 // 本 tick 新按下的按钮（单 tick 脉冲）
}

// HostInput 是 UART Link 收到的最新驾驶命令。Link 模式下 comm 处理器锁存
// 最后一条被接受的 Drive/Wheel 命令并每 tick 重放，因此 DriveSet/WheelSet
// 可能描述的是锁存命令，而非本 tick 新收到的帧。
type HostInput struct {
	DriveSet    bool  // 有油门/转向命令
	Throttle    int16 // 油门 [-100,100]
	Turn        int16 // 转向 [-100,100]
	WheelSet    bool  // 有直接轮速命令（优先于 DriveSet）
	Left, Right int16 // 左右轮速 [-100,100]
	LastDriveMs int64 // 最近一次格式正确的驾驶帧时间戳（ms，含被权限拒绝的帧）
}

// Inputs 是一个 10ms 控制 tick 的完整、硬件无关快照。
type Inputs struct {
	NowMs int64 // 快照时间戳；Update 使用显式 nowMs 参数，此字段供仅携带快照的调用方
	// SuppressStart 由应用层置位：本拍同一批命令含被接受的 Host Stop 时，
	// 本 tick 的 START 不得重新武装，保证停车是该拍最终语义。
	SuppressStart bool
	PS2           PS2Input
	IRLeft        bool    // 左前 IR 见障碍
	IRRight       bool    // 右前 IR 见障碍
	Line          [5]bool // 五路循迹，true=压线（低有效取反由应用层采样时完成）
	SonarMM       int32   // 声呐距离（mm）
	SonarValid    bool    // 声呐读数是否在有效窗口内
	YawCentiDeg   int32   // 偏航角（0.01°）
	IMUOK         bool    // IMU 数据是否有效
	EncLeft       int32   // 左编码器速度（counts/s，遥测/显示用）
	EncRight      int32   // 右编码器速度（counts/s，遥测/显示用）
	// EncDeltaL/R 是最近一个 50ms 速度环周期的原始正交增量（4 倍频边沿数），
	// 供闭环速度环使用；EncoderSign 在控制层统一修正方向。
	EncDeltaL int32
	EncDeltaR int32
	// EncValid 只在硬件真正读取编码器增量的 tick 为真（每 5 个 10ms tick，
	// 即 50ms）。速度环只在 EncValid 时推进，其余 tick 保持上周期 PWM。
	EncValid bool
	Host     HostInput // Link 命令
}

// FrameFlags 为 DriveFrame 附加显示/遥测信息。
type FrameFlags uint8

const (
	// FlagAvoiding 避障 FSM 处于非 Idle 相位（本 tick 由 FSM 接管）。
	FlagAvoiding FrameFlags = 1 << iota
	// FlagLineActive 循迹传感器当前看到线。
	FlagLineActive
	// FlagObstacle IR 或声呐报告障碍。
	FlagObstacle
	// FlagModeChanged 本 tick 发生了模式切换。
	FlagModeChanged
	// FlagStopped 本 tick 的 SELECT 触发了 Stop；重复 SELECT（已 disarm）仍置位，
	// 应用层据此在每个 SELECT tick 清除主机舵机覆盖。
	FlagStopped
)

// DriveFrame 是一个控制 tick 的硬件无关输出。
// Throttle/Turn 是驾驶意图；Left/Right 是最终轮速目标；PWML/PWMR 是速度环
// 处理后的电机占空比，硬件层只按 PWM 驱动 TB6612。
type DriveFrame struct {
	Mode       Mode       // 本 tick 生效的模式
	Throttle   int16      // 油门意图 [-100,100]
	Turn       int16      // 转向意图 [-100,100]
	Left       int16      // 左轮速度目标 [-100,100]
	Right      int16      // 右轮速度目标 [-100,100]
	PWML       int16      // 左轮最终 PWM [-100,100]；闭环关闭时等于 Left
	PWMR       int16      // 右轮最终 PWM [-100,100]；闭环关闭时等于 Right
	Steering   int16      // 转向舵机指令 [-100,100]
	SonarAngle int16      // 声呐舵机角度 [0,180]；-1 表示保持不动（仅 Link）
	Flags      FrameFlags // 显示/遥测标志
}

// LineState 是循迹器跨 tick 的记忆。
type LineState struct {
	LastError   int32 // 最近一次有效误差，丢线时用于保持搜索方向
	LostSinceMs int64 // 开始丢线的时间戳（ms）
	Lost        bool  // 当前是否处于丢线状态
	Active      bool  // 当前是否看到线
}

// AvoidPhase 是自动避障 FSM 的相位。
type AvoidPhase uint8

const (
	// AvoidIdle 空闲：按 CruiseThrottle 巡航，等待触发。
	AvoidIdle AvoidPhase = iota
	// AvoidStopping 刹车 100ms，等车身停稳再扫描。
	AvoidStopping
	// AvoidScanSet 设置扫描角并进入稳定计时。
	AvoidScanSet
	// AvoidScanSettle 等待舵机到位 ScanSettleMs。
	AvoidScanSettle
	// AvoidScanSample 记录当前扇区距离并推进索引。
	AvoidScanSample
	// AvoidChoose 融合 IR、选择方向并设定转向目标。
	AvoidChoose
	// AvoidTurn 执行转向，直到 yaw 到达或超时。
	AvoidTurn
	// AvoidCooldown 转向后冷却，避免立即再次触发。
	AvoidCooldown
)

// AvoidState 是避障 FSM 跨 tick 的记忆。
type AvoidState struct {
	Phase           AvoidPhase // 当前相位
	AngleIndex      int        // 当前扫描扇区索引 0..3
	Dists           [4]int32   // 四个扫描扇区的距离（mm），无效读数记 999
	TurnLeft        bool       // 本次转向方向
	TargetCentiDeg  int32      // 转向目标角（0.01°）
	TurnTimeoutMs   int64      // 本次转向的时间兜底（ms）
	PhaseStartMs    int64      // 当前相位开始时间（ms）
	StartYaw        int32      // 转向起始 yaw（0.01°）
	CooldownStartMs int64      // 冷却开始时间（ms）
}

// State 是控制器的完整状态。Safety 内嵌，调用方可直接使用 st.Armed、
// st.Failsafe。
type State struct {
	Mode  Mode  // 当前模式
	Level int16 // 速度档 [0,MaxLevel]
	Safety
	PID              PID        // 循迹 PID 状态
	Line             LineState  // 循迹记忆
	Avoid            AvoidState // 避障 FSM 记忆
	Speed            SpeedState // 编码器闭环速度环
	PS2FailCount     uint8      // 连续 PS2 读取失败次数
	PS2EverConnected bool       // PS2 是否成功读过帧（区分“未接”与“掉线”）
	TelemetryEnabled bool       // 是否发送遥测
	LinkStartMs      int64      // 进入 Link 的时间戳（ms）
}

// NewState 构造初始控制器状态：未武装、速度档 0、避障 Idle、遥测开启，
// 并按 cfg 装载循迹 PID 与速度环标定。
func NewState(cfg Config) State {
	return State{
		Mode:             cfg.DefaultMode,
		PID:              NewPID(cfg.TrackerKp, cfg.TrackerKi, cfg.TrackerKd, cfg.TrackerMaxIntegral),
		Speed:            NewSpeedState(cfg.Speed),
		TelemetryEnabled: true,
	}
}

// HostPermission 是上位机命令所需的权限级别，按数值递增。
type HostPermission uint8

const (
	// PermRead 读取状态/遥测，总是允许。
	PermRead HostPermission = iota
	// PermStop 停车/急停，总是允许。
	PermStop
	// PermTune 调参与执行器测试，仅未武装或 Link 模式允许。
	PermTune
	// PermDrive 驾驶命令，仅 Link 模式允许（且还需已武装）。
	PermDrive
)

// ---- from math.go ----
// 本文件负责执行器数学：限幅、三种混控和转向舵机脉宽映射。
// 输入/输出油门与轮速均为 [-100,100]；舵机脉宽统一为 ns。
// 中间量用 int32/int64，避免增益相乘在 16 位上溢出。

// Clamp100 将任意 int32 夹到执行器范围 [-100,100] 并转成 int16。
func Clamp100(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}

// ArcadeMix 为差速（滑移转向）底盘混合油门与转向：
// left = throttle + turn，right = throttle - turn。
// 若任一侧绝对值超过 100，则两侧按最大绝对值等比缩放到 100，保持转弯比例
// 而不是只截断一侧（例：50/100 -> 100/-33）。
func ArcadeMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	l := t + u
	r := t - u

	// max 取 |l|、|r| 的较大者，作为缩放分母。
	max := l
	if max < 0 {
		max = -max
	}
	if r > max {
		max = r
	} else if -r > max {
		max = -r
	}
	if max > 100 {
		l = l * 100 / max
		r = r * 100 / max
	}
	return Clamp100(l), Clamp100(r)
}

// AckermannMix 为阿克曼底盘混控：外侧轮保持油门，内侧轮按转向比例减速。
// turn > 0 为右转（右轮内侧）：left=t，right=t*(100-u)/100；
// turn < 0 为左转（左轮内侧）：left=t*(100+u)/100，right=t。
// 反转时 t 为负，公式按幅值同样成立（内轮绝对值更小）。
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := int32(Clamp100(int32(throttle)))
	u := int32(Clamp100(int32(turn)))
	var l, r int32
	switch {
	case u > 0:
		l = t
		r = t * (100 - u) / 100
	case u < 0:
		l = t * (100 + u) / 100
		r = t
	default:
		l = t
		r = t
	}
	return Clamp100(l), Clamp100(r)
}

// TankMix 返回原地旋转的反向轮速：turnLeft 时 left=-speed、right=+speed，
// 否则相反。使用期间转向舵机应保持中位。
func TankMix(speed int16, turnLeft bool) (left, right int16) {
	s := int32(Clamp100(int32(speed)))
	if turnLeft {
		return Clamp100(-s), Clamp100(s)
	}
	return Clamp100(s), Clamp100(-s)
}

// TurnPulseNs 把转向量 turn [-100,100] 映射为舵机脉宽（ns）。
// 中位取 MidPulseNs+TrimNs；负向线性插值到 MinPulseNs，正向插值到
// MaxPulseNs，公式：
//
//	t<0: center + t*(center-MinPulseNs)/100
//	t>0: center + t*(MaxPulseNs-center)/100
//
// 最后再夹到 [MinPulseNs,MaxPulseNs]，保证 Trim 再大也不会越过机械端点。
func TurnPulseNs(turn int16, cfg ServoConfig) int32 {
	t := int64(Clamp100(int32(turn)))
	center := int64(cfg.MidPulseNs) + int64(cfg.TrimNs)

	var pulse int64
	switch {
	case t < 0:
		pulse = center + t*(center-int64(cfg.MinPulseNs))/100
	case t > 0:
		pulse = center + t*(int64(cfg.MaxPulseNs)-center)/100
	default:
		pulse = center
	}

	if pulse < int64(cfg.MinPulseNs) {
		pulse = int64(cfg.MinPulseNs)
	}
	if pulse > int64(cfg.MaxPulseNs) {
		pulse = int64(cfg.MaxPulseNs)
	}
	return int32(pulse)
}

// ---- from pid.go ----
// 本文件是整数 PID：u = Kp·e + Ki·Σe + Kd·(e-e_prev)。
// 增益约定 ×1000，输出同样 ×1000，调用方除回 1000；积分项按绝对值限幅
// 做抗饱和。控制器无时间步长参数，默认按固定 tick 调用。

// PID 是带积分抗饱和的整数 PID 控制器。
// 增益按约定 ×1000：ComputeError 的输出也按同样比例缩放。
type PID struct {
	// Kp、Ki、Kd 是 PID 系数（×1000）。
	Kp, Ki, Kd int32

	integral    int32 // 误差累加和 Σe
	maxIntegral int32 // 积分项绝对值限幅
	prevError   int32 // 上一次 ComputeError 的误差
}

// NewPID 构造 PID 控制器。增益 ×1000；maxIntegral 是积分累加和的绝对值
// 上限（抗饱和）。
func NewPID(kp, ki, kd, maxIntegral int32) PID {
	return PID{
		Kp:          kp,
		Ki:          ki,
		Kd:          kd,
		maxIntegral: maxIntegral,
	}
}

// SetPID 更新增益并清空积分与上次误差历史。
func SetPID(p *PID, kp, ki, kd int32) {
	p.Kp = kp
	p.Ki = ki
	p.Kd = kd
	p.Reset()
}

// Reset 清空积分和上次误差，不改变增益。模式切换/进入 Link 时调用。
func (p *PID) Reset() {
	p.integral = 0
	p.prevError = 0
}

// ComputeError 对已算好的误差执行一步 PID（调用方已完成 target-current，
// 正误差对应正修正）。返回值为 Kp·e + Ki·Σe + Kd·(e-e_prev)，整体 ×1000。
// 每步先把误差累加进积分，再夹到 ±maxIntegral，防止积分饱和。
func (p *PID) ComputeError(err int32) int32 {
	p.integral += err
	if p.integral > p.maxIntegral {
		p.integral = p.maxIntegral
	} else if p.integral < -p.maxIntegral {
		p.integral = -p.maxIntegral
	}

	derivative := err - p.prevError
	p.prevError = err

	return p.Kp*err + p.Ki*p.integral + p.Kd*derivative
}

// ---- from line.go ----
// 本文件把五路循迹采样转成转向误差，并维护丢线记忆。
// 误差量纲与转向一致：正=线在右；单路权重 [-200,-100,0,100,200]；
// 丢线时保持上次误差符号并用 ±300 继续朝该方向搜索。
// 输入 pins 已是逻辑有效（true=压线），低有效取反由应用层采样时完成。

// lineWeights 把传感器下标 0..4（左到右）映射为误差权重；
// 正值表示线在右侧。Tracking1 在最右时由 LineError 整体取反。
var lineWeights = [5]int32{-200, -100, 0, 100, 200}

// lostLineError 是丢线后继续搜索时的误差幅值，方向沿用上次有效误差的符号。
const lostLineError int32 = 300

// lineSensorActive 报告五路采样中是否有任一路看到线。用于与模式无关地
// 刷新 LineState.Active（状态/遥测的在线位）。
func lineSensorActive(pins [5]bool) bool {
	for _, on := range pins {
		if on {
			return true
		}
	}
	return false
}

// LineError 把五路采样转换成循迹误差。pins[i] 为 true 表示第 i 路看到线
// （低有效取反在应用层采样时完成），因此这里不做任何取反。多路同时有效时
// 取权重平均；同时返回有效路数，便于区分“线在中间”（err 0, active 1）与
// “完全丢线”（active 0）。
func LineError(pins [5]bool, order LineOrder) (err int32, active int) {
	var sum int32
	var count int32
	for i := range pins {
		if !pins[i] {
			continue
		}
		w := lineWeights[i]
		// 传感器顺序镜像时权重取反，保持正误差始终表示线在右侧。
		if order == LineTracking1Rightmost {
			w = -w
		}
		sum += w
		count++
	}
	if count == 0 {
		return 0, 0
	}
	return sum / count, int(count)
}

// UpdateLine 用一帧采样更新循迹器记忆。看到线时返回实测误差并清除丢线
// 状态；丢线后保持上次误差的符号，向外扩大为 ±lostLineError 继续搜索，
// 同时返回已丢线时长（ms），供调用方应用 LostLinePolicy。
// 上次误差恰为 0 时没有方向信息，丢线误差保持 0。
func UpdateLine(st *LineState, pins [5]bool, order LineOrder, nowMs int64) (err int32, active bool, lostMs int64) {
	e, n := LineError(pins, order)
	if n > 0 {
		st.LastError = e
		st.Lost = false
		st.LostSinceMs = 0
		st.Active = true
		return e, true, 0
	}

	// 只记录第一次丢线的时刻，后续 tick 保持同一计时起点。
	if !st.Lost {
		st.Lost = true
		st.LostSinceMs = nowMs
	}
	st.Active = false

	switch {
	case st.LastError > 0:
		e = lostLineError
	case st.LastError < 0:
		e = -lostLineError
	default:
		e = 0
	}

	lost := nowMs - st.LostSinceMs
	// 时间戳回绕或乱序时不让负的丢线时长传播出去。
	if lost < 0 {
		lost = 0
	}
	return e, false, lost
}

// ---- from manual.go ----
// 本文件实现手动模式映射：
// 油门 = RY * level / 100，转向 = LX * SteeringGainPct / 100，
// 前向 IR 触发时只把油门限制到 IRThrottleLimit（默认 30），倒车不受限；
// LY 映射声呐舵机 0..180°（LY=0 时正前方 90°）。

// updateManual 执行一个手动 tick。油门按操作员速度档缩放，转向不缩放：
// 转向权限只由 SteeringGainPct 决定，因此慢速也能打满舵。PS2Input.RY 必须
// 已经前向为正（硬件层完成旧 GetStick 的反转），LX 右向为正。左摇杆 Y 轴
// 驱动声呐舵机。
func updateManual(st *State, in Inputs, cfg Config) DriveFrame {
	throttle := int32(in.PS2.RY) * int32(st.Level) / 100
	turn := int32(in.PS2.LX) * int32(cfg.SteeringGainPct) / 100

	f := DriveFrame{SonarAngle: sonarAngleFromStick(in.PS2.LY)}
	if in.IRLeft || in.IRRight {
		f.Flags |= FlagObstacle
		// 前向 IR 只限制前进速度，允许倒车驶离。
		if throttle > int32(cfg.IRThrottleLimit) {
			throttle = int32(cfg.IRThrottleLimit)
		}
	}

	f.Throttle = Clamp100(throttle)
	f.Turn = Clamp100(turn)
	f.Steering = f.Turn
	f.Left, f.Right = mixWheels(cfg.Chassis, f.Throttle, f.Turn)
	return f
}

// sonarAngleFromStick 把 LY 摇杆 [-100,100] 映射为声呐舵机角 [0,180]，
// 公式 angle=(ly+100)*180/200：0 摇杆对应正前方 90°。
// PS2 驱动报出的 ±90 范围对应 9..171，与旧 SetFromStick 的脉宽跨度一致。
func sonarAngleFromStick(ly int16) int16 {
	angle := (int32(ly) + 100) * 180 / 200
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return int16(angle)
}

// ---- from link.go ----
// 本文件实现 Link 模式的输出：只读取 Host 的 DriveSet/WheelSet，
// 命令锁存与超时判定由 comm 层负责；没有驾驶命令时运动输出全零。
// SonarAngle=-1 表示“舵机保持不动”，上位机用显式舵机命令控制它。

// updateLink 执行一个 Link tick。上位机拥有车辆，命令要么是直接轮速对，
// 要么是油门/转向对（按底盘混控）。没有驾驶命令时运动输出为零（链路存活
// 由 Host.LastDriveMs 表示，UpdateSafety 已提前检查）。SonarAngle -1 表示
// 保持舵机不动：上位机通过显式舵机命令移动它，驾驶命令从不带舵机角。
func updateLink(in Inputs, cfg Config) DriveFrame {
	f := DriveFrame{SonarAngle: -1}
	h := in.Host
	switch {
	case h.WheelSet:
		// 直接轮速优先：WheelSet 与 DriveSet 同时置位时不再混控。
		f.Left = Clamp100(int32(h.Left))
		f.Right = Clamp100(int32(h.Right))
	case h.DriveSet:
		f.Throttle = Clamp100(int32(h.Throttle))
		f.Turn = Clamp100(int32(h.Turn))
		f.Steering = f.Turn
		f.Left, f.Right = mixWheels(cfg.Chassis, f.Throttle, f.Turn)
	}
	return f
}

// ---- from tracker.go ----
// 本文件把循迹误差转成转向命令：PID 输出先除回 1000，
// 再按速度档限制转向权限：上限 = clamp(level*2, 30, 100)。
// level 越高转弯权限越大，但下限 30 保证慢速也能回线。

// TrackerTurn 将循迹误差转为转向命令 [-100,100]。
// PID 输出按 ×1000 约定计算后除以 1000；转向权限随速度增长（level*2），
// 但被限制在 [30,100]，最后把输出夹到 ±maxTurn。两车算法一致，无需 cfg。
func TrackerTurn(err int32, level int16, pid *PID) int16 {
	raw := pid.ComputeError(err) / 1000

	maxTurn := int32(level) * 2
	if maxTurn < 30 {
		maxTurn = 30
	}
	if maxTurn > 100 {
		maxTurn = 100
	}

	if raw > maxTurn {
		raw = maxTurn
	} else if raw < -maxTurn {
		raw = -maxTurn
	}
	return int16(raw)
}

// ---- from safety.go ----
// 本文件是安全状态机与最终执行器门控。
// 安全优先级：FAILSAFE（锁存故障）> READY（Armed 且无故障）> DISARMED。
// PS2 连续 3 次读取失败（≈150ms，按 50ms 读取节拍）锁存 PS2Lost；
// Link 超过 LinkTimeoutMs（配置 <=0 时用默认 500ms）没有驾驶命令锁存
// LinkLost 并退回 Manual；Stop 锁存 FailsafeDisarmed。锁存只能显式清除：
// START/SetReady(true) 清除并武装，进入 Link 只清 PS2Lost 但不武装，
// PS2 恢复只清 PS2Lost。

const (
	// ps2FailLimit 是判定“已工作过的接收机掉线”所需的连续失败次数
	// （50ms 读取节拍下约 150ms）。
	ps2FailLimit = 3
	// sonarCenterDeg 是声呐舵机安全回中的角度（正前方 90°）。
	sonarCenterDeg int16 = 90
	// defaultLinkTimeoutMs 是 cfg.LinkTimeoutMs<=0 时使用的链路超时，
	// 防止误配置把超时判定关成 fail-open。
	defaultLinkTimeoutMs int64 = 500
)

// UpdateSafety 推进一个 tick 的安全状态机。
//
// Link 模式完全忽略 PS2：上位机是唯一控制源，允许无手柄驾驶。链路丢失判据
// 是 nowMs 减去 max(最近驾驶命令时间, 进入 Link 时间) 超过 LinkTimeoutMs
// （<=0 时回退到 defaultLinkTimeoutMs=500，超时永不关闭）；超时后 disarm、
// 锁存 LinkLost、退回 Manual 并清空各模式控制器，方便重新进入时从干净状态
// 开始。PS2 丢失在 Link 中只影响 PS2OK 在线位，不触发 failsafe。
//
// 非 Link 模式只统计真正尝试过的 PS2 读取。成功读取会清零失败计数、只清除
// PS2Lost 这一种锁存（从不自动重新武装），并标记“曾经连接过”。曾经连上过
// 的接收机连续 3 次失败会锁存 FailsafePS2Lost；StopOnLinkLoss（默认）同时
// disarm。从未读到帧的接收机视为“未连接”，上电时不构成故障。
func UpdateSafety(st *State, in Inputs, cfg Config, nowMs int64) {
	if st.Mode == ModeLink {
		// PS2 在 Link 中不是控制源：只刷新在线位供状态/遥测显示，
		// 不累计失败次数、不触发 PS2Lost。
		st.PS2OK = in.PS2.Present

		last := in.Host.LastDriveMs
		// 进入 Link 的时刻也算一次“心跳”，否则刚进入就可能立刻超时。
		if st.LinkStartMs > last {
			last = st.LinkStartMs
		}
		timeout := cfg.LinkTimeoutMs
		if timeout <= 0 {
			timeout = defaultLinkTimeoutMs
		}
		if nowMs-last > timeout {
			st.HostOK = false
			st.Armed = false
			st.Failsafe = true
			st.Reason = FailsafeLinkLost
			// 上位机已失去控制权：退出 Link 并复位各模式控制器，
			// 使重新进入 Link 时从干净状态开始。
			st.Mode = ModeManual
			st.LinkStartMs = 0
			st.PID.Reset()
			st.Line = LineState{}
			st.Avoid = AvoidState{}
			st.Speed.Reset()
			return
		}
		st.HostOK = true
		return
	}

	// 本 tick 没有尝试读取 PS2 时，无法判断在线状态，保持计数不变。
	if !in.PS2.Attempted {
		return
	}

	if in.PS2.Present {
		st.PS2EverConnected = true
		st.PS2OK = true
		st.PS2FailCount = 0
		// 只清除 PS2 掉线锁存；其他原因（Stop、协议错误等）必须保留。
		if st.Failsafe && st.Reason == FailsafePS2Lost {
			st.Failsafe = false
			st.Reason = FailsafeNone
		}
		return
	}

	// 计数封顶，避免长时间掉线后 uint8 回绕。
	if st.PS2FailCount < ps2FailLimit {
		st.PS2FailCount++
	}
	if st.PS2EverConnected && st.PS2FailCount >= ps2FailLimit {
		st.PS2OK = false
		st.Failsafe = true
		st.Reason = FailsafePS2Lost
		if cfg.StopOnLinkLoss {
			st.Armed = false
		}
	}
}

// Stop 是急停原语：总是 disarm 并锁存 FailsafeDisarmed，且不改模式，因此
// Link 中的上位机 Stop 仍保持链路，并重启链路丢失计时，给主机时间重新武装。
// 非 Link 的武装路径是 PS2 START；Link 的武装路径是主机 SetReady(true)
// （Link 中 START 被忽略）。PS2 SELECT 在本函数之后还会 SetMode(Manual)，
// 退出 Link 后回到非 Link 的 START 路径。
func Stop(st *State, nowMs int64) {
	st.Armed = false
	st.Failsafe = true
	st.Reason = FailsafeDisarmed
	// 停车立即清空速度环目标/误差/锁存，保证下一次武装从零开始。
	st.Speed.Reset()
	if st.Mode == ModeLink {
		st.LinkStartMs = nowMs
		st.HostOK = true
	}
}

// SetMode 切换运行模式，并执行所有切换共有的安全复位：disarm、清空循迹
// PID 历史、复位循迹/避障记忆。越界模式号（>ModeLink）回退 Manual 并锁存
// FailsafeModeChange；合法但该车不支持的模式（AllowAuto/AllowLink=false）
// 只回退 Manual，不额外锁存。进入 Link 只清除 PS2Lost 并开始链路宽限窗口，
// Disarmed/LinkLost/Protocol 等锁存保留；进入 Link 仍保持 disarm，直到
// 上位机发送 SetReady(true)。离开 Link 总是保持 disarm 并清 HostOK。
func SetMode(st *State, cfg Config, mode Mode, nowMs int64) {
	invalid := mode > ModeLink
	if invalid ||
		(mode == ModeAuto && !cfg.AllowAuto) ||
		(mode == ModeLink && !cfg.AllowLink) {
		mode = ModeManual
	}

	wasLink := st.Mode == ModeLink
	enteringLink := mode == ModeLink

	st.Mode = mode
	st.Armed = false
	st.PID.Reset()
	st.Line = LineState{}
	st.Avoid = AvoidState{}
	st.Speed.Reset()

	switch {
	case enteringLink:
		st.PS2FailCount = 0
		// 只清除 PS2 掉线锁存；Stop 的 Disarmed、链路超时的 LinkLost、
		// 协议错误都必须保留，进入 Link 不能成为清故障的旁路。
		if st.Failsafe && st.Reason == FailsafePS2Lost {
			st.Failsafe = false
			st.Reason = FailsafeNone
		}
		st.LinkStartMs = nowMs
		st.HostOK = true
	case wasLink:
		st.HostOK = false
		st.LinkStartMs = 0
	}

	if invalid {
		st.Failsafe = true
		st.Reason = FailsafeModeChange
	}
}

// HostAllows 判断上位机能否执行某权限级别的命令（设计 §10.4）。
// 读取与停车总是允许；调参/执行器测试只在未武装或 Link 模式下允许；
// 驾驶只允许在 Link 模式，且命令处理器还要求车辆已武装。
func HostAllows(st *State, p HostPermission) bool {
	switch p {
	case PermRead, PermStop:
		return true
	case PermTune:
		return !st.Armed || st.Mode == ModeLink
	case PermDrive:
		return st.Mode == ModeLink
	default:
		return false
	}
}

// ApplySafety 是最终执行器门控。只有已武装且无锁存故障时原样放行；否则
// 清零全部运动输出（油门、转向、轮速目标、速度环 PWM、舵机转向）并把声呐
// 舵机送回中位。Mode 与 Flags 保留，便于显示本 tick 实际所处的模式，并让
// FlagStopped 等事件标志穿过门控到达应用层。
func ApplySafety(st *State, f DriveFrame) DriveFrame {
	if st.Armed && !st.Failsafe {
		return f
	}
	f.Throttle = 0
	f.Turn = 0
	f.Left = 0
	f.Right = 0
	f.PWML = 0
	f.PWMR = 0
	f.Steering = 0
	f.SonarAngle = sonarCenterDeg
	return f
}

// ---- from mode.go ----
// 本文件是控制器的模式仲裁入口：按键映射、模式/速度档更新、
// 各模式输出分发，以及 Safety 门控。固定顺序为
// UpdateSafety → 按键/模式/level → 模式输出 → ApplySafety。

// PS2 按键掩码。Buttons/Pressed 使用接收机原始 16 位映射，置位表示按下
// （驱动层的 Button/ButtonPressed 已完成低有效线序取反）。
const (
	// BtnSelect SELECT：急停/停车，电平触发。
	BtnSelect uint16 = 0x0001
	// BtnStart START：武装/解除武装，边沿触发。
	BtnStart uint16 = 0x0008
	// BtnL2 L2：切到循迹模式。
	BtnL2 uint16 = 0x0100
	// BtnR2 R2：速度档清零。
	BtnR2 uint16 = 0x0200
	// BtnL1 L1：切到手动模式。
	BtnL1 uint16 = 0x0400
	// BtnR1 R1：速度档清零。
	BtnR1 uint16 = 0x0800
	// BtnTriangle 三角：速度档 +10。
	BtnTriangle uint16 = 0x1000
	// BtnCross 叉：速度档 -10。
	BtnCross uint16 = 0x4000
	// BtnSquare 方块：切到自动避障模式（需 AllowAuto）。
	BtnSquare uint16 = 0x8000
)

// levelStep 是每次三角/叉键调整的速度档步长。
const levelStep int16 = 10

// Update 是纯控制器每个 10ms tick 的唯一入口。nowMs 是权威时间戳
// （Inputs.NowMs 仅为只携带快照的调用方保留）。
//
// 顺序刻意固定：先跑安全状态机，再刷新循迹在线位与处理 PS2 按键/模式/
// 速度档，然后由当前模式产生一帧，最后必须经过 ApplySafety。任何模式都
// 无法绕过这道门控。SELECT 触发的 Stop 会在返回帧上置 FlagStopped。
func Update(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	prevMode := st.Mode
	UpdateSafety(st, in, cfg, nowMs)

	// Line.Active 是只读状态位，与模式无关：每 tick 都按 Line 输入刷新，
	// 使 Manual/Auto/Link 的状态与遥测也能看到实时见线情况。Tracker 模式
	// 随后由 UpdateLine 用同一输入再次更新，结果一致。
	st.Line.Active = lineSensorActive(in.Line)

	stopped := false
	// 接收机不存在时，其按钮状态没有意义，不能据此切换模式或武装。
	if in.PS2.Present {
		stopped = handleButtons(st, in, cfg, nowMs)
	}

	var f DriveFrame
	switch st.Mode {
	case ModeTracker:
		f = updateTracker(st, in, cfg, nowMs)
	case ModeAuto:
		f = updateAuto(st, in, cfg, nowMs)
	case ModeLink:
		f = updateLink(in, cfg)
	case ModeManual:
		f = updateManual(st, in, cfg)
	default:
		// 模式被破坏/未知：回退 Manual 并 disarm。
		SetMode(st, cfg, ModeManual, nowMs)
		f = updateManual(st, in, cfg)
	}

	f.Mode = st.Mode
	if st.Mode != prevMode {
		f.Flags |= FlagModeChanged
	}
	if stopped {
		// SELECT 电平触发：即使车辆早已 disarm，每个 SELECT tick 也置位，
		// 应用层据此清除主机舵机覆盖。
		f.Flags |= FlagStopped
	}

	// 先过安全门，再跑速度环：未武装/故障时 Left/Right 已被清零，速度环
	// 只会看到零目标，不会在停车状态积累 PID 误差或误触发堵转。
	f = ApplySafety(st, f)

	// 速度环：每个 10ms tick 更新目标；只有 EncValid（50ms 新样本）才推进
	// 闭环，其余 tick 保持上一周期 PWM。闭环关闭时目标直通为 PWM，保持旧
	// 开环行为。
	st.Speed.SetTarget(f.Left, f.Right)
	if st.Speed.Enabled() {
		if in.EncValid {
			st.Speed.Update(in.EncDeltaL, in.EncDeltaR)
		}
		f.PWML, f.PWMR = st.Speed.PWM()
		if st.Speed.Locked() {
			// 堵转：撤销武装并锁存专用原因，再跑一次安全门清零全部运动输出。
			// 锁存只能由 START/SetReady(true) 清除；SpeedState 本身的 locked
			// 会在下一 tick 目标清零时复位，但 Failsafe 保持。
			st.Armed = false
			st.Failsafe = true
			st.Reason = FailsafeStall
			f = ApplySafety(st, f)
		}
	} else {
		f.PWML, f.PWMR = f.Left, f.Right
	}
	return f
}

// handleButtons 应用一帧 PS2 按钮。SELECT 是电平触发且优先级最高：它是
// 急停，在 Link 下还会退出 Link，并返回 true 让 Update 在帧上置 FlagStopped。
// 其余按键都通过 Pressed 边沿触发，长按只生效一次（Pressed 必须是单 tick
// 脉冲，见 PS2Input）。in.SuppressStart 时非 Link 路径的 START 被忽略，
// 使同一 tick 的上位机 Stop 保持最终。
func handleButtons(st *State, in Inputs, cfg Config, nowMs int64) (stopped bool) {
	if in.PS2.Buttons&BtnSelect != 0 {
		Stop(st, nowMs)
		if st.Mode == ModeLink {
			// 急停直接退出 Link。Stop 刚保持了链路，这里由 SetMode 丢弃，
			// 之后操作员必须用 START 重新武装。
			SetMode(st, cfg, ModeManual, nowMs)
		}
		return true
	}

	if st.Mode == ModeLink {
		// Link 下忽略 START：武装由上位机负责。模式键会退出 Link 并由
		// SetMode 完成 disarm；不支持的模式（未开 AllowAuto 的 Auto）在
		// SetMode 内回退 Manual。
		switch {
		case in.PS2.Pressed&BtnL1 != 0:
			SetMode(st, cfg, ModeManual, nowMs)
		case in.PS2.Pressed&BtnL2 != 0:
			SetMode(st, cfg, ModeTracker, nowMs)
		case in.PS2.Pressed&BtnSquare != 0:
			SetMode(st, cfg, ModeAuto, nowMs)
		}
		return
	}

	// 同一 tick 已受理上位机 Stop（应用层置 SuppressStart）时，START 不得
	// 重新武装：停车赢过本拍。模式键/速度档不受影响（模式键本身会 disarm，
	// 速度档在未武装时无害）；Link 已在上方忽略 START。
	if in.PS2.Pressed&BtnStart != 0 && !in.SuppressStart {
		if st.Armed {
			st.Armed = false
		} else {
			// 武装代表操作员确认了当前安全状态：清除所有锁存原因，
			// 包括 PS2Lost 与 LinkLost。
			st.Armed = true
			st.Failsafe = false
			st.Reason = FailsafeNone
		}
	}

	// 模式键放在 START 之后处理：同一 tick 同时按下时切换优先，并最终
	// 保持 disarm。SetMode 会停掉各模式控制器，因此切换后必须重新按 START。
	switch {
	case in.PS2.Pressed&BtnL1 != 0:
		SetMode(st, cfg, ModeManual, nowMs)
	case in.PS2.Pressed&BtnL2 != 0:
		SetMode(st, cfg, ModeTracker, nowMs)
	case in.PS2.Pressed&BtnSquare != 0 && cfg.AllowAuto:
		SetMode(st, cfg, ModeAuto, nowMs)
	}

	switch {
	case in.PS2.Pressed&BtnTriangle != 0:
		stepLevel(st, cfg, levelStep)
	case in.PS2.Pressed&BtnCross != 0:
		stepLevel(st, cfg, -levelStep)
	case in.PS2.Pressed&(BtnR1|BtnR2) != 0:
		st.Level = 0
	}
	return false
}

// updateTracker 执行一个循迹 tick。看到线时按操作员速度档行驶；丢线搜索
// 窗口内油门减半，便于平缓找回；超过 TrackerLostLineMs 后由 LostLinePolicy
// 决定：SearchThenStop 停车、Continue 继续搜索、Stop 一丢线就停。
// 声呐舵机保持中位。
func updateTracker(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	f := DriveFrame{SonarAngle: sonarCenterDeg}
	err, active, lostMs := UpdateLine(&st.Line, in.Line, cfg.LineOrder, nowMs)
	if active {
		f.Flags |= FlagLineActive
	}

	// 丢线时先判断是否应该停车：Stop 策略立即停；其余策略在超过搜索
	// 窗口后停车，只有 Continue 永不因丢线停车。
	if !active {
		stop := cfg.LostLinePolicy == LostLineStop
		if !stop && lostMs > cfg.TrackerLostLineMs {
			stop = cfg.LostLinePolicy != LostLineContinue
		}
		if stop {
			return f
		}
	}

	throttle := st.Level
	if !active {
		// 沿最后方向搜索时降速。
		throttle = st.Level / 2
	}

	turn := TrackerTurn(err, st.Level, &st.PID)
	f.Throttle = Clamp100(int32(throttle))
	f.Turn = turn
	f.Steering = turn
	f.Left, f.Right = mixWheels(cfg.Chassis, f.Throttle, f.Turn)
	return f
}

// updateAuto 执行一个自动避障 tick。FSM 直接接收当前武装状态（未武装时
// 复位）以及操作员速度档作为巡航油门；本函数只上报 FSM 要求的结果。
func updateAuto(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame {
	out := UpdateAvoid(&st.Avoid, AvoidInput{
		NowMs:          nowMs,
		DistMM:         in.SonarMM,
		DistValid:      in.SonarValid,
		IRLeft:         in.IRLeft,
		IRRight:        in.IRRight,
		YawCentiDeg:    in.YawCentiDeg,
		IMUOK:          in.IMUOK,
		Armed:          st.Armed,
		CruiseThrottle: st.Level,
		Config:         cfg,
	})

	f := DriveFrame{
		Throttle:   out.Throttle,
		Turn:       out.Turn,
		Left:       out.Left,
		Right:      out.Right,
		Steering:   out.Steering,
		SonarAngle: out.SonarAngle,
	}
	if out.Avoiding {
		f.Flags |= FlagAvoiding
	}
	if obstacleDetected(in, cfg) {
		f.Flags |= FlagObstacle
	}
	return f
}

// stepLevel 把手动速度档夹在 [0,MaxLevel]。
func stepLevel(st *State, cfg Config, delta int16) {
	level := st.Level + delta
	if level > cfg.MaxLevel {
		level = cfg.MaxLevel
	}
	if level < 0 {
		level = 0
	}
	st.Level = level
}

// mixWheels 按底盘类型选择混控。未知底盘用阿克曼（内轮减速），两种方式中
// 更保守的一种。
func mixWheels(kind ChassisKind, throttle, turn int16) (left, right int16) {
	if kind == ChassisArcade {
		return ArcadeMix(throttle, turn)
	}
	return AckermannMix(throttle, turn)
}

// obstacleDetected 返回 FlagObstacle 对应的传感器条件：任一前向 IR 见障碍，
// 或最新声呐有效读数小于避障阈值。
func obstacleDetected(in Inputs, cfg Config) bool {
	if in.IRLeft || in.IRRight {
		return true
	}
	return in.SonarValid && in.SonarMM >= 0 && in.SonarMM < cfg.ObstacleDistThresholdMM
}
