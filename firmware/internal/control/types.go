// Package control 是 AkeMan 与 Arcade 共用的纯控制核心。
//
// 输入是与硬件无关的一帧快照 Inputs（PS2、五路循迹、IR、声呐、IMU、编码器、
// 上位机命令），时间由调用方以毫秒注入；输出是 DriveFrame（油门/转向/左右
// 轮速/舵机角/标志），执行器量纲统一为 [-100,100]。
// 本包不 import machine、driver 或 time，必须保持可在主机上单元测试。
// 关键不变量：任何模式输出都必须经过 ApplySafety 最终门控；模式切换一律
// disarm；安全状态优先级为 FAILSAFE > READY > DISARMED。
package control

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
