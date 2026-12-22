// Package control 是双车共用控制逻辑（纯 Go，主机可 go test）。
package control

import "github.com/zombie-k/tinygo/pkg/protocol"

// Mode 是顶层运行模式（类型别名直接指向 pkg/protocol.Mode，全仓单一真相源）。
type Mode = protocol.Mode

const (
	// MODE_RC 本地遥控：实体 PS2 手柄直接驾驶，前向 IR 只限制前进速度。
	MODE_RC Mode = protocol.MODE_RC
	// MODE_AUTO_LINE 板载自主循迹：五路传感器误差 + PID 转向。
	MODE_AUTO_LINE Mode = protocol.MODE_AUTO_LINE
	// MODE_AUTO_AVOID 板载自主避障：定速巡航 + 非阻塞扫描避障 FSM（需 AllowAuto）。
	MODE_AUTO_AVOID Mode = protocol.MODE_AUTO_AVOID
	// MODE_OFFBOARD 外部接管：交权给外部主机（PC / 树莓派），只接受外部 DriveSet/WheelSet（需 AllowLink）。
	MODE_OFFBOARD Mode = protocol.MODE_OFFBOARD
)

// Caps 是编译期外设与模式能力位掩码（类型别名直接指向 pkg/protocol.Caps，全仓单一真相源）：
// 各固件入口以标量常量传入底座，让 TinyGo/LLVM 常量折叠并死代码消除（DCE）未装配的外设与控制律。
type Caps = protocol.Caps

const (
	CAP_STEER_SERVO Caps = protocol.CAP_STEER_SERVO // 前轮转向舵机（PCA9685 ch0）
	CAP_GIMBAL      Caps = protocol.CAP_GIMBAL      // 二维相机云台（PCA9685 Pitch+Yaw）
	CAP_IMU         Caps = protocol.CAP_IMU         // MPU6050 偏航传感器（I2C1 0x68）
	CAP_ENCODERS    Caps = protocol.CAP_ENCODERS    // 左右硬件正交编码器（TIM2/TIM3 + 速度闭环）
	CAP_LINE        Caps = protocol.CAP_LINE        // 5 路红外循迹阵列
	CAP_IR          Caps = protocol.CAP_IR          // 左右前向红外避障开关
	CAP_SONAR_SERVO Caps = protocol.CAP_SONAR_SERVO // 超声扫描舵机（PCA9685 ch1）
	CAP_AUTO_AVOID  Caps = protocol.CAP_AUTO_AVOID  // 自主避障 FSM
	CAP_OFFBOARD    Caps = protocol.CAP_OFFBOARD    // 上位机 UART Offboard 接管
)

// SteerStrategy 是运行期底盘转向策略（与物理能力 CAP_STEER_SERVO 正交）。
type SteerStrategy uint8

const (
	// STEER_ARCADE 差速混控（ArcadeMix + 前轮回中；throttle=0 时天然退化为原地坦克转）。
	STEER_ARCADE SteerStrategy = iota
	// STEER_ACKERMANN 阿克曼混控（AckermannMix + 前轮打角；仅 CAP_STEER_SERVO 合法）。
	STEER_ACKERMANN
)

// LineOrder 描述 Tracking1 在五路阵列中的物理位置。
type LineOrder uint8

const (
	// LINE_TRACKING1_LEFTMOST Tracking1 在最左，权重从左到右为正方向。
	LINE_TRACKING1_LEFTMOST LineOrder = iota
	// LINE_TRACKING1_RIGHTMOST Tracking1 在最右，权重整体取反以保持“正=线在右”。
	LINE_TRACKING1_RIGHTMOST
)

// LostLinePolicy 决定丢线后的行为。
type LostLinePolicy uint8

const (
	// LOST_LINE_SEARCH_THEN_STOP 沿最后方向搜索，超过 LineLostMs 后停车。
	LOST_LINE_SEARCH_THEN_STOP LostLinePolicy = iota
	// LOST_LINE_CONTINUE 一直沿最后方向搜索，不停车。
	LOST_LINE_CONTINUE
	// LOST_LINE_STOP 一丢线就停车。
	LOST_LINE_STOP
)

// FailsafeReason 记录停车/失联的原因（类型别名直接指向 pkg/protocol.FailsafeReason，全仓单一真相源）。
type FailsafeReason = protocol.FailsafeReason

const (
	// FAILSAFE_NONE 无故障。
	FAILSAFE_NONE FailsafeReason = protocol.FAILSAFE_NONE
	// FAILSAFE_DISARMED 操作员经 Stop 原语锁存（PS2 SELECT 或上位机 Stop）；
	// 上电未武装是 Failsafe=false/Reason=None，不在本状态。
	FAILSAFE_DISARMED FailsafeReason = protocol.FAILSAFE_DISARMED
	// FAILSAFE_PS2_LOST PS2 连续读取失败（曾成功连接过才锁存）。
	FAILSAFE_PS2_LOST FailsafeReason = protocol.FAILSAFE_PS2_LOST
	// FAILSAFE_LINK_LOST Offboard 模式下上位机超时。
	FAILSAFE_LINK_LOST FailsafeReason = protocol.FAILSAFE_LINK_LOST
	// FAILSAFE_MODE_CHANGE SetMode 收到越界模式号（>MODE_OFFBOARD）并回退 RC 时锁存。
	FAILSAFE_MODE_CHANGE FailsafeReason = protocol.FAILSAFE_MODE_CHANGE
	// FAILSAFE_PROTOCOL 上位机协议错误（预留给 comm 层；control 当前不设置）。
	FAILSAFE_PROTOCOL FailsafeReason = protocol.FAILSAFE_PROTOCOL
	// FAILSAFE_STALL 编码器闭环检测到堵转：PWM 持续偏高但轮子没有脉冲。
	// 由 control.Update 在 SpeedState 锁存后设置，并立即撤销武装；只有
	// START/SetReady(true) 能清除。
	FAILSAFE_STALL FailsafeReason = protocol.FAILSAFE_STALL
)

// ServoConfig 是单路 PCA9685 舵机的微秒级标定原语（ARM32 上 10B，align=2）。
// 零值安全约定：MinPulseUs==0 视为 500，MidPulseUs==0 视为 1500，MaxPulseUs==0 视为 2500。
// 转向（TurnPulseUs）将 Min/Max 视为物理硬端点且 Invert 在插值前取反输入；
// 声呐/云台（AnglePulseUs）先逻辑域叠加 TrimUs 并夹紧 [Min, Max]，再按 Invert 镜像 3000-us。
type ServoConfig struct {
	MinPulseUs uint16 // 最小限位脉宽（µs）；转向为物理左端点，声呐/云台为逻辑软下限
	MidPulseUs uint16 // 中位/回中脉宽（µs）
	MaxPulseUs uint16 // 最大限位脉宽（µs）；转向为物理右端点，声呐/云台为逻辑软上限
	TrimUs     int16  // 机械中位微调（µs）
	Invert     bool   // 反装标志
}

// HeadingHoldConfig 是 AutoAvoid Idle 巡航阶段 IMU 航向保持的 PID 参数（ARM32 20B）。
// Kp <= 0 时关闭，保持开环直通兼容。
type HeadingHoldConfig struct {
	Kp               int32 // 比例增益：turn = err_centideg * Kp / 10000
	Ki               int32 // 积分增益：自动吸收左右电机固有转速差（0=纯比例）
	Kd               int32 // 微分阻尼增益（基于实测偏航角速度）：dTerm = -yawRate_cdeg_s * Kd / 100000
	DeadbandCentiDeg int32 // 航向死区（0.01°），如 150 = 1.5°
	MaxTurn          int16 // 航向纠偏最大转向量（且不超过当前巡航油门）
}

// AvoidConfig 是自动避障 FSM 与巡航航向保持的标定参数。
type AvoidConfig struct {
	ObstacleDistThresholdMM int32 // 避障触发距离阈值（mm），等于阈值仍可通行
	SonarValidWindowMs      int64 // 声呐读数有效期（ms），由调用方判定
	ScanSettleMs            int64 // 扫描舵机到位后的稳定时间（ms）
	CooldownMs              int64 // 避障结束后的冷却（ms）
	Prefer45HysteresisMM    int32 // 90° 扇区优先时允许 45° 落后的容差（mm）
	TankTurnSpeedPct        int16 // 避障原地差速转向轮速幅值
	Turn45TimeoutMs         int64 // 45° 转向时间兜底（ms）
	Turn90TimeoutMs         int64 // 90° 转向时间兜底（ms）
	Turn180TimeoutMs        int64 // 180° 转向时间兜底（ms）
	TurnToleranceCentiDeg   int32 // 到达判据容差（0.01°）
	// YawSign 对齐 yaw 与转向方向（+1/-1；0 关闭 yaw 判据）。
	// 注：板级安装极性唯一真相源为 apprun.AppSpec.IMUYawSign；此处保持 +1（或 0 禁用 / 单测开关）。
	YawSign int32
	Heading HeadingHoldConfig // AutoAvoid Idle 巡航 IMU 航向保持标定
}

// LineConfig 是五路红外循迹的 PID 与丢线策略配置。
type LineConfig struct {
	Kp          int32          // 循迹 PID 比例增益，×1000
	Ki          int32          // 积分增益，×1000
	Kd          int32          // 微分增益，×1000
	MaxIntegral int32          // 积分项绝对值限幅
	LostMs      int64          // 丢线后允许搜索的时长（ms）
	LostPolicy  LostLinePolicy // 丢线后策略
	Order       LineOrder      // Tracking1 在五路阵列中的物理位置
}

// Config 是每辆车的调参集合，由各固件 config.go 提供；control 包不猜默认值。
// 零值配置只适合测试：阈值为 0 时声呐条件永不触发（IR 仍可触发），
// 超时为 0 时对应 FSM 阶段会立刻推进。
type Config struct {
	DefaultMode  Mode          // 上电初始模式
	Caps         Caps          // 编译期外设与模式能力位掩码
	DefaultSteer SteerStrategy // 上电默认底盘转向策略（STEER_ACKERMANN 仅 CAP_STEER_SERVO 合法）

	MaxLevel        int16        // 手动/循迹/巡航的最大速度档 [0,100]
	SteeringGainPct int16        // 手动转向增益百分比
	SteerServo      ServoConfig  // ch0 前轮转向舵机标定（µs）
	SonarServo      ServoConfig  // ch1 声呐扫描舵机标定（µs，含 TrimUs 微调）
	Gimbal          GimbalConfig // ch2/ch3 二维云台机械限位、中位微调与平滑速率（非云台车为零值）
	IRThrottleLimit int16        // IR 触发时的前进限速 [0,100]

	Avoid AvoidConfig // 自动避障 FSM 与巡航航向保持标定
	Line  LineConfig  // 五路红外循迹 PID 与丢线策略标定

	// Speed 是编码器闭环速度环的标定。零值关闭闭环（Enabled=false），
	// 其余量在 NewSpeedState 中归一化；两车 config.go 显式给出标定值。
	Speed SpeedConfig

	StopOnLinkLoss       bool  // PS2 掉线锁存时是否额外 disarm；Offboard 链路超时总是 disarm
	LinkTimeoutMs        int64 // Offboard 无格式正确驾驶帧的超时（ms）；<=0 时使用默认 500ms
	OffboardObstacleGate bool  // Offboard 模式下是否启用统一前向 IR/超声防撞门控（含滞回与短路制动）
}

// Safety 是锁存式安全门。Armed 表示操作员意图；Failsafe 锁存一个停车原因。
// START/SetReady(true) 清除全部锁存并武装；进入 Offboard 只清除 PS2Lost 但不武装；
// PS2 恢复只清除 PS2Lost，且不会自动重新武装。
type Safety struct {
	Armed    bool           // 操作员已武装
	Failsafe bool           // 有锁存的故障/停车原因
	Reason   FailsafeReason // 锁存原因
	PS2OK    bool           // 最近一次 PS2 读取是否成功
	HostOK   bool           // Offboard 模式下上位机是否在线
}

// PS2Input 是一帧 PS2 接收机采样。Buttons 是当前按下的按钮，Pressed 是自
// 上一帧以来新按下的按钮，二者都是逻辑高有效的掩码，使用 Btn* 常量。
// Pressed 是边沿数据，必须是单 tick 脉冲：硬件层在未读到新帧的 tick 上清零。
//
// 摇杆值已归一化：LY 前向为正（硬件层已反转原始 Y 轴），LX/RX 右向为正，
// 名义范围 [-100,100]。手动模式下 RX 驱动声呐水平扫角（左推 180°..右推 0°）。
type PS2Input struct {
	Attempted bool   // 本 tick 是否尝试读取
	Present   bool   // 是否读到有效帧
	LX, LY    int16  // 左摇杆，右正/前正
	RX, RY    int16  // 右摇杆，右正/前正
	Buttons   uint16 // 当前按下的按钮掩码
	Pressed   uint16 // 本 tick 新按下的按钮（单 tick 脉冲）
}

// HostInput 是 UART Offboard 收到的最新驾驶命令。Offboard 模式下 comm 处理器锁存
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
	EncCPSL       int32   // 左编码器速度（counts/s，遥测/显示用）
	EncCPSR       int32   // 右编码器速度（counts/s，遥测/显示用）
	// EncDeltaL/R 是最近一个 50ms 速度环周期的原始正交增量（4 倍频边沿数），
	// 供闭环速度环使用；EncoderSign 在控制层统一修正方向。
	EncDeltaL int32
	EncDeltaR int32
	// EncValid 只在硬件真正读取编码器增量的 tick 为真（每 5 个 10ms tick，
	// 即 50ms）。速度环只在 EncValid 时推进，其余 tick 保持上周期 PWM。
	EncValid bool
	Host     HostInput // Offboard 命令
}

// FrameFlags 为 DriveFrame 附加显示/遥测信息。
type FrameFlags uint8

const (
	// FLAG_AVOIDING 避障 FSM 处于非 Idle 相位（本 tick 由 FSM 接管）。
	FLAG_AVOIDING FrameFlags = 1 << iota
	// FLAG_LINE_ACTIVE 循迹传感器当前看到线。
	FLAG_LINE_ACTIVE
	// FLAG_OBSTACLE IR 或声呐报告障碍。
	FLAG_OBSTACLE
	// FLAG_MODE_CHANGED 本 tick 发生了模式切换。
	FLAG_MODE_CHANGED
	// FLAG_STOPPED 本 tick 的 SELECT 触发了 Stop；重复 SELECT（已 disarm）仍置位，
	// 应用层据此在每个 SELECT tick 清除主机舵机覆盖。
	FLAG_STOPPED
	// FLAG_BRAKE 建议执行器本拍施加短路制动（例如避障 Stopping 100ms 停稳阶段），
	// 缩短惯性滑行距离；静态未武装保持期不得置位，仍走自由滑行 Stop()。
	FLAG_BRAKE
	// FLAG_CENTER_PERIPH 本拍 PS2 ○ 键请求外设舵机回中（清上位机舵机/云台持久覆盖）。
	FLAG_CENTER_PERIPH
)

// DriveFrame 是一个控制 tick 的硬件无关输出。
// Throttle/Turn 是驾驶意图；Left/Right 是最终轮速目标；PWML/PWMR 是速度环
// 处理后的电机占空比，硬件层只按 PWM 驱动 TB6612。
type DriveFrame struct {
	Mode          Mode       // 本 tick 生效的模式
	Throttle      int16      // 油门意图 [-100,100]
	Turn          int16      // 转向意图 [-100,100]
	Left          int16      // 左轮速度目标 [-100,100]
	Right         int16      // 右轮速度目标 [-100,100]
	PWML          int16      // 左轮最终 PWM [-100,100]；闭环关闭时等于 Left
	PWMR          int16      // 右轮最终 PWM [-100,100]；闭环关闭时等于 Right
	Steering      int16      // 转向舵机指令 [-100,100]
	SonarAngle    int16      // 声呐舵机角度 [0,180]；-1 表示保持不动（仅 Offboard）
	GimbalPitchUs uint16     // 云台俯仰硬件输出脉宽（µs，500..2500；0 表示未启用云台）
	GimbalYawUs   uint16     // 云台水平硬件输出脉宽（µs，500..2500；0 表示未启用云台）
	Flags         FrameFlags // 显示/遥测标志
}

// LineState 是循迹器跨 tick 的记忆。
type LineState struct {
	LastError   int32 // 最近一次有效误差，丢线时用于保持搜索方向
	LostSinceMs int64 // 开始丢线的时间戳（ms）
	LastMs      int64 // 上一次循迹 PID 计算时间戳（ms）
	HasLastMs   bool  // 是否已有有效的 LastMs
	Lost        bool  // 当前是否处于丢线状态
	Active      bool  // 当前是否看到线
}

// AvoidPhase 是自动避障 FSM 的相位。
type AvoidPhase uint8

const (
	// AVOID_IDLE 空闲：按 CruiseThrottle 巡航，等待触发。
	AVOID_IDLE AvoidPhase = iota
	// AVOID_STOPPING 刹车 100ms，等车身停稳再扫描。
	AVOID_STOPPING
	// AVOID_SCAN_SET 设置扫描角并进入稳定计时。
	AVOID_SCAN_SET
	// AVOID_SCAN_SETTLE 等待舵机到位 ScanSettleMs。
	AVOID_SCAN_SETTLE
	// AVOID_SCAN_SAMPLE 记录当前扇区距离并推进索引。
	AVOID_SCAN_SAMPLE
	// AVOID_CHOOSE 融合 IR、选择方向并设定转向目标。
	AVOID_CHOOSE
	// AVOID_TURN 执行转向，直到 yaw 到达或超时。
	AVOID_TURN
	// AVOID_COOLDOWN 转向后冷却，避免立即再次触发。
	AVOID_COOLDOWN
)

// AvoidState 是避障 FSM 跨 tick 的记忆。
type AvoidState struct {
	Phase           AvoidPhase // 当前相位
	AngleIndex      int        // 当前扫描扇区索引 0..3
	Dists           [4]int32   // 四个扫描扇区的距离（mm），无效读数记 0（视为不可通行）
	TurnLeft        bool       // 本次转向方向
	TargetCentiDeg  int32      // 转向目标角（0.01°）
	TurnTimeoutMs   int64      // 本次转向的时间兜底（ms）
	AvoidStartMs    int64      // 本次避障总启动时间（ms），用于 10s 硬超时兜底
	HasAvoidStart   bool       // AvoidStartMs 是否已记录（避免 NowMs==0 时失效）
	PhaseStartMs    int64      // 当前相位开始时间（ms）
	StartYaw        int32      // 转向起始 yaw（0.01°）
	CooldownStartMs int64      // 冷却开始时间（ms）
	CruiseYawSet    bool       // Idle 巡航阶段是否已锁定目标航向
	CruiseYaw       int32      // Idle 巡航锁定的目标偏航角（0.01°）
	CruiseIntegral  int64      // 航向保持积分累加器（0.01°·10ms），带抗饱和限幅
	CruiseLastMs    int64      // 上一次航向保持计算时间戳（ms）
	HasCruiseLastMs bool       // CruiseLastMs 是否有效
	CruiseLastYaw   int32      // 上一次用于估算偏航角速度的原始 Yaw（0.01°）
	CruiseLastYawMs int64      // CruiseLastYaw 对应时间戳（ms）
	CruiseYawRate   int32      // 低通滤波后的有符号偏航角速度（0.01°/s，右转为正）
}

// State 是控制器的完整状态。Safety 内嵌，调用方可直接使用 st.Armed、
// st.Failsafe。
type State struct {
	Mode  Mode          // 当前模式
	Steer SteerStrategy // 当前底盘转向策略（STEER_ARCADE 或 STEER_ACKERMANN）
	Level int16         // 速度档 [0,MaxLevel]
	Safety
	IMUOK                   bool              // 运行时 IMU 健康态（由 Update 每拍从 in.IMUOK 同步，供 status/遥测统一口径）
	PID                     PID               // 循迹 PID 状态
	Line                    LineState         // 循迹记忆
	Avoid                   AvoidState        // 避障 FSM 记忆
	Speed                   SpeedState        // 编码器闭环速度环
	Gimbal                  GimbalState       // 二维云台状态（非云台车为零值）
	PS2FailCount            uint8             // 连续 PS2 读取失败次数
	PS2EverConnected        bool              // PS2 是否成功读过帧（区分“未接”与“掉线”）
	TelemetryEnabled        bool              // 是否发送遥测
	LinkStartMs             int64             // 进入 Offboard 的时间戳（ms）
	Heading                 HeadingHoldConfig // 运行时 Auto 航向保持热调副本（初值来自 cfg.Avoid.Heading，永不被 ResetAvoid 清空）
	OffboardObstacleLatched bool              // Offboard 超声门控滞回锁存：触发后需退回阈值+30mm 才解除
}

// NewState 构造初始控制器状态：未武装、速度档 0、避障 Idle、遥测开启，
// 并按 cfg 装载循迹 PID、速度环与可选云台标定。
func NewState(cfg Config) State {
	return NewStateWithCaps(cfg, cfg.Caps)
}

// NewStateWithCaps 按编译期能力掩码 caps 构造初始控制器状态，便于 TinyGo DCE 裁剪未启用子系统。
func NewStateWithCaps(cfg Config, caps Caps) State {
	steer := STEER_ARCADE
	if cfg.DefaultSteer == STEER_ACKERMANN && caps&CAP_STEER_SERVO != 0 {
		steer = STEER_ACKERMANN
	}
	var gimbal GimbalState
	if caps&CAP_GIMBAL != 0 {
		gimbal = NewGimbalState(cfg.Gimbal)
	}
	return State{
		Mode:             cfg.DefaultMode,
		Steer:            steer,
		PID:              NewPID(cfg.Line.Kp, cfg.Line.Ki, cfg.Line.Kd, cfg.Line.MaxIntegral),
		Speed:            NewSpeedState(cfg.Speed),
		Gimbal:           gimbal,
		TelemetryEnabled: true,
		Heading:          cfg.Avoid.Heading,
	}
}

// IsStalled 报告当前是否处于堵转锁存（SpeedState 实时锁存或控制层已锁存 FAILSAFE_STALL），
// 供 100ms 遥测稳定上报 FLAG2_STALL，避免下一拍目标归零清掉 SpeedState.locked 后漏报。
func (st *State) IsStalled() bool {
	return st.Speed.Locked() || (st.Failsafe && st.Reason == FAILSAFE_STALL)
}

// SetHeadingHold 在线更新 AutoAvoid 巡航 IMU 航向保持参数并清零积分，避免旧积分跳变。
// 保留 Kd 与 MaxTurn 静态标定值，且不受 ResetAvoid 影响。
func (st *State) SetHeadingHold(kp, ki, deadbandCentiDeg int32) {
	st.Heading.Kp = kp
	st.Heading.Ki = ki
	st.Heading.DeadbandCentiDeg = deadbandCentiDeg
	st.Avoid.CruiseIntegral = 0
}

// HostPermission 是上位机命令所需的权限级别，按数值递增。
type HostPermission uint8

const (
	// PERM_READ 读取状态/遥测，总是允许。
	PERM_READ HostPermission = iota
	// PERM_STOP 停车/急停，总是允许。
	PERM_STOP
	// PERM_DRIVE 驾驶命令，仅 Offboard 模式允许（且还需已武装）。
	PERM_DRIVE
)
