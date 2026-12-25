// Package control 是双车共用纯 Go 控制核心（零硬件依赖、主机可全测、热路径零堆分配）。
//
// 设计原则：
//   - 冷配置（Config，启动期标定、只读指针传入）与热状态（State，10ms 拍读写）严格分离；
//   - 全包时间戳统一使用 uint32 毫秒（覆盖 49.7 天，无符号减法回绕安全），杜绝 int64 软除法；
//   - 所有能力裁剪点均由编译期常量 caps 参数化，触发 TinyGo/LLVM 真 DCE；
//   - 统一右手坐标系符号约定：YawCentiDeg 与 delta_cdeg 以逆时针左转（CCW）为正，
//     底盘转向指令 Turn 以右转（CW）为正（left = throttle + turn, right = throttle - turn）。
package control

import (
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// Mode 是顶层运行模式（直接别名 pkg/protocol.Mode，全仓单一真相源）。
type Mode = protocol.Mode

const (
	MODE_RC         Mode = protocol.MODE_RC
	MODE_AUTO_LINE  Mode = protocol.MODE_AUTO_LINE
	MODE_AUTO_AVOID Mode = protocol.MODE_AUTO_AVOID
	MODE_OFFBOARD   Mode = protocol.MODE_OFFBOARD
)

// Caps 是编译期外设与模式能力位掩码（直接别名 pkg/protocol.Caps）。
type Caps = protocol.Caps

const (
	CAP_STEER_SERVO Caps = protocol.CAP_STEER_SERVO
	CAP_GIMBAL      Caps = protocol.CAP_GIMBAL
	CAP_IMU         Caps = protocol.CAP_IMU
	CAP_ENCODERS    Caps = protocol.CAP_ENCODERS
	CAP_LINE        Caps = protocol.CAP_LINE
	CAP_IR          Caps = protocol.CAP_IR
	CAP_SONAR_SERVO Caps = protocol.CAP_SONAR_SERVO
	CAP_AUTO_AVOID  Caps = protocol.CAP_AUTO_AVOID
	CAP_OFFBOARD    Caps = protocol.CAP_OFFBOARD
)

// FailsafeReason 是安全故障/停车锁存原因（直接别名 pkg/protocol.FailsafeReason）。
type FailsafeReason = protocol.FailsafeReason

const (
	FAILSAFE_NONE        FailsafeReason = protocol.FAILSAFE_NONE
	FAILSAFE_DISARMED    FailsafeReason = protocol.FAILSAFE_DISARMED
	FAILSAFE_PS2_LOST    FailsafeReason = protocol.FAILSAFE_PS2_LOST
	FAILSAFE_LINK_LOST   FailsafeReason = protocol.FAILSAFE_LINK_LOST
	FAILSAFE_MODE_CHANGE FailsafeReason = protocol.FAILSAFE_MODE_CHANGE
	FAILSAFE_STALL       FailsafeReason = protocol.FAILSAFE_STALL
)

// ManeuverStatus 是闭环机动原语上报状态（直接别名 pkg/protocol.ManeuverState）。
type ManeuverStatus = protocol.ManeuverState

const (
	MANEUVER_IDLE    ManeuverStatus = protocol.MANEUVER_IDLE
	MANEUVER_RUNNING ManeuverStatus = protocol.MANEUVER_RUNNING
	MANEUVER_DONE    ManeuverStatus = protocol.MANEUVER_DONE
	MANEUVER_ABORTED ManeuverStatus = protocol.MANEUVER_ABORTED
)

// ServoConfig 直接别名 firmware/driver/servo.Config，全仓唯一 µs 脉宽标定结构。
type ServoConfig = servo.Config

// SteerStrategy 是运行期底盘转向策略（与物理能力 CAP_STEER_SERVO 正交）。
type SteerStrategy uint8

const (
	STEER_ARCADE    SteerStrategy = iota // 差速混控 + 前轮回中
	STEER_ACKERMANN                      // 阿克曼混控 + 前轮打角（仅 CAP_STEER_SERVO 合法）
)

// LineOrder 描述 Tracking1 在五路循迹阵列中的物理位置。
type LineOrder uint8

const (
	LINE_TRACKING1_LEFTMOST LineOrder = iota
	LINE_TRACKING1_RIGHTMOST
)

// LostLinePolicy 决定丢线后的行为。
type LostLinePolicy uint8

const (
	LOST_LINE_SEARCH_THEN_STOP LostLinePolicy = iota
	LOST_LINE_CONTINUE
	LOST_LINE_STOP
)

// HeadingHoldConfig 是 IMU 航向保持 PID 参数（供 AutoAvoid 巡航与 DriveDistance 共用）。
// Kp <= 0 时关闭航向保持。
type HeadingHoldConfig struct {
	Kp               int32 // 比例增益（×10000 缩放：turn = err_cdeg * Kp / 10000）
	Ki               int32 // 积分增益（吸收左右轮固有转速差）
	Kd               int32 // 微分阻尼增益（基于偏航角速度 cdeg/s：dTerm = rate * Kd / 100000）
	DeadbandCentiDeg int32 // 航向死区（0.01°，如 150 = 1.5°）
	MaxTurn          int16 // 最大航向纠偏转向量（%）
}

// AvoidConfig 是自动避障 FSM 与声呐扫描时序的冷标定配置。
type AvoidConfig struct {
	ObstacleDistThresholdMM int32  // 前向障碍触发阈值（mm），< 阈值触发
	SonarValidWindowMs      uint32 // 声呐读数有效窗口（ms）
	SonarPeriodMs           uint32 // 声呐触发周期（ms，实车 60ms），用于对齐 muteMs + 3×SonarPeriodMs
	SonarMuteBaseMs         uint32 // 声呐舵机跨角基础静音窗（ms，实车 20ms）
	SonarMuteMsPerDeg       uint32 // 声呐舵机每度静音窗（ms/deg，实车 2ms/deg）
	SonarMuteMaxMs          uint32 // 声呐单次静音窗上限（ms，实车 220ms）
	ScanSettleMs            uint32 // 扫描扇区最小稳定等待时间（ms）
	CooldownMs              uint32 // 避障结束后冷却时间（ms）
	Prefer45HysteresisMM    int32  // 45° 优先滞回容差（mm）
	TankTurnSpeedPct        int16  // 避障原地旋转最大轮速（%）
	Turn45TimeoutMs         uint32 // 45° 转向超时兜底（ms）
	Turn90TimeoutMs         uint32 // 90° 转向超时兜底（ms）
	Turn180TimeoutMs        uint32 // 180° 转向超时兜底（ms）
	TurnToleranceCentiDeg   int32  // 转向到达容差（0.01°，默认 150 = 1.5°）
	// YawSign 对齐输入 YawCentiDeg 到标准 CCW 正方向（+1=输入已 CCW 为正，-1=取反，0=关闭 IMU 判据）。
	YawSign int32
	Heading HeadingHoldConfig // AutoAvoid 巡航默认航向保持标定
}

// LineConfig 是五路循迹 PID 与丢线策略冷配置。
type LineConfig struct {
	Kp          int32
	Ki          int32
	Kd          int32
	MaxIntegral int32
	LostMs      uint32
	LostPolicy  LostLinePolicy
	Order       LineOrder
}

// Config 是整车冷配置集合（启动期只读，热路径一律按指针 *Config 传入避免栈拷贝）。
type Config struct {
	DefaultMode          Mode
	Caps                 Caps
	DefaultSteer         SteerStrategy
	MaxLevel             int16
	SteeringGainPct      int16
	SteerServo           ServoConfig
	SonarServo           ServoConfig
	Gimbal               GimbalConfig
	IRThrottleLimit      int16
	Avoid                AvoidConfig
	Line                 LineConfig
	Speed                SpeedConfig
	StopOnLinkLoss       bool
	LinkTimeoutMs        uint32
	OffboardObstacleGate bool
}

// Safety 是锁存式安全门状态（FAILSAFE > READY > DISARMED）。
type Safety struct {
	Armed    bool
	Failsafe bool
	Reason   FailsafeReason
	PS2OK    bool
	HostOK   bool
}

// PS2Input 是单拍 PS2 手柄快照（LY/RY 已归一化为前推为正，LX/RX 右推为正，Pressed 为单拍脉冲）。
type PS2Input struct {
	Attempted bool
	Present   bool
	LX, LY    int16
	RX, RY    int16
	Buttons   uint16
	Pressed   uint16
}

// ManeuverKind 标识本地 100Hz 闭环机动原语类型。
type ManeuverKind uint8

const (
	MANEUVER_KIND_NONE       ManeuverKind = 0
	MANEUVER_KIND_TURN_ANGLE ManeuverKind = 1
	MANEUVER_KIND_DRIVE_DIST ManeuverKind = 2
)

// ManeuverReq 是由 comm 层解码并交付给本拍控制层的单次机动启动请求。
type ManeuverReq struct {
	Kind          ManeuverKind
	DeltaCentiDeg int16  // TurnAngle 目标相对角（0.01°，CCW 左转为正，CW 右转为负）
	DistPulses    int32  // DriveDist 目标里程（平均编码器脉冲，正前进/负后退）
	MaxSpeedPct   uint8  // 最大执行速度（1..100 %）
	HoldHeading   bool   // DriveDist 是否启用 IMU 航向保持
	TimeoutMs     uint16 // 单调安全超时（ms）
}

// HostInput 是 UART Offboard 传入本拍的驾驶与机动快照。
type HostInput struct {
	DriveSet    bool
	Throttle    int16
	Turn        int16
	WheelSet    bool
	Left, Right int16
	Maneuver    ManeuverReq
	LastDriveMs uint32
	HasDriveMs  bool
}

// Inputs 是单个 10ms 控制拍的完整、硬件无关输入快照（按指针传入 UpdateWithCaps）。
type Inputs struct {
	NowMs         uint32
	SuppressStart bool
	PS2           PS2Input
	IRLeft        bool
	IRRight       bool
	Line          [5]bool // 逻辑有效（true = 压黑线）
	SonarMM       int32
	SonarValid    bool
	YawCentiDeg   int32 // 累计偏航角（0.01°，CCW 为正）
	IMUOK         bool
	EncCPSL       int32
	EncCPSR       int32
	EncDeltaL     int32 // 50ms 原始正交增量（方向修正由 SpeedState/Maneuver 统一完成）
	EncDeltaR     int32
	EncValid      bool // 本拍有新的 50ms 编码器增量
	SpeedTick     bool // 本拍为 50ms 固定速度/斜坡节拍（开环与闭环统一 50ms）
	Host          HostInput
}

// FrameFlags 是 DriveFrame 附加标志位。
type FrameFlags uint8

const (
	FLAG_AVOIDING FrameFlags = 1 << iota
	FLAG_LINE_ACTIVE
	FLAG_OBSTACLE
	FLAG_MODE_CHANGED
	FLAG_STOPPED
	FLAG_BRAKE
	FLAG_CENTER_PERIPH
)

// DriveFrame 是单拍控制器的硬件无关输出。
type DriveFrame struct {
	Mode          Mode
	Throttle      int16
	Turn          int16
	Left          int16
	Right         int16
	PWML          int16
	PWMR          int16
	Steering      int16  // 前轮转向指令 [-100, 100]
	SonarAngle    int16  // 声呐舵机逻辑角 [0, 180]；-1 表示保持不动
	GimbalPitchUs uint16 // 云台俯仰硬件脉宽 µs（0 表示未启用云台）
	GimbalYawUs   uint16 // 云台水平硬件脉宽 µs（0 表示未启用云台）
	Flags         FrameFlags
}

// LineState 是五路循迹的跨拍热状态。
type LineState struct {
	LastError   int32
	LostSinceMs uint32
	LastMs      uint32
	HasLastMs   bool
	Lost        bool
	Active      bool
}

// AvoidPhase 是自动避障 FSM 相位。
type AvoidPhase uint8

const (
	AVOID_IDLE AvoidPhase = iota
	AVOID_STOPPING
	AVOID_SCAN_SET
	AVOID_SCAN_SETTLE
	AVOID_SCAN_SAMPLE
	AVOID_CHOOSE
	AVOID_TURN
	AVOID_COOLDOWN
)

// AvoidState 是自动避障 FSM 的热状态（不包含热调 HeadingHoldConfig，ResetAvoid 永不清零 st.Heading）。
type AvoidState struct {
	Phase           AvoidPhase
	AngleIndex      int
	PrevScanAngle   int16 // 上一扫描角（用于计算 muteMs + 3×sonarPeriod）
	SettleWaitMs    uint32
	Dists           [4]int32
	AvoidStartMs    uint32
	HasAvoidStart   bool
	PhaseStartMs    uint32
	CooldownStartMs uint32
	CruiseHeading   HeadingState
	TurnLoop        TurnLoopState
}

// State 是控制器的完整热状态容器（静态嵌入 runtime.App，零堆分配）。
type State struct {
	Mode  Mode
	Steer SteerStrategy
	Level int16
	Safety
	IMUOK                   bool
	PID                     PID
	Line                    LineState
	Avoid                   AvoidState
	Maneuver                ManeuverState
	Speed                   SpeedState
	Gimbal                  GimbalState
	PS2FailCount            uint8
	PS2EverConnected        bool
	TelemetryEnabled        bool
	LinkStartMs             uint32
	Heading                 HeadingHoldConfig // 热调航向保持副本，永不被 ResetAvoid 清空
	OffboardObstacleLatched bool
}

// NewState 按 cfg.Caps 构造初始控制器状态。
func NewState(cfg *Config) State {
	return NewStateWithCaps(cfg, cfg.Caps)
}

// NewStateWithCaps 按编译期常量 caps 构造初始控制器状态（触发 LLVM DCE）。
func NewStateWithCaps(cfg *Config, caps Caps) State {
	var st State
	InitStateWithCaps(&st, cfg, caps)
	return st
}

// InitStateWithCaps 原地初始化控制器状态，避免 STM32 启动阶段在栈/堆上构造临时 State 副本。
func InitStateWithCaps(st *State, cfg *Config, caps Caps) {
	*st = State{}
	st.Mode = cfg.DefaultMode
	st.Steer = STEER_ARCADE
	if cfg.DefaultSteer == STEER_ACKERMANN && caps&CAP_STEER_SERVO != 0 {
		st.Steer = STEER_ACKERMANN
	}
	st.PID = NewPID(cfg.Line.Kp, cfg.Line.Ki, cfg.Line.Kd, cfg.Line.MaxIntegral)
	st.Speed = NewSpeedState(cfg.Speed)
	if caps&CAP_GIMBAL != 0 {
		st.Gimbal = NewGimbalState(cfg.Gimbal)
	}
	st.TelemetryEnabled = true
	st.Heading = cfg.Avoid.Heading
}

// IsStalled 报告当前是否处于堵转锁存态。
func (st *State) IsStalled() bool {
	return st.Speed.Locked() || (st.Failsafe && st.Reason == FAILSAFE_STALL)
}

// SetHeadingHold 在线更新热调航向保持参数并清零积分器（保留 Kd 与 MaxTurn 静态标定）。
func (st *State) SetHeadingHold(kp, ki, deadbandCentiDeg int32) {
	st.Heading.Kp = kp
	st.Heading.Ki = ki
	st.Heading.DeadbandCentiDeg = deadbandCentiDeg
	st.Avoid.CruiseHeading.Integral = 0
	st.Maneuver.Heading.Integral = 0
}

// HostPermission 是上位机命令所需权限级别。
type HostPermission uint8

const (
	PERM_READ HostPermission = iota
	PERM_STOP
	PERM_DRIVE
)
