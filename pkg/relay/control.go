package relay

// Owner 标识当前持有 STM32 运动控制权的角色。
type Owner string

const (
	// OwnerPC 表示 PC 远程直控中继模式（PC 发来的 PROTO_TX 驾驶/云台指令直通 STM32）。
	OwnerPC Owner = "pc"
	// OwnerVision 表示树莓派本地视觉闭环主导 STM32（零 Wi-Fi 延迟），PC 只观察/调参/急停或随时接管。
	OwnerVision Owner = "vision"
)

// VisionMode 标识视觉子系统的运行形态：关闭 / 纯图传 / 仅检测 / 视觉追踪控车。
type VisionMode string

const (
	VisionOff    VisionMode = "off"
	VisionStream VisionMode = "stream"
	VisionDetect VisionMode = "detect"
	VisionTrack  VisionMode = "track"
)

// AgentOp 是 ChanAgentCmd 控制面信令的操作码常量。
const (
	OpSubscribe    = "subscribe"
	OpUnsubscribe  = "unsubscribe"
	OpSetOwner     = "set_owner"
	OpSetVision    = "set_vision"
	OpResetTracker = "reset_tracker"
	OpGetState     = "get_state"
)

// AgentCmd 是 PC -> 树莓派 car-agent 的控制信令（走 ChanAgentCmd）。
type AgentCmd struct {
	Op          string     `json:"op"` // 取值见 Op* 常量
	WantVideo   *bool      `json:"want_video,omitempty"`
	JPEGQuality int        `json:"jpeg_quality,omitempty"`
	Owner       Owner      `json:"owner,omitempty"`
	VisionMode  VisionMode `json:"vision_mode,omitempty"`
	TrackMode   string     `json:"track_mode,omitempty"`
	YawKp       *float64   `json:"yaw_kp,omitempty"`
	YawKd       *float64   `json:"yaw_kd,omitempty"`
	PitchKp     *float64   `json:"pitch_kp,omitempty"`
	PitchKd     *float64   `json:"pitch_kd,omitempty"`
}

// AgentRsp 是 树莓派 car-agent -> PC 的状态回显（走 ChanAgentRsp）。
type AgentRsp struct {
	OK          bool       `json:"ok"`
	Error       string     `json:"error,omitempty"`
	Owner       Owner      `json:"owner"`
	HasVision   bool       `json:"has_vision"`
	HasDetector bool       `json:"has_detector"`
	VisionMode  VisionMode `json:"vision_mode,omitempty"`
	TrackMode   string     `json:"track_mode,omitempty"`
	YawKp       float64    `json:"yaw_kp,omitempty"`
	YawKd       float64    `json:"yaw_kd,omitempty"`
	PitchKp     float64    `json:"pitch_kp,omitempty"`
	PitchKd     float64    `json:"pitch_kd,omitempty"`
}
