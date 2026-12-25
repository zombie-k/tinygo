package relay

// Owner 标识当前持有 STM32 运动控制权的角色（枚举常量由 generated_gen.go 生成：OwnerPC / OwnerVision）。
type Owner = string

// VisionMode 标识车端视觉工作形态（枚举常量由 generated_gen.go 生成：VisionOff / VisionStream / VisionDetect / VisionTrack）。
type VisionMode = string

// AgentCmd 是 PC -> 树莓派 edge/agent 的控制面信令（走 ChanAgentCmd）。
// ReqID 为非零请求标识，用于 UDP 异步请求-应答精确匹配；0 表示无需关联的单向请求。
// JSON 字段顺序与名称由 scripts/gen-protocol.py --check 与 schema.json 严格核验。
type AgentCmd struct {
	ReqID       uint32     `json:"req_id,omitempty"`
	Op          string     `json:"op"`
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

// AgentRsp 是 树莓派 edge/agent -> PC 的控制面状态应答或主动广播（走 ChanAgentRsp）。
// ReqID == 0 表示车端主动状态广播；ReqID != 0 表示对应 AgentCmd 的精确应答。
// JSON 字段顺序与名称由 scripts/gen-protocol.py --check 与 schema.json 严格核验。
type AgentRsp struct {
	ReqID       uint32     `json:"req_id,omitempty"`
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
