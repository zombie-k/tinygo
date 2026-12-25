// Package follow 实现纯 Go、零 CGo 依赖的二维云台-底盘级联视觉跟随控制律，
// 并作为全栈唯一的 Command / Decision / Params / SensorFeedback JSON Schema 真相源。
//
// 依赖边界：仅依赖 vision/detect（严禁反向 import pkg/relay 或 pkg/transport）。
package follow

import (
	"math"
	"time"

	"github.com/zombie-k/tinygo/vision/detect"
)

type (
	Box           = detect.Box
	Keypoint      = detect.Keypoint
	RawFrame      = detect.RawFrame
	TargetProfile = detect.TargetProfile
)

const (
	TargetPerson = detect.TargetPerson
	TargetFace   = detect.TargetFace
)

// TrackMode 标识跟随控制器的水平云台/底盘协同模式。
type TrackMode string

const (
	TrackChassis TrackMode = "chassis"
	TrackGimbal  TrackMode = "gimbal"
	TrackCascade TrackMode = "cascade"
)

// Command 是单拍发往底盘与二维云台的控制指令（全栈唯一 JSON DTO）。
type Command struct {
	Throttle int8 `json:"throttle"`
	Turn     int8 `json:"turn"`
	Seen     bool `json:"seen,omitempty"`
	PitchSet bool `json:"pitch_set,omitempty"`
	Pitch    int  `json:"pitch"`
	YawSet   bool `json:"yaw_set,omitempty"`
	Yaw      int  `json:"yaw"`
}

// SensorFeedback 承载外部注入的纯标量传感状态（超声/前向红外/转向策略），保持零协议依赖。
type SensorFeedback struct {
	Valid          bool   `json:"valid"`
	SonarValid     bool   `json:"sonar_valid"`
	SonarMM        uint16 `json:"sonar_mm"`
	SonarDegValid  bool   `json:"sonar_deg_valid"`
	SonarDeg       uint8  `json:"sonar_deg"`
	IRLeft         bool   `json:"ir_left"`
	IRRight        bool   `json:"ir_right"`
	FWObstacle     bool   `json:"fw_obstacle"`
	SteerAckermann bool   `json:"steer_ackermann"`
	HasSteerMode   bool   `json:"has_steer_mode"`
}

// Decision 是单拍控制律内部诊断快照（全栈唯一 JSON DTO，直接供 relay / bridge / simstep 复用）。
type Decision struct {
	State            string        `json:"state"`
	Mode             TrackMode     `json:"mode"`
	HasSelected      bool          `json:"has_selected"`
	SelectedIndex    int           `json:"selected_index"`
	RawSelected      Box           `json:"raw_selected,omitempty"`
	Selected         Box           `json:"selected,omitempty"`
	TrackLocked      bool          `json:"track_locked"`
	HorizErr         float64       `json:"horiz_err"`
	VertErr          float64       `json:"vert_err"`
	HeightRatio      float64       `json:"height_ratio"`
	BoxDistMM        float64       `json:"box_dist_mm"`
	PitchDistMM      float64       `json:"pitch_dist_mm"`
	EffectiveDistMM  float64       `json:"effective_dist_mm"`
	DistDisagree     bool          `json:"dist_disagree"`
	BottomClipped    bool          `json:"bottom_clipped"`
	TopClipped       bool          `json:"top_clipped"`
	PitchMoved       bool          `json:"pitch_moved"`
	YawMoved         bool          `json:"yaw_moved"`
	YawOffsetDeg     float64       `json:"yaw_offset_deg"`
	ChassisYawErrDeg float64       `json:"chassis_yaw_err_deg"`
	TurnP            float64       `json:"turn_p"`
	TurnD            float64       `json:"turn_d"`
	VelCX            float64       `json:"vel_cx"`
	HasPredBox       bool          `json:"has_pred_box,omitempty"`
	PredBox          Box           `json:"pred_box,omitempty"`
	BlockReason      string        `json:"block_reason,omitempty"`
	BlockedDuration  time.Duration `json:"blocked_duration,omitempty"`
}

func finiteOrZero(v float64) float64 {
	if math.IsNaN(v) || math.IsInf(v, 0) {
		return 0
	}
	return v
}

// Sanitize 清洗 Decision 内全部浮点字段与检测框，防止 NaN/Inf 导致 JSON 序列化失败。
func (d Decision) Sanitize() Decision {
	d.RawSelected = detect.SanitizeBox(d.RawSelected)
	d.Selected = detect.SanitizeBox(d.Selected)
	d.PredBox = detect.SanitizeBox(d.PredBox)
	d.HorizErr = finiteOrZero(d.HorizErr)
	d.VertErr = finiteOrZero(d.VertErr)
	d.HeightRatio = finiteOrZero(d.HeightRatio)
	d.BoxDistMM = finiteOrZero(d.BoxDistMM)
	d.PitchDistMM = finiteOrZero(d.PitchDistMM)
	d.EffectiveDistMM = finiteOrZero(d.EffectiveDistMM)
	d.YawOffsetDeg = finiteOrZero(d.YawOffsetDeg)
	d.ChassisYawErrDeg = finiteOrZero(d.ChassisYawErrDeg)
	d.TurnP = finiteOrZero(d.TurnP)
	d.TurnD = finiteOrZero(d.TurnD)
	d.VelCX = finiteOrZero(d.VelCX)
	return d
}
