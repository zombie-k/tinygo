package follow

import (
	"fmt"
	"strings"
	"time"
)

// DefaultForwardPitchDeg 是全栈统一的 AkeMan 云台 Pitch 水平中位角（75°，与 akeman/config.go 严格对齐）。
const DefaultForwardPitchDeg = 75

// Params 是视觉跟随控制律的全部可调参数（带规范 snake_case JSON 标签，可直接 JSON patch）。
type Params struct {
	// 画面与底盘基础控制
	FrameW               float64       `json:"frame_w"`
	FrameH               float64       `json:"frame_h"`
	MaxThrottle          int8          `json:"max_throttle"`
	MinMoveThrottle      int8          `json:"min_move_throttle"`
	MaxTurn              int8          `json:"max_turn"`
	MaxSpotTurn          int8          `json:"max_spot_turn"`
	TurnGain             float64       `json:"turn_gain"`
	TurnKd               float64       `json:"turn_kd"`
	Deadzone             float64       `json:"deadzone"`
	NearHeight           float64       `json:"near_height"`
	FarHeight            float64       `json:"far_height"`
	MinHeight            float64       `json:"min_height"`
	StopDistMM           float64       `json:"stop_dist_mm"`
	CruiseDistMM         float64       `json:"cruise_dist_mm"`
	TorsoWidthMM         float64       `json:"torso_width_mm"`
	MinScore             float64       `json:"min_score"`
	LostAfter            time.Duration `json:"lost_after"`
	ReacquireDuration    time.Duration `json:"reacquire_duration"`
	ReacquireTurnEnabled bool          `json:"reacquire_turn_enabled"`
	GesturePauseEnabled  bool          `json:"gesture_pause_enabled"`

	// C1 树莓派侧遥测融合防撞
	SonarSlowDistMM     float64       `json:"sonar_slow_dist_mm"`
	SonarStopDistMM     float64       `json:"sonar_stop_dist_mm"`
	SonarReleaseDistMM  float64       `json:"sonar_release_dist_mm"`
	SonarDropHold       time.Duration `json:"sonar_drop_hold"`
	SonarForwardHalfDeg int           `json:"sonar_forward_half_deg"`
	IRReleaseDebounce   time.Duration `json:"ir_release_debounce"`

	// 云台俯仰与双估距
	ForwardPitch      int           `json:"forward_pitch"` // 前视水平中位角（度），全栈统一 75°
	MinPitch          int           `json:"min_pitch"`
	MaxPitch          int           `json:"max_pitch"`
	PitchStep         int           `json:"pitch_step"`
	PitchMaxDegPerSec float64       `json:"pitch_max_deg_per_sec"`
	PitchGain         float64       `json:"pitch_gain"`
	PitchKd           float64       `json:"pitch_kd"`
	VertDeadzone      float64       `json:"vert_deadzone"`
	PitchHold         time.Duration `json:"pitch_hold"`
	LevelPitch        int           `json:"level_pitch"` // 镜头物理水平对应俯仰角（度），与 ForwardPitch 独立标定
	PitchSign         float64       `json:"pitch_sign"`
	CamHeightMM       float64       `json:"cam_height_mm"`
	TorsoCenterMM     float64       `json:"torso_center_mm"`
	PersonHeightMM    float64       `json:"person_height_mm"`
	VFOVDeg           float64       `json:"vfov_deg"` // 相机垂直视场角（度，可按镜头配置，默认 33.1°）
	DisagreeRatio     float64       `json:"disagree_ratio"`
	MinPitchDeg       float64       `json:"min_pitch_deg"`

	// 二维云台水平轴与串级外环
	YawEnabled            bool    `json:"yaw_enabled"`
	ChassisFollowEnabled  bool    `json:"chassis_follow_enabled"`
	ForwardYaw            int     `json:"forward_yaw"`
	MinYaw                int     `json:"min_yaw"`
	MaxYaw                int     `json:"max_yaw"`
	YawStep               int     `json:"yaw_step"`
	YawMaxDegPerSec       float64 `json:"yaw_max_deg_per_sec"`
	YawGain               float64 `json:"yaw_gain"`
	YawKd                 float64 `json:"yaw_kd"`
	GimbalDeadzone        float64 `json:"gimbal_deadzone"`
	YawSign               float64 `json:"yaw_sign"`
	ChassisYawDeadzoneDeg float64 `json:"chassis_yaw_deadzone_deg"`
	ChassisYawGain        float64 `json:"chassis_yaw_gain"`
	ChassisYawKd          float64 `json:"chassis_yaw_kd"`
	ChassisTurnOnlyYawDeg float64 `json:"chassis_turn_only_yaw_deg"`

	// 三层连续时间防抖滤波
	BoxFilterMinCutoff     float64 `json:"box_filter_min_cutoff"`
	BoxFilterBeta          float64 `json:"box_filter_beta"`
	BoxFilterDCutoff       float64 `json:"box_filter_d_cutoff"`
	DeadzoneHysteresis     float64 `json:"deadzone_hysteresis"`
	ThrottleMaxAccelPerSec float64 `json:"throttle_max_accel_per_sec"`
	ThrottleMaxDecelPerSec float64 `json:"throttle_max_decel_per_sec"`

	// 定时主动云台扫描
	ScanInterval     time.Duration `json:"scan_interval"`
	ScanHalfRangeDeg int           `json:"scan_half_range_deg"`
	ScanDegPerSec    float64       `json:"scan_deg_per_sec"`
	ScanDwell        time.Duration `json:"scan_dwell"`
}

// DefaultParams 返回全身行人跟随（YOLO / YOLO26-pose）的默认参数（ForwardPitch=75°、GesturePauseEnabled=false）。
func DefaultParams(frameW, frameH float64) Params {
	const personMM = 1700
	return Params{
		FrameW: frameW, FrameH: frameH,
		MaxThrottle:          45,
		MinMoveThrottle:      18,
		MaxTurn:              90,
		MaxSpotTurn:          42,
		TurnGain:             70,
		TurnKd:               8,
		Deadzone:             0.06,
		NearHeight:           0.55,
		FarHeight:            0.18,
		MinHeight:            0.08,
		StopDistMM:           1150,
		CruiseDistMM:         2400,
		TorsoWidthMM:         450,
		MinScore:             0.45,
		LostAfter:            500 * time.Millisecond,
		ReacquireDuration:    2500 * time.Millisecond,
		ReacquireTurnEnabled: false,
		GesturePauseEnabled:  false,

		SonarSlowDistMM:     900,
		SonarStopDistMM:     500,
		SonarReleaseDistMM:  660,
		SonarDropHold:       500 * time.Millisecond,
		SonarForwardHalfDeg: 10,
		IRReleaseDebounce:   400 * time.Millisecond,

		ForwardPitch:      DefaultForwardPitchDeg,
		MinPitch:          15,
		MaxPitch:          175,
		PitchStep:         2,
		PitchMaxDegPerSec: 60,
		PitchGain:         50,
		PitchKd:           10.0,
		VertDeadzone:      0.06,
		PitchHold:         500 * time.Millisecond,
		LevelPitch:        90,
		PitchSign:         1,
		CamHeightMM:       200,
		TorsoCenterMM:     personMM / 2,
		PersonHeightMM:    personMM,
		VFOVDeg:           33.1,
		DisagreeRatio:     0.40,
		MinPitchDeg:       5,

		YawEnabled:            false,
		ChassisFollowEnabled:  true,
		ForwardYaw:            90,
		MinYaw:                10,
		MaxYaw:                170,
		YawStep:               3,
		YawMaxDegPerSec:       80,
		YawGain:               65,
		YawKd:                 14.0,
		GimbalDeadzone:        0.08,
		YawSign:               1,
		ChassisYawDeadzoneDeg: 8,
		ChassisYawGain:        2.8,
		ChassisYawKd:          0.20,
		ChassisTurnOnlyYawDeg: 55,

		BoxFilterMinCutoff:     1.2,
		BoxFilterBeta:          5.0,
		BoxFilterDCutoff:       1.0,
		DeadzoneHysteresis:     0.5,
		ThrottleMaxAccelPerSec: 65.0,
		ThrottleMaxDecelPerSec: 120.0,

		ScanInterval:     10 * time.Second,
		ScanHalfRangeDeg: 60,
		ScanDegPerSec:    30.0,
		ScanDwell:        400 * time.Millisecond,
	}
}

// DefaultFaceParams 返回人脸检测模型（UltraFace / YuNet / SCRFD）预设：
// 按成年人脸高 220mm、站立脸中心 1550mm 标定，沿用默认可配 VFOVDeg（33.1°，可按实装镜头覆盖）。
func DefaultFaceParams(frameW, frameH float64) Params {
	p := DefaultParams(frameW, frameH)
	p.NearHeight = 0.28
	p.FarHeight = 0.08
	p.MinHeight = 0.04
	p.MinScore = 0.55
	p.PersonHeightMM = 220
	p.TorsoCenterMM = 1550
	p.TorsoWidthMM = 0
	return p
}

// DefaultParamsForTarget 根据目标语义返回默认控制律参数。
func DefaultParamsForTarget(target TargetProfile, frameW, frameH float64) Params {
	if target == TargetFace {
		return DefaultFaceParams(frameW, frameH)
	}
	return DefaultParams(frameW, frameH)
}

// NormalizeTrackMode 解析并校验跟踪模式字符串。
func NormalizeTrackMode(raw string) (TrackMode, error) {
	switch strings.ToLower(strings.TrimSpace(raw)) {
	case "", "chassis", "1d":
		return TrackChassis, nil
	case "gimbal", "pan-tilt", "pantilt", "2d":
		return TrackGimbal, nil
	case "cascade", "follow", "2d-follow":
		return TrackCascade, nil
	default:
		return "", fmt.Errorf("unsupported track mode %q (want chassis, gimbal, or cascade)", raw)
	}
}

func (p *Params) ApplyTrackMode(mode TrackMode) {
	switch mode {
	case TrackGimbal:
		p.YawEnabled = true
		p.ChassisFollowEnabled = false
	case TrackCascade:
		p.YawEnabled = true
		p.ChassisFollowEnabled = true
	default:
		p.YawEnabled = false
		p.ChassisFollowEnabled = true
	}
}

func (p Params) TrackMode() TrackMode {
	if !p.YawEnabled {
		return TrackChassis
	}
	if !p.ChassisFollowEnabled {
		return TrackGimbal
	}
	return TrackCascade
}

// EffectiveDeadzone 返回当前模式下唯一生效的水平/垂直死区半径（统一控制与 HUD 口径）。
func (p Params) EffectiveDeadzone() (hDZ, vDZ float64) {
	hDZ, vDZ = p.Deadzone, p.VertDeadzone
	if p.YawEnabled && p.GimbalDeadzone > 0 {
		hDZ = max(hDZ, p.GimbalDeadzone)
		vDZ = max(vDZ, p.GimbalDeadzone)
	}
	return hDZ, vDZ
}
