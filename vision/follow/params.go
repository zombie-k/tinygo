package follow

import (
	"fmt"
	"strings"
	"time"
)

// Params 是视觉跟随控制律的全部可调常数。
// 分成四大块：底盘油门/转向、云台俯仰与双估距、二维水平云台与串级外环、三层防抖滤波。
type Params struct {
	// ---- 画面与底盘基础控制 ----
	// FrameW、FrameH 是采集画面的宽和高（像素）。误差归一化到 [-1, 1]，与模型输入尺寸无关。
	FrameW, FrameH float64
	// MaxThrottle 是跟随油门上限（协议 int8，0..MaxThrottle，不发倒车）。
	MaxThrottle int8
	// MinMoveThrottle 是需要前进时的起步油门下限（避开低速爬行与阿克曼前轮打舵死区）；<=0 关闭。
	MinMoveThrottle int8
	// MaxTurn 是行进转向绝对值上限（右为正：人在画面右边或云台向右偏时 Turn > 0，左轮更快）。
	MaxTurn int8
	// MaxSpotTurn 是零油门原地转向（Throttle==0）的转向幅值上限，防后轮差速猛甩丢失视野；<=0 沿用 MaxTurn。
	MaxSpotTurn int8
	// TurnGain 是单轴模式（YawEnabled=false）下水平误差到转向刻度的比例增益。
	TurnGain float64
	// TurnKd 是连续时间水平误差微分阻尼增益（转向刻度·秒），跨 5–60fps 按真实 dt 归一化。
	TurnKd float64
	// Deadzone 是水平误差死区外门槛（[-1, 1]）。
	Deadzone float64
	// NearHeight / FarHeight / MinHeight 是框高占画面高比例 (0..1)：
	//   MinHeight 过滤过矮噪点；当 StopDistMM<=0 时回退用 NearHeight/FarHeight 映射油门。
	NearHeight float64
	FarHeight  float64
	MinHeight  float64
	// StopDistMM / CruiseDistMM 是物理距离制油门映射（mm，基于 Params.VFOVDeg 针孔换算）：
	//   <= StopDistMM 停稳（Throttle=0），>= CruiseDistMM 封顶 MaxThrottle，区间线性映射 [MinMoveThrottle, MaxThrottle]。
	//   StopDistMM <= 0 时回退旧框高比映射（NearHeight / FarHeight）。
	StopDistMM   float64
	CruiseDistMM float64
	// TorsoWidthMM 是无关键点行人框在裁切/坐姿时的躯干宽度代理参考值（mm），默认 450mm；<=0 禁用宽代理。
	TorsoWidthMM float64
	// MinScore 是目标检测置信度下限。
	MinScore float64
	// LostAfter 是丢目标后的油门/转向保持时长，用于跨过瞬时漏检；满此时间后进入 REACQUIRE。
	LostAfter time.Duration
	// ReacquireDuration 是超过 LostAfter 后云台定向抬头/侧探重捕的保持时长（默认 2.5s，与 LostAfter=0.5s 合计 3.0s）；
	// <=0 时退回旧版 PitchHold 静止保持后直接 RETURN。
	ReacquireDuration time.Duration
	// ReacquireTurnEnabled 控制 REACQUIRE 期间是否允许车体朝消失侧限幅原地转向（方案 D1）；默认 false（方案 D2 车体静止）。
	ReacquireTurnEnabled bool
	// GesturePauseEnabled 控制是否启用 17 点“举手过头顶 0.5s”切换 PAUSED；默认 false 防室内日常动作误锁死。
	GesturePauseEnabled bool

	// ---- 树莓派侧遥测融合防撞（方案 C1，固件零改动） ----
	SonarSlowDistMM     float64       // 正前超声低于此距离开始线性减速（mm，默认 900）
	SonarStopDistMM     float64       // 正前超声低于等于此距离软刹停（mm，默认 500）
	SonarReleaseDistMM  float64       // 正前超声软刹停后的滞回恢复距离（mm，默认 660）
	SonarDropHold       time.Duration // 近距丢回波（0xFFFF）防穿透保持时长（默认 500ms）
	SonarForwardHalfDeg int           // 判定声呐正前的角度半窗（相对 90°，默认 10° 即 [80°,100°]）
	IRReleaseDebounce   time.Duration // 前向 IR 释放防抖时长（默认 400ms）

	// ---- 云台俯仰（Pitch）与单目双估距 ----
	ForwardPitch      int           // 前视俯仰角（度），默认 65（与 akeman/config.go 对齐）
	MinPitch          int           // 俯仰机械下限（度），默认 15
	MaxPitch          int           // 俯仰机械上限（度），默认 175
	PitchStep         int           // 退化单拍最大步长（度，首帧或 dt<5ms 单测回退）
	PitchMaxDegPerSec float64       // 俯仰最大角速度（°/s），默认 60°/s，帧率无关
	PitchGain         float64       // 垂直误差 [-1, 1] 到俯仰角速度的连续时间比例增益（°/s），默认 50
	PitchKd           float64       // 垂直误差变化率的连续时间微分阻尼（°），提前减速抵消视觉+舵机延迟，默认 10.0
	VertDeadzone      float64       // 垂直误差死区外门槛（[-1, 1]）
	PitchHold         time.Duration // 油门归零后，俯仰/水平云台再保持最后角度的时长，之后平滑回中
	LevelPitch        int           // 镜头水平对应的俯仰舵机角（度），默认 90
	PitchSign         float64       // 俯仰角度增大方向：+1 表示读数变大为低头
	CamHeightMM       float64       // 镜头离地高度（mm）
	TorsoCenterMM     float64       // 目标框中心离地高度（mm）：全身框约身高一半，人脸框约 1550mm
	PersonHeightMM    float64       // 目标框对应的真实物理高度（mm）：全身 1700mm，人脸 220mm
	VFOVDeg           float64       // 镜头垂直视场角（度），默认 33.1°
	DisagreeRatio     float64       // |俯仰估距 - 框高估距| / 框高估距 超过此值触发 VETO 锁油门为 0
	MinPitchDeg       float64       // 俯角绝对值小于此值时 tan 不可靠，跳过俯仰估距核对

	// ---- 二维云台水平轴（Yaw）与底盘串级外环 ----
	// 两种开关正交组合出三种模式：
	//   - YawEnabled=false, ChassisFollowEnabled=true  -> TrackChassis（单轴俯仰 + 底盘直追 horizErr）
	//   - YawEnabled=true,  ChassisFollowEnabled=false -> TrackGimbal （纯二维云台，底盘静止）
	//   - YawEnabled=true,  ChassisFollowEnabled=true  -> TrackCascade（云台快内环 + 底盘追云台偏角慢外环）
	YawEnabled            bool    // 是否启用水平云台轴（PCA9685 ch2，走 CMD_STEERING_GIMBAL）
	ChassisFollowEnabled  bool    // 是否允许底盘输出油门/转向（设为 false 即为纯桌面二维云台模式）
	ForwardYaw            int     // 云台正前方中位角（度），默认 90
	MinYaw                int     // 水平云台机械软限位下限（度），默认 10（与固件 YAW_MIN_DEG 双端防护）
	MaxYaw                int     // 水平云台机械软限位上限（度），默认 170（与固件 YAW_MAX_DEG 双端防护）
	YawStep               int     // 退化单拍最大步长（度，首帧或 dt<5ms 合成单测回退），默认 3
	YawMaxDegPerSec       float64 // 水平云台最大角速度（°/s），默认 80°/s（快于底盘以实现带宽分离，低于固件 200°/s 上限）
	YawGain               float64 // 水平误差 [-1, 1] 到水平角速度的连续时间比例增益（°/s），默认 65
	YawKd                 float64 // 水平误差变化率的连续时间微分阻尼（°），提前减速消除延迟过冲，默认 14.0
	GimbalDeadzone        float64 // 云台双轴死区外门槛（[-1, 1]），默认 0.08（大于 1° 舵机量化步长，防中心微抖）
	YawSign               float64 // 水平角度方向：+1 表示读数变大镜头向右转；-1 表示反向安装
	ChassisYawDeadzoneDeg float64 // 串级外环底盘偏角死区外门槛（度），默认 8°（小幅转头不惊动底盘）
	ChassisYawGain        float64 // 串级外环：每度云台偏角对应的底盘转向比例增益，默认 1.4
	ChassisYawKd          float64 // 串级外环：云台偏角变化率的连续时间微分阻尼（转向刻度·秒/度），默认 0.20
	ChassisTurnOnlyYawDeg float64 // 安全保护：|云台偏角| >= 此值（度，默认 35°）时油门归零先转正；akeman 在 MODE_OFFBOARD 下零油门纯转向由固件自动切后轮差速原地转

	// ---- 三层连续时间防抖滤波 ----
	BoxFilterMinCutoff     float64 // One-Euro 静止最小截止频率（Hz），默认 1.2；<=0 关闭框滤波
	BoxFilterBeta          float64 // One-Euro 归一化速度响应斜率，默认 5.0
	BoxFilterDCutoff       float64 // One-Euro 导数低通截止频率（Hz），默认 1.0
	DeadzoneHysteresis     float64 // 施密特死区退出滞回比 (0,1)，默认 0.5（内门槛 = 外门槛 × 0.5）
	ThrottleMaxAccelPerSec float64 // 油门最大加速爬坡率（刻度/秒），默认 35.0；<=0 不限
	ThrottleMaxDecelPerSec float64 // 非零目标下的油门减速变化率（刻度/秒），默认 120.0；目标为 0 立即急停

	// ---- 丢目标/待机定时云台扫描（仅 YawEnabled=true 且未 PAUSED 时生效） ----
	// 无目标回中待机（含开机未见目标 IDLE）每满 ScanInterval 执行一轮水平左右扫描（首侧→端点微停→对侧→端点微停→回中）；
	// 扫完未发现目标则回中静置等待下一周期；期间捕捉到目标立即切回 TRACK。
	ScanInterval     time.Duration // 定时扫描间隔（默认 10s；<=0 关闭定时扫描）
	ScanHalfRangeDeg int           // 相对 ForwardYaw 的单侧扫描幅度（度，默认 80°，受 [MinYaw, MaxYaw] 夹紧）
	ScanDegPerSec    float64       // 扫描水平角速度（°/s，默认 30°/s；<=0 时回退默认 30°/s）
	ScanDwell        time.Duration // 左右端点停顿时间（默认 400ms，给检测器 2~3 帧清晰画面；<=0 不停顿）
}

// DefaultParams 返回全身行人跟随（YOLO）的默认控制律参数。
// 默认保持 YawEnabled=false, ChassisFollowEnabled=true（TrackChassis），完全向后兼容。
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

		ForwardPitch:      65,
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

// DefaultFaceParams 是人脸检测模型（如 UltraFace）专用的控制律预设。
// 按真实成年人脸高 220mm、站立脸中心 1550mm、VFOV=67° 标定框高阈值与置信度，
// 避免套用全身参数导致双估距误判 VETO。
func DefaultFaceParams(frameW, frameH float64) Params {
	p := DefaultParams(frameW, frameH)
	p.NearHeight = 0.28
	p.FarHeight = 0.08
	p.MinHeight = 0.04
	p.MinScore = 0.55
	p.PersonHeightMM = 220
	p.TorsoCenterMM = 1550
	p.TorsoWidthMM = 0 // 人脸框不使用全身躯干宽代理
	return p
}

// DefaultParamsForTarget 根据检测器声明的目标语义返回对应的默认控制律参数。
func DefaultParamsForTarget(target TargetProfile, frameW, frameH float64) Params {
	switch target {
	case TargetFace:
		return DefaultFaceParams(frameW, frameH)
	default:
		return DefaultParams(frameW, frameH)
	}
}

// NormalizeTrackMode 解析并校验跟踪模式字符串（不区分大小写）：
//   - "" / "chassis" / "1d" -> TrackChassis
//   - "gimbal" / "pan-tilt" / "2d" -> TrackGimbal
//   - "cascade" / "follow" / "2d-follow" -> TrackCascade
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

// ApplyTrackMode 将 TrackMode 映射到 Params 的 YawEnabled 与 ChassisFollowEnabled 开关。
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

// TrackMode 返回当前 Params 开关组合对应的规范 TrackMode。
func (p Params) TrackMode() TrackMode {
	if !p.YawEnabled {
		return TrackChassis
	}
	if !p.ChassisFollowEnabled {
		return TrackGimbal
	}
	return TrackCascade
}

// EffectiveDeadzone 返回当前模式下实际生效的水平与垂直死区半径（归一化到 [0, 1]）。
// 启用二维云台且配置了更大的 GimbalDeadzone 时，双方向同步展开至 GimbalDeadzone。
func (p Params) EffectiveDeadzone() (hDZ, vDZ float64) {
	hDZ, vDZ = p.Deadzone, p.VertDeadzone
	if p.YawEnabled && p.GimbalDeadzone > 0 {
		hDZ = max(hDZ, p.GimbalDeadzone)
		vDZ = max(vDZ, p.GimbalDeadzone)
	}
	return hDZ, vDZ
}
