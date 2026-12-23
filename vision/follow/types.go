package follow

import (
	"time"

	"github.com/zombie-k/tinygo/vision/detect"
)

// Box / RawFrame / TargetProfile 均为 vision/detect 核心类型的类型别名：
// vision/follow 只依赖 detect 抽象契约，不依赖任何具体模型插件。
type (
	Box           = detect.Box
	Keypoint      = detect.Keypoint
	RawFrame      = detect.RawFrame
	TargetProfile = detect.TargetProfile
)

const (
	TargetPerson = detect.TargetPerson // 行人目标配置（约 1700mm 身高，用于 YOLO）
	TargetFace   = detect.TargetFace   // 人脸目标配置（约 220mm 脸高，用于 UltraFace）
)

// TrackMode 标识跟随控制器的水平/底盘协同工作模式。
type TrackMode string

const (
	// TrackChassis 是经典单轴俯仰模式（YawEnabled=false, ChassisFollowEnabled=true）：
	// 水平舵机锁在 90° 正前方，仅云台俯仰追目标，差速底盘直接根据图像水平误差转向。
	TrackChassis TrackMode = "chassis"

	// TrackGimbal 是纯二维云台模式（YawEnabled=true, ChassisFollowEnabled=false）：
	// Pitch + Yaw 双轴云台快速锁住目标居中，底盘油门与转向始终为 0（适合桌面追脸或先调云台内环）。
	TrackGimbal TrackMode = "gimbal"

	// TrackCascade 是二维云台 + 差速底盘串级协同跟随模式（YawEnabled=true, ChassisFollowEnabled=true）：
	// 快内环由 Pitch + Yaw 云台迅速锁定目标不丢视野；慢外环由底盘跟踪云台偏航角回正，
	// 并在云台大偏角时衰减油门/原地先转正，确保前向超声保护始终对准行进方向。
	TrackCascade TrackMode = "cascade"
)

// Command 是一拍要发给底盘与云台的控制结果。
//   - Throttle / Turn 进 CMD_CHASSIS_DRIVE；
//   - 当 YawSet 为真时，Pitch 与 Yaw 通过双轴原子帧 CMD_STEERING_GIMBAL（0x04）同步下发；
//   - 当 YawSet 为假且 PitchSet 为真时，Hub 仍走 0x04 并将水平角保持 90°；
//     CMD_STEERING_ANGLE（0x01）仅用于 ch0 转向舵机，二维云台不得走 0x01。
type Command struct {
	Throttle int8 // 底盘期望前进/后退油门 [-100,100]（正为前进）
	Turn     int8 // 底盘期望转向速度 [-100,100]（正为向右转）
	Seen     bool // 本拍是否处于有效跟踪状态（true=本拍看到有效目标，false=HOLD/RETURN/SCAN/IDLE）
	PitchSet bool // 本拍是否需要向固件更新俯仰舵机角
	Pitch    int  // 云台俯仰目标角（0..180°，90° 为水平）
	YawSet   bool // 本拍是否需要通过 CMD_STEERING_GIMBAL 同步下发水平云台角
	Yaw      int  // 云台水平偏航目标角（0..180°，90° 为正前方）
}

// SensorFeedback 承载外部（如 STM32 10Hz 遥测）注入的纯标量传感器状态，保持 vision/follow 零协议/零 CGo 依赖。
type SensorFeedback struct {
	Valid          bool   // 遥测快照是否新鲜有效；false 时忽略全部传感融合（保持纯视觉兼容）
	SonarValid     bool   // 超声测距是否有效（非 0xFFFF）
	SonarMM        uint16 // 前向超声距离（mm）
	SonarDegValid  bool   // 声呐舵机角是否有效（非 ANGLE_INVALID）
	SonarDeg       uint8  // 声呐舵机当前角（0..180°，90° 为正前）
	IRLeft         bool   // 左前向红外触发
	IRRight        bool   // 右前向红外触发
	FWObstacle     bool   // 固件已置 FLAG_OBSTACLE（350mm 硬急停门控）
	SteerAckermann bool   // 当前底盘是否为阿克曼（AK）转向策略
	HasSteerMode   bool   // SteerAckermann 字段是否已知（false 时默认按 AK 优先）
}

// Decision 记录单拍 UpdateDebug / UpdateWithSensors 的内部决策快照，供 PC 可视化调试窗口
// （cmd/follow-preview）、Qt HUD 与 3D 桥接服务直接渲染真实计算过程，并为 P1 绕障/脱困提供状态边界。
type Decision struct {
	State            string        // "TRACK" / "PAUSED" / "BLOCKED" / "VETO" / "HOLD" / "REACQUIRE" / "RETURN" / "SCAN" / "IDLE"
	Mode             TrackMode     // 当前生效的跟踪模式（chassis / gimbal / cascade）
	HasSelected      bool          // 本拍是否选中有效目标框
	SelectedIndex    int           // 选中框在 boxes 中的下标；-1 表示无
	RawSelected      Box           // 检测器本拍输出的原始选中框（未滤波，供可视化与滤波框对比）
	Selected         Box           // 经 One-Euro 滤波后实际参与控制律计算的目标框
	TrackLocked      bool          // 是否命中上一目标框的 IoU 连续性锁存
	HorizErr         float64       // 归一化水平误差 [-1, 1]（已过滞回死区）
	VertErr          float64       // 归一化垂直误差 [-1, 1]（已过滞回死区）
	HeightRatio      float64       // 实际有效高比（无关键点为 h/H；有 5/17 点时含瞳距/双肩等效高比）
	BoxDistMM        float64       // 单目视觉估距（mm）；<=0 表示不可用
	PitchDistMM      float64       // 俯仰角三角估距（mm）；<=0 表示不可用
	EffectiveDistMM  float64       // 参与油门与安全判定的有效距离（mm，融合视觉与正前超声）；<=0 表示不可用
	DistDisagree     bool          // 双估距相对误差是否超 DisagreeRatio
	BottomClipped    bool          // 框底边是否贴近画幅底（脚部出画）
	TopClipped       bool          // 框顶边是否贴近画幅顶（头部出画）
	PitchMoved       bool          // 本拍俯仰舵机是否移动
	YawMoved         bool          // 本拍水平舵机是否移动
	YawOffsetDeg     float64       // 云台水平相对车头正前的有符号偏角（右为正，度）
	ChassisYawErrDeg float64       // 串级外环过死区后的底盘追随偏航角误差（右为正，度）
	TurnP            float64       // 转向比例分量（诊断/仿真可视化）
	TurnD            float64       // 转向微分阻尼分量（诊断/仿真可视化）
	VelCX            float64       // 目标水平像素速度 (px/s)
	HasPredBox       bool          // 本拍是否生成了恒速预测框
	PredBox          Box           // Alpha-Beta 恒速预测框
	BlockReason      string        // 受阻原因："" / "sonar" / "ir" / "fw_gate"（State=="BLOCKED" 时非空）
	BlockedDuration  time.Duration // 持续处于 BLOCKED 状态的累计时长（供 P1 绕障 / VLM 脱困触发）
}
