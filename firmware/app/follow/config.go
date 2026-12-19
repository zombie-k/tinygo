//go:build tinygo

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// cfg 是跟随车的差速标定。它组装现有 control.Config，不改 akeman / arcade / tt。
// 底盘用 ArcadeMix。云台俯仰走已有的 DEV_STEERING，所以 HasSteeringServo 为真；
// 这个“转向舵机”在本固件里是摄像头俯仰，不是前轮。水平云台不占这条命令。
var cfg = control.Config{
	DefaultMode:      control.MODE_RC,
	Chassis:          control.CHASSIS_ARCADE,
	AllowAuto:        false, // 跟随不借用 Auto 的扫描和坦克转向
	AllowLink:        true,
	DisallowLine:     true, // follow 未接五路循迹传感器，禁止切入 MODE_AUTO_LINE
	HasSteeringServo: true,
	HasGimbal:        true, // 具备俯仰+水平二维云台，支持 CMD_STEERING_GIMBAL
	HasIMU:           false,
	HasEncoders:      true,
	HasSonarServo:    true,

	MaxLevel:        90,
	SteeringGainPct: 100,
	// 跟随模式视觉最大油门为 25；前向红外设为 0（直接停车），避免原 30>25 导致 IR 保护形同虚设。
	IRThrottleLimit: 0,

	ObstacleDistThresholdMM: 350, // 声呐 <350mm 停车；等于 350 仍可通行
	SonarValidWindowMs:      200,

	// 云台俯仰安全行程硬限位（与 PITCH_MIN_DEG..PITCH_MAX_DEG 保持精确联动），保护短 CSI 排线与机械端点。
	Servo: control.ServoConfig{
		MinPulseNs: PITCH_MIN_PULSE_NS,
		MidPulseNs: 1_500_000,
		MaxPulseNs: PITCH_MAX_PULSE_NS,
	},

	Speed: control.SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      370,
		MaxPulsesR:      370,
		EncoderSignL:    1,
		EncoderSignR:    1,
		MinPWM:          5,
		Kp:              150,
		Ki:              50,
		Kd:              0,
		SlewLimit:       30,
		StallPWM:        60,
		StallCycles:     20,
		ControlPeriodMs: 50,
	},

	StopOnLinkLoss:       true,
	LinkTimeoutMs:        500,
	OffboardObstacleGate: true,
}

var pins = board.Akeman

const (
	// pitchChannel 接二维云台俯仰轴（实板 PCA9685 ch3；若俯仰与水平接反可与 yawChannel 互换）。
	pitchChannel uint8 = 3
	// sonarChannel 接超声扫描舵机（默认 PCA9685 ch1，需避免与云台 ch2/3 冲突）。
	// Armed RC 下由 PS2 右摇杆 RY 驱动，Offboard/未武装下支持上位机 CMD_SONAR_SET_SERVO/SET_PULSE。
	sonarChannel uint8 = 1
	// HasSonarServoPWM=true 时向 PCA9685 sonarChannel 输出 PWM；false 时仅跳过舵机写，HC-SR04 仍用 PB10/11。
	HasSonarServoPWM = true
	// sonarServoTrimNs 是超声扫描舵机机械中位微调（ns，当前 +50µs 使 90°=1550µs）。
	sonarServoTrimNs int32 = 50_000
	// yawChannel 接二维云台水平轴（实板 PCA9685 ch2）。
	// 收到 CMD_STEERING_GIMBAL 时按 [YAW_MIN_DEG, YAW_MAX_DEG] 驱动；未收到或退出 Offboard 时回 90° 中位。
	yawChannel uint8 = 2

	// 云台俯仰机械软硬限位（以实车标定为准）：脉宽限位由角度常数推导，避免角度/脉宽两套口径漂移。
	PITCH_MIN_DEG      int   = 15
	PITCH_MAX_DEG      int   = 175
	PITCH_MIN_PULSE_NS int32 = 500_000 + 2_000_000*int32(PITCH_MIN_DEG)/180
	PITCH_MAX_PULSE_NS int32 = 500_000 + 2_000_000*int32(PITCH_MAX_DEG)/180
	PITCH_TRIM_DEG     int   = 0
	PITCH_INVERT       bool  = false // 俯仰舵机反向安装时设为 true（物理角 = 180 - 逻辑角）
	PITCH_CENTER_DEG   int   = 80    // 俯仰逻辑居中角（度，上电初始位与回中目标角）

	// 云台水平机械软硬限位（以实车标定为准）：[10°, 170°]，防水平旋转缠绕排线与顶死机械端点。
	YAW_MIN_DEG    int  = 10
	YAW_MAX_DEG    int  = 170
	YAW_TRIM_DEG   int  = 0
	YAW_INVERT     bool = true // 本车水平舵机倒装：硬件输出层取反，使 PS2/上位机统一保持“>90° 向右、<90° 向左”
	YAW_CENTER_DEG int  = 90   // 水平逻辑居中角（度，上电初始位与回中目标角）

	// 云台平滑与手动调试参数：10ms 主循环下每拍最多步进 1°（100°/s），防止失联回中猛甩；
	// RC 模式下按住 PS2 十字键每 20ms 步进 1°（50°/s），Circle / R3 一键回中。
	GIMBAL_SLEW_DEG_PER_TICK int   = 1
	GIMBAL_MANUAL_STEP_TICKS uint8 = 5

	MOTOR_HAS_STBY = false

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "follow"
)

var motorCalib = motor.Calib{
	InvertLeft:  false,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
