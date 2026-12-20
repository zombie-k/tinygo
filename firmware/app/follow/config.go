//go:build tinygo

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

const caps control.Caps = control.CAP_GIMBAL |
	control.CAP_ENCODERS |
	control.CAP_IR |
	control.CAP_SONAR_SERVO |
	control.CAP_OFFBOARD

// cfg 是跟随车的差速 + 二维云台标定：CAP_GIMBAL 与前轮转向能力 CAP_STEER_SERVO 正交，
// DEV_STEERING 协议命令通过 CAP_GIMBAL 路由至云台俯仰，无需再伪装成前轮转向舵机。
var cfg = control.Config{
	DefaultMode:  control.MODE_RC,
	Caps:         caps,
	DefaultSteer: control.STEER_ARCADE,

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
	Gimbal: control.GimbalConfig{
		PitchMin:        PITCH_MIN_DEG,
		PitchMax:        PITCH_MAX_DEG,
		PitchCenter:     PITCH_CENTER_DEG,
		PitchTrim:       PITCH_TRIM_DEG,
		PitchInvert:     PITCH_INVERT,
		YawMin:          YAW_MIN_DEG,
		YawMax:          YAW_MAX_DEG,
		YawCenter:       YAW_CENTER_DEG,
		YawTrim:         YAW_TRIM_DEG,
		YawInvert:       YAW_INVERT,
		SlewDegPerTick:  GIMBAL_SLEW_DEG_PER_TICK,
		ManualStepTicks: GIMBAL_MANUAL_STEP_TICKS,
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

var pins = board.PCB

const (
	// pitchChannel 接二维云台俯仰轴（实板 PCA9685 ch3；若俯仰与水平接反可与 yawChannel 互换）。
	pitchChannel uint8 = 3
	// sonarChannel 接超声扫描舵机（默认 PCA9685 ch1，需避免与云台 ch2/3 冲突）。
	// Armed RC 下由 PS2 右摇杆 RX 驱动，Offboard/未武装下支持上位机 CMD_SONAR_SET_SERVO/SET_PULSE。
	sonarChannel uint8 = 1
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

	// 云台平滑与手动调试参数：10ms 主循环下每拍最多步进 2°（200°/s），防止失联回中猛甩；
	// RC 模式下按住 PS2 十字键每 20ms 步进 1°（50°/s，ManualStepTicks=2），○ 一键回中。
	GIMBAL_SLEW_DEG_PER_TICK int   = 2
	GIMBAL_MANUAL_STEP_TICKS uint8 = 2

	MOTOR_HAS_STBY = false

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "follow"
)

var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
