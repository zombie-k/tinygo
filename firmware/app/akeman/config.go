//go:build tinygo

// 本文件是 AkeMan 全功能双模车（阿克曼/差速）的实车标定常量：
//   - 前轮转向舵机 ch0 + 声呐舵机 ch1 + 二维相机云台 ch2(Yaw)/ch3(Pitch)；
//   - 云台 Pitch 水平中位全栈统一为 75°（1333 µs）；
//   - 速度环采用千分比 ‰ 归一化误差量纲（与 MaxPulses 解耦）；
//   - 补齐 AutoAvoid 巡航与 DriveDistance 共用的 HeadingHoldConfig。
package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// caps 是 AkeMan 编译期能力位掩码（含前轮转向舵机与二维云台），以常量传入 runtime.App.Run 触发 LLVM DCE。
const caps control.Caps = control.CAP_STEER_SERVO |
	control.CAP_GIMBAL |
	control.CAP_IMU |
	control.CAP_ENCODERS |
	control.CAP_LINE |
	control.CAP_IR |
	control.CAP_SONAR_SERVO |
	control.CAP_AUTO_AVOID |
	control.CAP_OFFBOARD

var cfg = control.Config{
	DefaultMode:  control.MODE_RC,
	Caps:         caps,
	DefaultSteer: control.STEER_ACKERMANN,

	MaxLevel:        90,
	SteeringGainPct: 100,

	// ch0 前轮转向舵机标定：中位 1500 µs + Trim 50 µs = 1550 µs，物理端点 [1167, 1833] µs。
	SteerServo: control.ServoConfig{
		MinPulseUs: 1167,
		MidPulseUs: 1500,
		MaxPulseUs: 1833,
		TrimUs:     50,
	},
	// ch1 声呐扫描舵机标定：全行程 500..2500 µs，中位微调 +50 µs（90° = 1550 µs）。
	SonarServo: control.ServoConfig{
		TrimUs: 50,
	},
	// ch2(Yaw)/ch3(Pitch) 二维相机云台标定：Pitch 水平中位全栈统一 75°（1333 µs）。
	Gimbal: control.GimbalConfig{
		Pitch: control.ServoConfig{
			MinPulseUs: 500 + (2000*15+90)/180,  // 15° (667 µs)
			MidPulseUs: 500 + (2000*75+90)/180,  // 75° (1333 µs)
			MaxPulseUs: 500 + (2000*175+90)/180, // 175° (2444 µs)
			TrimUs:     0,
			Invert:     false,
		},
		Yaw: control.ServoConfig{
			MinPulseUs: 500 + (2000*10+90)/180,  // 10° (611 µs)
			MidPulseUs: 1500,                    // 90° (1500 µs)
			MaxPulseUs: 500 + (2000*170+90)/180, // 170° (2389 µs)
			TrimUs:     0,
			Invert:     true, // 水平舵机倒装：硬件输出镜像，逻辑保持 >90° 向右、<90° 向左
		},
		SlewDegPerTick:  2, // 2°/10ms = 200°/s
		ManualStepTicks: 2, // RC 十字键 20ms/° = 50°/s
	},
	IRThrottleLimit: 30,

	Avoid: control.AvoidConfig{
		ObstacleDistThresholdMM: 350,
		SonarValidWindowMs:      200,
		SonarPeriodMs:           60,  // 与 60ms 触发周期对齐
		SonarMuteBaseMs:         20,  // 跨角基础静音窗
		SonarMuteMsPerDeg:       2,   // 每度附加静音窗
		SonarMuteMaxMs:          220, // 单次静音上限
		ScanSettleMs:            380, // 对齐 90° 跳变 muteMs(200) + 3×60 = 380ms
		CooldownMs:              300,
		Prefer45HysteresisMM:    100,
		TankTurnSpeedPct:        50,
		Turn45TimeoutMs:         2500,
		Turn90TimeoutMs:         3000,
		Turn180TimeoutMs:        4000,
		TurnToleranceCentiDeg:   150, // ±1.50° 闭环收敛容差
		YawSign:                 1,   // 与 AppSpec.IMUYawSign 统一 CCW 为正
		Heading: control.HeadingHoldConfig{
			Kp:               85,
			Ki:               15,
			Kd:               90,
			DeadbandCentiDeg: 150,
			MaxTurn:          15,
		},
	},

	Line: control.LineConfig{
		Kp:          300,
		Ki:          0,
		Kd:          800,
		MaxIntegral: 100000,
		LostMs:      200,
		LostPolicy:  control.LOST_LINE_SEARCH_THEN_STOP,
		Order:       control.LINE_TRACKING1_LEFTMOST,
	},

	// 速度环：误差归一化至 ‰（千分比，与 MaxPulses 解耦），50ms 固定斜坡节拍。
	Speed: control.SpeedConfig{
		Enabled:      true,
		MaxPulsesL:   422,
		MaxPulsesR:   418,
		EncoderSignL: 1,
		EncoderSignR: 1,
		MinPWM:       5,
		Kp:           750, // 归一化 ×1000（0.75 %PWM / %SpeedErr）
		Ki:           200, // 归一化条件积分
		Kd:           0,
		SlewLimit:    25, // 每 50ms 最多变化 25%
		StallPWM:     60,
		StallCycles:  20,
	},

	StopOnLinkLoss:       true,
	LinkTimeoutMs:        500,
	OffboardObstacleGate: true,
}

var pins = board.PCB

const (
	FIRMWARE_VERSION = "v2.0"
	MOTOR_HAS_STBY   = false // PCB V2 STBY 硬件上拉 3.3V
)

var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
