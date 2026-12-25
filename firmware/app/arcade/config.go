//go:build tinygo

// 本文件是 Arcade 全功能差速固件的实车标定常量：
//   - 不装配前轮转向舵机（CAP_STEER_SERVO = 0），编译期常量 caps 触发 LLVM 真 DCE 裁剪 TurnPulseUs 等死代码；
//   - 保留编码器闭环（支持动态切换开环斜坡）、MPU6050 IMU、5 路循迹、自动避障与二维云台。
package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// caps 开启除 CAP_STEER_SERVO 外的全部外设能力（前轮转向代码在编译期由 LLVM DCE 彻底移除）。
const caps control.Caps = control.CAP_GIMBAL |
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
	DefaultSteer: control.STEER_ARCADE,

	MaxLevel:        90,
	SteeringGainPct: 100,
	SteerServo:      control.ServoConfig{},
	SonarServo: control.ServoConfig{
		TrimUs: 50,
	},
	Gimbal: control.GimbalConfig{
		Pitch: control.ServoConfig{
			MinPulseUs: 500 + (2000*15+90)/180,  // 15° (667 µs)
			MidPulseUs: 500 + (2000*80+90)/180,  // 80° (1389 µs)
			MaxPulseUs: 500 + (2000*175+90)/180, // 175° (2444 µs)
			TrimUs:     0,
			Invert:     false,
		},
		Yaw: control.ServoConfig{
			MinPulseUs: 500 + (2000*10+90)/180,  // 10° (611 µs)
			MidPulseUs: 1500,                    // 90° (1500 µs)
			MaxPulseUs: 500 + (2000*170+90)/180, // 170° (2389 µs)
			TrimUs:     0,
			Invert:     true,
		},
		SlewDegPerTick:  2,
		ManualStepTicks: 2,
	},
	IRThrottleLimit: 30,

	Avoid: control.AvoidConfig{
		ObstacleDistThresholdMM: 350,
		SonarValidWindowMs:      200,
		SonarPeriodMs:           60,
		SonarMuteBaseMs:         20,
		SonarMuteMsPerDeg:       2,
		SonarMuteMaxMs:          220,
		ScanSettleMs:            380,
		CooldownMs:              300,
		Prefer45HysteresisMM:    100,
		TankTurnSpeedPct:        35,
		Turn45TimeoutMs:         1500,
		Turn90TimeoutMs:         2200,
		Turn180TimeoutMs:        3500,
		TurnToleranceCentiDeg:   150, // ±1.50° 闭环收敛容差
		YawSign:                 1,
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

	Speed: control.SpeedConfig{
		Enabled:      true,
		MaxPulsesL:   370,
		MaxPulsesR:   370,
		EncoderSignL: 1,
		EncoderSignR: 1,
		MinPWM:       5,
		Kp:           560,
		Ki:           180,
		Kd:           0,
		SlewLimit:    30,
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
	MOTOR_HAS_STBY   = false
)

var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
