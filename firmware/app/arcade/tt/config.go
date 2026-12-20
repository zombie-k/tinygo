//go:build tinygo

// 本文件是 Arcade TT 两轮马达版（arcade/tt）的整车标定：差速混控、开环油门、
// 循迹 PID、避障阈值/超时、IMU 航向保持以及 PS2/Offboard 安全参数。
// 单位：速度/转向为百分比，距离 mm，角度 0.01°，时间 ms；PID 增益 ×1000。
// 引脚与 AkeMan 同一自研 PCB（Tracking5=PC14）。

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

const caps control.Caps = control.CAP_IMU |
	control.CAP_LINE |
	control.CAP_IR |
	control.CAP_SONAR_SERVO |
	control.CAP_AUTO_AVOID |
	control.CAP_OFFBOARD

// cfg 是 arcade/tt 的整车标定：两轮 TT 马达、无编码器、无前轮转向舵机，
// 差速混控 + 开环 PWM；保留 IR/MPU/扫描声呐，开放 RC / AutoLine / AutoAvoid / Offboard。
var cfg = control.Config{
	DefaultMode:  control.MODE_RC,      // 上电手动，操作员显式武装
	Caps:         caps,                 // 差速开环 + IMU/IR/循迹/避障/声呐/Offboard
	DefaultSteer: control.STEER_ARCADE, // 差速：left=throttle+turn

	MaxLevel:        90,  // 速度档上限 90%
	SteeringGainPct: 100, // 手动 LX 到转向量的增益 100%
	Servo:           control.ServoConfig{},
	IRThrottleLimit: 30, // 前向 IR 触发时前进限速 30%，倒车不受限

	ObstacleDistThresholdMM:   350,
	SonarValidWindowMs:        200,
	ScanSettleMs:              250,
	AvoidCooldownMs:           300,
	AvoidPrefer45HysteresisMM: 100,
	TankTurnSpeedPct:          25,   // 实车 turn_calib 标定：25% + 120ms 刹车，45°/90° 过冲均约 13°
	Turn45TimeoutMs:           900,  // 实测 ~350ms，留足 2.5× 兜底余量
	Turn90TimeoutMs:           1400, // 实测 ~580ms
	Turn180TimeoutMs:          2400, // 实测 ~1050ms
	TurnToleranceCentiDeg:     1600, // 16° 提前量（~3° 采样延迟 + ~13° 制动过冲），实车 45°/90° 均对齐目标
	YawSign:                   1,

	// TT 无编码器且差速角加速度大（25% 轮速即可 ~155°/s 旋转并带 ~13° 过冲）：
	// 采用适中 Kp + 角速度阻尼 Kd（临界阻尼抑制左右甩尾）+ 慢 Ki（吸收左右电机固有转速差）。
	HeadingHoldKp:               85,  // 偏航 10° 产生约 8.5 转向（左右轮差 17%），温和回正不猛甩
	HeadingHoldKi:               15,  // 慢积分吸收左右轮固有偏差，配合条件抗饱和避免画龙
	HeadingHoldKd:               90,  // 偏航角速度阻尼（100°/s 产生 -9 提前刹摆），抑制过冲甩尾
	HeadingHoldDeadbandCentiDeg: 150, // 1.5° 航向死区，抑制小幅抖动
	HeadingHoldMaxTurn:          15,  // 限制最大差速纠偏，防止低速内侧轮停转把车尾甩横

	LineKp:          300,
	LineKi:          0,
	LineKd:          800,
	LineMaxIntegral: 100000,
	LineLostMs:      200,
	LostLinePolicy:  control.LOST_LINE_SEARCH_THEN_STOP,
	LineOrder:       control.LINE_TRACKING1_LEFTMOST,

	// TT 马达无编码器：默认开环，仅启用 10ms 斜坡限幅护流并压低航向纠偏滞后。
	Speed: control.SpeedConfig{
		Enabled:         false,
		MaxPulsesL:      1,
		MaxPulsesR:      1,
		EncoderSignL:    1,
		EncoderSignR:    1,
		MinPWM:          5,
		Kp:              0,
		Ki:              0,
		Kd:              0,
		SlewLimit:       6, // 每 10ms 最多变 6%（等价原 30%/50ms 起步护流，航向 PWM 滞后由 50ms 降至 10ms）
		StallPWM:        100,
		StallCycles:     255,
		ControlPeriodMs: 10,
	},

	StopOnLinkLoss: true,
	LinkTimeoutMs:  500,
}

// pins 与全车共用自研 PCB（Tracking5=PC14）。
var pins = board.PCB

const (
	// SONAR_SERVO_CHANNEL 是 HC-SR04 扫描舵机的 PCA9685 通道（ch0 不接转向舵机）。
	SONAR_SERVO_CHANNEL uint8 = 1
	// SONAR_SERVO_TRIM_NS 是声呐扫描舵机机械中位微调（ns，当前 +50µs 使 90°=1550µs）。
	SONAR_SERVO_TRIM_NS int32 = 50_000

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "tt-v1.0"

	// MOTOR_HAS_STBY=false：PCB 把 TB6612 STBY 硬件上拉到 3.3V。
	MOTOR_HAS_STBY = false
)

// motorCalib 只改接线极性，不改控制层混控符号。
var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
