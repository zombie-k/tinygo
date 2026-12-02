// 本文件是 TT 两轮车的整车标定与 tick 分频常量：差速混控、开环油门、
// 循迹 PID、避障阈值/超时以及 PS2/Link 安全参数。
// 单位：速度/转向为百分比，舵机脉宽 ns，距离 mm，角度 0.01°，时间 ms；
// PID 增益 ×1000。引脚与 AkeMan 同一自研 PCB（Tracking5=PC14）。

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// cfg 是 TT 的整车标定。它是一个纯值：control 包不猜默认值。
//
// TT 与 AkeMan 共用 PCB，但机械是两轮 TT 马达、无编码器、无前轮转向舵机：
// 差速混控 + 开环 PWM；保留 IR/MPU/扫描声呐，因此开放 Manual、Line、Auto、Link。
var cfg = control.Config{
	DefaultMode:      control.MODE_MANUAL,    // 上电手动，操作员显式武装
	Chassis:          control.CHASSIS_ARCADE, // 差速：left=throttle+turn
	AllowAuto:        true,                   // 有 IR/IMU，支持自动避障
	AllowLink:        true,
	HasSteeringServo: false, // 无前轮转向；PCA9685 只扫超声舵机
	HasIMU:           true,

	MaxLevel:        90,  // 速度档上限 90%
	SteeringGainPct: 100, // 手动 LX 到转向量的增益 100%
	// Servo 留零值：无转向舵机，TurnPulseNs 不会被 io 调用写通道。
	Servo:           control.ServoConfig{},
	IRThrottleLimit: 30, // 前向 IR 触发时前进限速 30%，倒车不受限

	ObstacleDistThresholdMM:   350,
	SonarValidWindowMs:        200,
	ScanSettleMs:              250,
	AvoidCooldownMs:           300,
	AvoidPrefer45HysteresisMM: 100,
	AvoidTurnMode:             control.AVOID_TURN_TANK, // 原地坦克转，不依赖转向舵机
	TankTurnSpeedPct:          50,
	ArcTurnThrottlePct:        60,
	Turn45TimeoutMs:           800,
	Turn90TimeoutMs:           1200,
	Turn180TimeoutMs:          2000,
	TurnToleranceCentiDeg:     500,
	YawSign:                   1,

	// TT 无编码器，低速(20~30%)左右电机固有转速差明显；启用 IMU 航向保持 PI 自动拉直。
	HeadingHoldKp:               180, // 偏航 10° 产生约 18 转向纠偏
	HeadingHoldKi:               25,  // 自动积分吸收左右电机固有转速差
	HeadingHoldDeadbandCentiDeg: 100, // 1.0° 航向死区，抑制微小抖动
	HeadingHoldMaxTurn:          25,  // 纠偏上限（且不超过当前巡航油门）

	LineKp:          300,
	LineKi:          0,
	LineKd:          800,
	LineMaxIntegral: 100000,
	LineLostMs:      200,
	LostLinePolicy:  control.LOST_LINE_SEARCH_THEN_STOP,
	LineOrder:       control.LINE_TRACKING1_LEFTMOST,

	// TT 马达无编码器：默认开环，目标轮速百分比直通为 PWM。
	// 仍保留 SpeedConfig 结构，便于日后加霍尔/编码器时只改 Enabled 与标定。
	Speed: control.SpeedConfig{
		Enabled:         false,
		MaxPulsesL:      1, // 占位；Enabled=false 时不参与计算
		MaxPulsesR:      1,
		EncoderSignL:    1,
		EncoderSignR:    1,
		MinPWM:          5,
		Kp:              0,
		Ki:              0,
		Kd:              0,
		SlewLimit:       30, // 开环斜坡限幅：每 50ms 最多变 30%，抑制起步浪涌
		StallPWM:        100,
		StallCycles:     255,
		ControlPeriodMs: 50,
	},

	StopOnLinkLoss: true,
	LinkTimeoutMs:  500,
}

// pins 与 AkeMan/Arcade 同一自研 PCB（Tracking5=PC14）。
var pins = board.Akeman

const (
	// SONAR_SERVO_CHANNEL 是 HC-SR04 扫描舵机的 PCA9685 通道。
	// 通道 0 在 TT 上不接前轮转向舵机，io 不写该通道。
	SONAR_SERVO_CHANNEL uint8 = 1

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "tt-v1.0"

	// MOTOR_HAS_STBY=false：PCB 把 TB6612 STBY 硬件上拉到 3.3V。
	MOTOR_HAS_STBY = false
)

// motorCalib 只改接线极性，不改控制层混控符号。
var motorCalib = motor.Calib{
	InvertLeft:  false,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

const (
	PS2_READ_TICKS      uint32 = 5
	IR_READ_TICKS       uint32 = 5
	SONAR_TRIGGER_TICKS uint32 = 6
	MPU_UPDATE_TICKS    uint32 = 2
	ENCODER_READ_TICKS  uint32 = 5 // 仍按 50ms 调度速度环（开环直通）

	PS2_RECONFIG_INTERVAL_MS int64 = 1000
	PS2_FAIL_LIMIT           uint8 = 3
	TELEMETRY_INTERVAL_MS    int64 = 100
	DRAW_INTERVAL_MS         int64 = 250
	FLUSH_INTERVAL_MS        int64 = 50
	// 整帧 DMA 正常约 23ms。超过此时仍 Busy 视为卡死（电机 EMI 常见），必须 Abort。
	DMA_ABORT_MS           int64 = 100
	MPU_CALIBRATE_DELAY_MS int64 = 2000
)
