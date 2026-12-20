//go:build tinygo

// 本文件是 Arcade（编码器闭环版 arcade/enc）的整车标定：差速混控、编码器闭环、
// 循迹 PID、声呐阈值以及 PS2/Offboard 安全参数；无前轮转向舵机、无 IMU、无前向 IR。
// 单位：速度/转向为百分比，距离 mm，时间 ms；PID 增益 ×1000。

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

const caps control.Caps = control.CAP_ENCODERS |
	control.CAP_LINE |
	control.CAP_SONAR_SERVO |
	control.CAP_OFFBOARD

// cfg 是 arcade/enc 的整车标定：差速混控 + 编码器闭环，上电统一 MODE_RC，
// 开放 RC / AutoLine / Offboard（无 IMU/IR，禁用 AutoAvoid）。
var cfg = control.Config{
	DefaultMode:  control.MODE_RC,      // 全车统一上电手动，操作员显式武装
	Caps:         caps,                 // 差速 + 编码器 + 循迹 + 声呐 + Offboard
	DefaultSteer: control.STEER_ARCADE, // left=throttle+turn, right=throttle-turn

	MaxLevel:        90,  // 速度档上限 90%
	SteeringGainPct: 100, // 手动 LX 到转向量的增益
	IRThrottleLimit: 30,  // 无 IR 探头，保留字段与 AkeMan 对齐；当前不会触发

	ObstacleDistThresholdMM: 350, // 声呐 <350mm 视为障碍；等于阈值仍可通行
	SonarValidWindowMs:      200, // 回波超过 200ms（约 3×60ms）未更新即无效

	LineKp:          300,                                // ×1000 = 0.3
	LineKi:          0,                                  // 循迹不使用积分
	LineKd:          0,                                  // 简化底盘不用微分
	LineMaxIntegral: 100000,                             // 积分项限幅；Ki=0 时实际不生效
	LineLostMs:      200,                                // 丢线搜索 200ms 后按策略停车
	LostLinePolicy:  control.LOST_LINE_SEARCH_THEN_STOP, // 先沿最后方向搜索，超时停车
	LineOrder:       control.LINE_TRACKING1_LEFTMOST,    // Tracking1 在最左

	// 编码器闭环速度环：目标为 -100..100 的轮速百分比，反馈为 50ms 脉冲增量。
	Speed: control.SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      370, // 必须实测：满速直行 50ms 的左轮脉冲数
		MaxPulsesR:      370, // 必须实测：满速直行 50ms 的右轮脉冲数
		EncoderSignL:    1,   // 前进时脉冲递增填 1，递减填 -1
		EncoderSignR:    1,
		MinPWM:          5,   // 电机死区补偿：非零目标至少给 5%
		Kp:              150, // 增益 ×1000
		Ki:              50,  // 条件积分项负责消除静差
		Kd:              0,
		SlewLimit:       30, // 每 50ms PWM 最多变化 30%
		StallPWM:        60, // PWM≥60% 且
		StallCycles:     20, // 连续 20 周期（1s）脉冲<MaxPulses/10 判堵转
		ControlPeriodMs: 50, // 调度器 tick%5 = 50ms
	},

	StopOnLinkLoss: true, // PS2 连续失败锁存时同时 disarm；Offboard 链路超时总是 disarm
	LinkTimeoutMs:  500,  // Offboard 超过 500ms 无驾驶命令即判定失联
}

// pins 是自研 PCB 板级布局（Tracking5=PC14），详见 firmware/board。
var pins = board.PCB

const (
	// SONAR_SERVO_CHANNEL 是 PCA9685 上 HC-SR04 扫描舵机的通道（ch0 未焊接）。
	SONAR_SERVO_CHANNEL uint8 = 1
	// SONAR_SERVO_TRIM_NS 是声呐扫描舵机机械中位微调（ns，当前 +50µs 使 90°=1550µs）。
	SONAR_SERVO_TRIM_NS int32 = 50_000

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "v2.0"

	// MOTOR_HAS_STBY=false：PCB V2 把 TB6612 STBY 硬件上拉到 3.3V。
	MOTOR_HAS_STBY = false
)

var motorCalib = motor.Calib{
	InvertLeft:  false,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
