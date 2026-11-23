// 本文件是 Arcade 的整车标定与 tick 分频常量：差速混控、循迹 PID、声呐
// 阈值以及 PS2/Link 安全参数；没有转向舵机、IMU 与前向 IR。
// 单位：速度/转向为百分比，距离 mm，时间 ms；PID 增益 ×1000。所有数值由
// PCB V2 简化设计与实车标定固定。

package main

import (
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/control"
)

// cfg 是 Arcade 的整车标定。它是一个纯值：control 包不猜默认值，下列字段
// 由 PCB V2 简化设计与实车标定固定。
//
// Arcade 是简化底盘：差速混控，无转向舵机、无 IMU、无前向 IR，因此禁用
// Auto 避障；上电直接进入循迹，Link 保留给上位机。
// 单位：速度/转向为百分比（[0,100] 或 [-100,100]），距离 mm，时间 ms；
// PID 增益 ×1000。
var cfg = control.Config{
	DefaultMode:      control.ModeTracker,   // 上电直接循迹
	Chassis:          control.ChassisArcade, // left=throttle+turn, right=throttle-turn
	AllowAuto:        false,                 // 没有 IR/IMU，不开放自动避障
	AllowLink:        true,
	HasSteeringServo: false,
	HasIMU:           false,

	MaxLevel:        90,  // 速度档上限 90%
	SteeringGainPct: 100, // 手动 LX 到转向量的增益
	IRThrottleLimit: 30,  // 无 IR 探头，保留字段与 AkeMan 对齐；当前不会触发

	ObstacleDistThresholdMM: 350, // 声呐 <350mm 视为障碍；等于阈值仍可通行
	SonarValidWindowMs:      150, // 回波超过 150ms 未更新即无效

	// Servo 留零值：Arcade 没有转向舵机，control 不会用 TurnPulseNs。
	TrackerKp:          300,                            // ×1000 = 0.3
	TrackerKi:          0,                              // 循迹不使用积分
	TrackerKd:          0,                              // 与 AkeMan 的 800 不同，Arcade 不用微分
	TrackerMaxIntegral: 100000,                         // 积分项限幅；Ki=0 时实际不生效
	TrackerLostLineMs:  200,                            // 丢线搜索 200ms 后按策略停车
	LostLinePolicy:     control.LostLineSearchThenStop, // 先沿最后方向搜索，超时停车
	LineOrder:          control.LineTracking1Leftmost,  // Tracking1 在最左

	StopOnLinkLoss: true, // PS2 连续失败锁存时同时 disarm；Link 超时总是 disarm
	LinkTimeoutMs:  500,  // Link 超过 500ms 无驾驶命令即判定失联
}

// pins 是 Arcade 板级布局：Tracking5 在 PC14，不同于 AkeMan 的 PC1。
// 详见 firmware/internal/board。
var pins = board.Arcade

const (
	// sonarServoChannel 是 PCA9685 上 HC-SR04 扫描舵机的通道；转向舵机
	// 通道 0 在 Arcade 上未焊接。
	sonarServoChannel uint8 = 1

	// firmwareVersion 显示在 OLED 最后一行。
	firmwareVersion = "v2.0"

	// 所有节拍都从唯一的 10ms 控制 tick 分频得到。
	ps2ReadTicks      uint32 = 5  // 50ms：PS2 快读
	sonarTriggerTicks uint32 = 5  // 50ms：Take 上次回波，Trigger 下次
	encoderReadTicks  uint32 = 10 // 100ms：正交增量 → counts/s

	ps2ReconfigIntervalMs int64 = 1000 // 缺失接收机最多每秒重握手一次
	ps2FailLimit          uint8 = 3    // 连续 3 个坏包 = 接收机掉线，才允许慢恢复
	telemetryIntervalMs   int64 = 100  // 遥测事件周期
	drawIntervalMs        int64 = 250  // 整屏重绘周期
	flushIntervalMs       int64 = 20   // 单页刷新最小间隔
)
