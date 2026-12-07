// 本文件是 Arcade 的整车标定与 tick 分频常量：差速混控、循迹 PID、声呐
// 阈值以及 PS2/Link 安全参数；没有转向舵机、IMU 与前向 IR。
// 单位：速度/转向为百分比，距离 mm，时间 ms；PID 增益 ×1000。所有数值由
// PCB V2 简化设计与实车标定固定。

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// cfg 是 Arcade 的整车标定。它是一个纯值：control 包不猜默认值，下列字段
// 由 PCB V2 简化设计与实车标定固定。
//
// Arcade 是简化底盘：差速混控，无转向舵机、无 IMU、无前向 IR，因此禁用
// AutoAvoid 避障；上电直接进入循迹，Link 保留给上位机。
// 单位：速度/转向为百分比（[0,100] 或 [-100,100]），距离 mm，时间 ms；
// PID 增益 ×1000。
var cfg = control.Config{
	DefaultMode:      control.MODE_AUTO_LINE, // 上电直接循迹
	Chassis:          control.CHASSIS_ARCADE, // left=throttle+turn, right=throttle-turn
	AllowAuto:        false,                  // 没有 IR/IMU，不开放自动避障
	AllowLink:        true,
	HasSteeringServo: false,
	HasIMU:           false,
	HasEncoders:      true,
	HasSonarServo:    true,

	MaxLevel:        90,  // 速度档上限 90%
	SteeringGainPct: 100, // 手动 LX 到转向量的增益
	IRThrottleLimit: 30,  // 无 IR 探头，保留字段与 AkeMan 对齐；当前不会触发

	ObstacleDistThresholdMM: 350, // 声呐 <350mm 视为障碍；等于阈值仍可通行
	SonarValidWindowMs:      200, // 回波超过 200ms（约 3×60ms）未更新即无效

	// Servo 留零值：Arcade 没有转向舵机，control 不会用 TurnPulseNs。
	LineKp:          300,                                // ×1000 = 0.3
	LineKi:          0,                                  // 循迹不使用积分
	LineKd:          0,                                  // 与 AkeMan 的 800 不同，Arcade 不用微分
	LineMaxIntegral: 100000,                             // 积分项限幅；Ki=0 时实际不生效
	LineLostMs:      200,                                // 丢线搜索 200ms 后按策略停车
	LostLinePolicy:  control.LOST_LINE_SEARCH_THEN_STOP, // 先沿最后方向搜索，超时停车
	LineOrder:       control.LINE_TRACKING1_LEFTMOST,    // Tracking1 在最左

	// 编码器闭环速度环：目标为 -100..100 的轮速百分比，反馈为 50ms 脉冲
	// 增量。增量 PID 系数放大 1000；输出经 MinPWM 死区、SlewLimit 斜坡后
	// 写 TB6612。MaxPulses 默认为 JBG520 估算值，必须实车标定后才能声称
	// 速度稳定；首次烧录应架起车轮或先 closedloop 0。
	Speed: control.SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      370, // 必须实测：满速直行 50ms 的左轮脉冲数
		MaxPulsesR:      370, // 必须实测：满速直行 50ms 的右轮脉冲数
		EncoderSignL:    1,   // 前进时脉冲递增填 1，递减填 -1
		EncoderSignR:    1,
		MinPWM:          5,   // 电机死区补偿：非零目标至少给 5%
		Kp:              150, // 增益 ×1000（保守稳态默认值；避免 >=500 离散振荡）
		Ki:              50,  // 条件积分项负责消除静差
		Kd:              0,
		SlewLimit:       30, // 每 50ms PWM 最多变化 30%
		StallPWM:        60, // PWM≥60% 且
		StallCycles:     20, // 连续 20 周期（1s）脉冲<MaxPulses/10 判堵转
		ControlPeriodMs: 50, // 调度器 tick%5 = 50ms
	},

	StopOnLinkLoss: true, // PS2 连续失败锁存时同时 disarm；Offboard 链路超时总是 disarm
	LinkTimeoutMs:  500,  // Link 超过 500ms 无驾驶命令即判定失联
}

// pins 是 Arcade 板级布局：与 AkeMan 同一 PCB，Tracking5=PC14。
// 详见 firmware/board。
var pins = board.Arcade

const (
	// SONAR_SERVO_CHANNEL 是 PCA9685 上 HC-SR04 扫描舵机的通道；转向舵机
	// 通道 0 在 Arcade 上未焊接。
	SONAR_SERVO_CHANNEL uint8 = 1

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "v2.0"

	// MOTOR_HAS_STBY=false：PCB V2 把 TB6612 STBY 硬件上拉到 3.3V；驱动不配置
	// PB0。若模块把 STBY 改接 GPIO，把这里改为 true。
	MOTOR_HAS_STBY = false
)

var motorCalib = motor.Calib{
	InvertLeft:  false,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

const (
	// 所有节拍都从唯一的 10ms 控制 tick 分频得到。
	PS2_READ_TICKS      uint32 = 5 // 50ms：PS2 快读
	SONAR_TRIGGER_TICKS uint32 = 6 // 60ms：满足 HC-SR04 ≥60ms 周期并错开 50ms PS2 拍
	ENCODER_READ_TICKS  uint32 = 5 // 50ms：正交增量 → 速度环 + counts/s 遥测

	PS2_RECONFIG_INTERVAL_MS int64 = 1000 // 缺失接收机最多每秒重握手一次
	PS2_FAIL_LIMIT           uint8 = 3    // 连续 3 个坏包 = 接收机掉线，才允许慢恢复
	TELEMETRY_INTERVAL_MS    int64 = 100  // 遥测事件周期
	DRAW_INTERVAL_MS         int64 = 250  // 整屏重绘周期
	FLUSH_INTERVAL_MS        int64 = 50   // 整帧 DMA 刷新最小间隔（传输约 23ms）
	DMA_ABORT_MS             int64 = 100  // DMA 超过 100ms 仍 Busy 视为卡死，强制 Abort
	// 声呐舵机运动中回波屏蔽标定参数：muteMs = BASE + diffDeg * MS_PER_DEG（上限 MAX）。
	SONAR_SERVO_BASE_MS    int64 = 20  // 50Hz PWM 帧对齐基准延迟
	SONAR_SERVO_MS_PER_DEG int64 = 2   // SG90/MG90S 经验转速 ~2ms/°
	SONAR_MUTE_MAX_MS      int64 = 220 // 单次屏蔽上限
)
