// 本文件是 AkeMan 的整车标定与 tick 分频常量：阿克曼混控、转向舵机行程、
// 循迹 PID、避障阈值/超时以及 PS2/Link 安全参数。
// 单位：速度/转向为百分比，舵机脉宽 ns，距离 mm，角度 0.01°，时间 ms；
// PID 增益 ×1000。所有数值由 PCB V2 设计与实车标定固定。

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// cfg 是 AkeMan 的整车标定。它是一个纯值：control 包不猜默认值，下列字段
// 由 PCB V2 设计与实车标定固定。
//
// AkeMan 是完整底盘：阿克曼混控 + 转向舵机、MPU6050 yaw、前向 IR 与扫描
// 声呐，因此开放 RC、AutoLine、AutoAvoid 与外部接管 Offboard 四种模式。
// 单位：速度/转向为百分比（[0,100] 或 [-100,100]），舵机脉宽 ns，距离 mm，
// 角度 0.01°，时间 ms；PID 增益 ×1000。
var cfg = control.Config{
	DefaultMode:      control.MODE_RC,           // 上电手动，操作员显式武装
	Chassis:          control.CHASSIS_ACKERMANN, // 阿克曼：内轮按转向比例减速
	AllowAuto:        true,                      // 有 IR/IMU，支持自动避障
	AllowLink:        true,
	HasSteeringServo: true,
	HasIMU:           true,
	HasEncoders:      true,
	HasSonarServo:    true,

	MaxLevel:        90,  // 速度档上限 90%
	SteeringGainPct: 100, // 手动 LX 到转向量的增益 100%
	// 转向舵机机械行程标定：中位 1.5ms，两侧约 ±0.333ms；Trim +50µs 把
	// 中位移到 1.55ms，不改变两端点。
	Servo: control.ServoConfig{
		MinPulseNs: 1_166_666,
		MidPulseNs: 1_500_000,
		MaxPulseNs: 1_833_333,
		TrimNs:     50_000,
	},
	IRThrottleLimit: 30, // 前向 IR 触发时前进限速 30%，倒车不受限

	ObstacleDistThresholdMM:   350,                     // 声呐 <350mm 视为障碍；等于阈值仍可通行
	SonarValidWindowMs:        200,                     // 回波超过 200ms（约 3×60ms）未更新即无效
	ScanSettleMs:              250,                     // 扫描舵机到位后等待 250ms 再采样
	AvoidCooldownMs:           300,                     // 转向结束后的冷却时间
	AvoidPrefer45HysteresisMM: 100,                     // 45° 落后不超过 100mm 时优先 45°，否则保持 90°
	AvoidTurnMode:             control.AVOID_TURN_TANK, // 坦克转向，不依赖转向舵机
	TankTurnSpeedPct:          50,                      // 坦克转向轮速 ±50%
	ArcTurnThrottlePct:        60,                      // 仅 Arc 转向模式使用；Tank 下不生效
	Turn45TimeoutMs:           2500,                    // 无 yaw 判据时的 45° 转向时间兜底
	Turn90TimeoutMs:           3000,                    // 90° 转向时间兜底
	Turn180TimeoutMs:          4000,                    // 180° 转向时间兜底
	TurnToleranceCentiDeg:     500,                     // 到达容差 5°，滤除 yaw 噪声
	YawSign:                   1,                       // yaw 与转向方向对齐；0 会关闭 yaw 判据

	LineKp:          300,                                // ×1000 = 0.3
	LineKi:          0,                                  // 循迹不使用积分
	LineKd:          800,                                // ×1000 = 0.8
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
		MaxPulsesL:      422, // 实车标定（speed_pid_tune 50ms 满速脉冲）
		MaxPulsesR:      418,
		EncoderSignL:    1, // 前进时脉冲递增填 1，递减填 -1
		EncoderSignR:    1,
		MinPWM:          5,   // 电机死区补偿：非零目标至少给 5%
		Kp:              180, // 增益 ×1000（实测 kp=100..200 最稳；>=500 环路增益 >2 会剧烈振荡）
		Ki:              50,  // 条件积分项负责消除静差
		Kd:              0,
		SlewLimit:       25, // 每 50ms PWM 最多变化 25%
		StallPWM:        60, // PWM≥60% 且
		StallCycles:     20, // 连续 20 周期（1s）脉冲<MaxPulses/10 判堵转
		ControlPeriodMs: 50, // 调度器 tick%5 = 50ms
	},

	StopOnLinkLoss: true, // PS2 连续失败锁存时同时 disarm；Offboard 链路超时总是 disarm
	LinkTimeoutMs:  500,  // Link 超过 500ms 无驾驶命令即判定失联
}

// pins 是 AkeMan 板级布局：Tracking5 在 PC14，与 Arcade 同一 PCB。
// 详见 firmware/board。
var pins = board.Akeman

const (
	// STEERING_SERVO_CHANNEL 是 PCA9685 上前轮转向舵机的通道；SONAR_SERVO_CHANNEL
	// 是 HC-SR04 扫描舵机的通道。
	STEERING_SERVO_CHANNEL uint8 = 0
	SONAR_SERVO_CHANNEL    uint8 = 1

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "v2.0"

	// MOTOR_HAS_STBY=false：PCB V2 把 TB6612 STBY 硬件上拉到 3.3V；驱动不配置
	// PB0。若模块把 STBY 改接 GPIO，把这里改为 true。
	MOTOR_HAS_STBY = false
)

// motorCalib 只改接线极性，不改控制层混控符号。实车步骤见
// docs/motor-calibration.md。
var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

const (
	// 所有节拍都从唯一的 10ms 控制 tick 分频得到。
	PS2_READ_TICKS      uint32 = 5 // 50ms：PS2 快读
	IR_READ_TICKS       uint32 = 5 // 50ms：IR 直接轮询 GPIO
	SONAR_TRIGGER_TICKS uint32 = 6 // 60ms：满足 HC-SR04 ≥60ms 周期并错开 50ms PS2 拍
	MPU_UPDATE_TICKS    uint32 = 2 // 20ms：MPU6050 采样与 yaw 积分
	ENCODER_READ_TICKS  uint32 = 5 // 50ms：正交增量 → 速度环 + counts/s 遥测

	PS2_RECONFIG_INTERVAL_MS int64 = 1000 // 缺失接收机最多每秒重握手一次
	PS2_FAIL_LIMIT           uint8 = 3    // 连续 3 个坏包 = 接收机掉线
	TELEMETRY_INTERVAL_MS    int64 = 100  // 遥测事件周期
	DRAW_INTERVAL_MS         int64 = 250  // 整屏重绘周期
	FLUSH_INTERVAL_MS        int64 = 50   // 整帧 DMA 刷新最小间隔（传输约 23ms）
	DMA_ABORT_MS             int64 = 100  // DMA 超过 100ms 仍 Busy 视为卡死，强制 Abort
	MPU_CALIBRATE_DELAY_MS   int64 = 2000 // 校准前的静止提示时间
	// 声呐舵机运动中回波屏蔽标定参数：muteMs = BASE + diffDeg * MS_PER_DEG（上限 MAX）。
	// 实车请用慢动作实测 90°→180° 停稳耗时 T90 后微调 MS_PER_DEG = T90/90 与 ScanSettleMs。
	SONAR_SERVO_BASE_MS    int64 = 20  // 50Hz PWM 帧对齐基准延迟
	SONAR_SERVO_MS_PER_DEG int64 = 2   // SG90/MG90S 经验转速 ~2ms/°
	SONAR_MUTE_MAX_MS      int64 = 220 // 单次屏蔽上限，避免过长侵占稳定窗
)
