//go:build tinygo

// 本文件是 AkeMan 的整车标定常量：阿克曼/差速混控、前轮转向舵机行程、二维云台限位、
// 循迹 PID、避障阈值/超时、编码器闭环以及 PS2/Offboard 安全参数。
// 单位：速度/转向为百分比，舵机脉宽 µs，距离 mm，角度 0.01°/°，时间 ms；
// PID 增益 ×1000。所有引脚与 PCA9685 舵机通道由 board.PCB 统一定义。

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// caps 是 AkeMan 的全外设编译期能力位掩码（含前轮转向舵机 ch0 与二维云台 ch2/ch3）。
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
	DefaultMode:  control.MODE_RC,         // 上电手动，操作员显式武装
	Caps:         caps,                    // 编译期完整能力位掩码
	DefaultSteer: control.STEER_ACKERMANN, // 默认阿克曼转向（RC 未武装或静止可按 R2 切差速）

	MaxLevel:        90,  // 速度档上限 90%
	SteeringGainPct: 100, // 手动 LX 到转向量的增益 100%
	// ch0 前轮转向舵机机械行程标定：中位 1500µs，两侧约 ±333µs；Trim +50µs 把
	// 中位移到 1550µs，不改变两端点。
	SteerServo: control.ServoConfig{
		MinPulseUs: 1167,
		MidPulseUs: 1500,
		MaxPulseUs: 1833,
		TrimUs:     50,
	},
	// ch1 声呐扫描舵机标定：全行程 500..2500µs，中位微调 +50µs（90°=1550µs）。
	SonarServo: control.ServoConfig{
		TrimUs: 50,
	},
	// ch2(Yaw)/ch3(Pitch) 二维相机云台机械软限位（整型常量 µs）与 10ms 斜坡平滑参数（与前轮转向 ch0 严格独立）。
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
			Invert:     true, // 本车水平舵机倒装：硬件输出镜像，统一保持 >90° 向右、<90° 向左
		},
		SlewDegPerTick:  2, // 2°/10ms = 200°/s，防失联/急停回中猛甩
		ManualStepTicks: 2, // RC 十字键 20ms/° = 50°/s
	},
	IRThrottleLimit: 30, // 前向 IR 触发时前进限速 30%，倒车不受限

	Avoid: control.AvoidConfig{
		ObstacleDistThresholdMM: 350,  // 声呐 <350mm 视为障碍；等于阈值仍可通行
		SonarValidWindowMs:      200,  // 回波超过 200ms（约 3×60ms）未更新即无效
		ScanSettleMs:            250,  // 扫描舵机到位后等待 250ms 再采样
		CooldownMs:              300,  // 转向结束后的冷却时间
		Prefer45HysteresisMM:    100,  // 45° 落后不超过 100mm 时优先 45°，否则保持 90°
		TankTurnSpeedPct:        50,   // 避障原地差速转向轮速 ±50%（前轮自动回正）
		Turn45TimeoutMs:         2500, // 无 yaw 判据时的 45° 转向时间兜底
		Turn90TimeoutMs:         3000, // 90° 转向时间兜底
		Turn180TimeoutMs:        4000, // 180° 转向时间兜底
		TurnToleranceCentiDeg:   500,  // 到达容差 5°，滤除 yaw 噪声
		YawSign:                 1,    // 板级安装极性在 AppSpec.IMUYawSign；此处保持 +1
	},

	Line: control.LineConfig{
		Kp:          300,                                // ×1000 = 0.3
		Ki:          0,                                  // 循迹不使用积分
		Kd:          800,                                // ×1000 = 0.8
		MaxIntegral: 100000,                             // 积分项限幅；Ki=0 时实际不生效
		LostMs:      200,                                // 丢线搜索 200ms 后按策略停车
		LostPolicy:  control.LOST_LINE_SEARCH_THEN_STOP, // 先沿最后方向搜索，超时停车
		Order:       control.LINE_TRACKING1_LEFTMOST,    // Tracking1 在最左
	},

	// 编码器闭环速度环：目标为 -100..100 的轮速百分比，反馈为 50ms 脉冲增量。
	Speed: control.SpeedConfig{
		Enabled:      true,
		MaxPulsesL:   422, // 实车标定（speed_pid_tune 50ms 满速脉冲）
		MaxPulsesR:   418,
		EncoderSignL: 1, // 前进时脉冲递增填 1，递减填 -1
		EncoderSignR: 1,
		MinPWM:       5,   // 电机死区补偿：非零目标至少给 5%
		Kp:           180, // 增益 ×1000（实测 kp=100..200 最稳）
		Ki:           50,  // 条件积分项负责消除静差
		Kd:           0,
		SlewLimit:    25, // 每 50ms PWM 最多变化 25%
		StallPWM:     60, // PWM≥60% 且
		StallCycles:  20, // 连续 20 周期（1s）脉冲<MaxPulses/10 判堵转
	},

	StopOnLinkLoss:       true, // PS2 连续失败锁存时同时 disarm；Offboard 链路超时总是 disarm
	LinkTimeoutMs:        500,  // Offboard 超过 500ms 无驾驶命令即判定失联
	OffboardObstacleGate: true, // Offboard（含视觉跟随）统一前向 IR/350mm 超声防撞门控
}

// pins 是自研 PCB 唯一板级映射（含 PCA9685 ch0~ch3 通道），详见 firmware/board。
var pins = board.PCB

const (
	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "v2.0"

	// MOTOR_HAS_STBY=false：PCB V2 把 TB6612 STBY 硬件上拉到 3.3V；驱动不配置 PB0。
	MOTOR_HAS_STBY = false
)

// motorCalib 只改接线极性，不改控制层混控符号。实车步骤见 docs/motor-calibration.md。
var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
