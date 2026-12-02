//go:build tinygo

package main

import (
	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
)

// cfg 是跟随车的差速标定。它组装现有 control.Config，不改 akeman / arcade / tt。
// 底盘用 ArcadeMix。云台俯仰走已有的 DEV_STEERING，所以 HasSteeringServo 为真；
// 这个“转向舵机”在本固件里是摄像头俯仰，不是前轮。水平云台不占这条命令。
var cfg = control.Config{
	DefaultMode:      control.MODE_MANUAL,
	Chassis:          control.CHASSIS_ARCADE,
	AllowAuto:        false, // 跟随不借用 Auto 的扫描和坦克转向
	AllowLink:        true,
	HasSteeringServo: true,
	HasIMU:           false,

	MaxLevel:        90,
	SteeringGainPct: 100,
	IRThrottleLimit: 30,

	ObstacleDistThresholdMM: 350, // 声呐 <350mm 停车；等于 350 仍可通行
	SonarValidWindowMs:      200,

	Servo: control.ServoConfig{
		MinPulseNs: 500_000,
		MidPulseNs: 1_500_000,
		MaxPulseNs: 2_500_000,
	},

	Speed: control.SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      370,
		MaxPulsesR:      370,
		EncoderSignL:    1,
		EncoderSignR:    1,
		MinPWM:          5,
		Kp:              500,
		Ki:              800,
		Kd:              0,
		SlewLimit:       30,
		StallPWM:        60,
		StallCycles:     20,
		ControlPeriodMs: 50,
	},

	StopOnLinkLoss: true,
	LinkTimeoutMs:  500,
}

var pins = board.Akeman

const (
	// pitchChannel 接云台俯仰。协议里的 Steering.SetAngle 写到这里。
	pitchChannel uint8 = 0
	// sonarChannel 接超声舵机。跟随期间锁在正前方，门控只信这一路。
	// HasSonarServoPWM=false 时不对 PCA9685 写该通道（板上 ch1 未接线）。
	sonarChannel uint8 = 1
	// HasSonarServoPWM 为 false 时跳过 ch1 的 PCA9685 写；HC-SR04 仍用 PB10/11。
	HasSonarServoPWM = false
	// yawChannel 是两自由度云台的水平轴。通道留着，本期只发中位脉宽。
	yawChannel uint8 = 2

	MOTOR_HAS_STBY = false

	PS2_READ_TICKS           uint32 = 5
	SONAR_TRIGGER_TICKS      uint32 = 6
	ENCODER_READ_TICKS       uint32 = 5
	PS2_RECONFIG_INTERVAL_MS int64  = 1000
	PS2_FAIL_LIMIT           uint8  = 3
	TELEMETRY_INTERVAL_MS    int64  = 100
	DRAW_INTERVAL_MS         int64  = 250
	FLUSH_INTERVAL_MS        int64  = 50
	// 整帧 DMA 正常约 23ms。超过此时仍 Busy 视为卡死，必须 Abort，否则舵机写不进总线。
	DMA_ABORT_MS int64 = 100

	// FIRMWARE_VERSION 显示在 OLED 最后一行。
	FIRMWARE_VERSION = "follow"
)

var motorCalib = motor.Calib{
	InvertLeft:  false,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}
