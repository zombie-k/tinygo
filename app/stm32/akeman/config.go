package main

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
)

// Config 是 akeman 的可调参数。
type Config struct {
	Servo                     car.ServoConfig // 超声波舵机：0.5–2.5ms
	TurnServo                 car.ServoConfig // 前轮转向：1.166–1.833ms
	TurnChannel               uint8
	UltrasonicChannel         uint8
	PeriodNs                  uint64
	MaxLevel                  int16
	LevelStep                 int16
	SteeringGainPct           int16
	ManualObstacleThrottleCap int16
	Tracker                   car.TrackerConfig
	LinkTimeout               time.Duration
	StopOnLinkLoss            bool
	MPUYawAxis                uint8
	MPUYawSign                int32
	Avoid                     car.AvoidConfig
	Speed                     car.SpeedConfig
}

var defaultConfig = Config{
	Servo: car.ServoConfig{
		MinPulseNs:     500_000,
		MaxPulseNs:     2_500_000,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	TurnServo: car.ServoConfig{
		MinPulseNs:     1_166_666,
		MaxPulseNs:     1_833_333,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	TurnChannel:               0,
	UltrasonicChannel:         1,
	PeriodNs:                  20_000_000,
	MaxLevel:                  90,
	LevelStep:                 10,
	SteeringGainPct:           100,
	ManualObstacleThrottleCap: 30,
	Tracker: car.TrackerConfig{
		MaxTurnMin:   30,
		MaxTurnMax:   100,
		TurnPerLevel: 2,
		PID: car.PIDConfig{
			Kp:          300,
			Ki:          0,
			Kd:          800,
			MaxIntegral: 100000,
		},
	},
	LinkTimeout:    500 * time.Millisecond,
	StopOnLinkLoss: true,
	MPUYawAxis:     mpu6050.YawAxisY,
	MPUYawSign:     1,
	Avoid: car.AvoidConfig{
		ThresholdMM:          350,
		ScanAngles:           [4]int{180, 135, 45, 0},
		SettleMs:             300,
		MeasureTimeoutMs:     150,
		Prefer45HysteresisMM: 100,
		ArcThrottle:          60,
		TankSpeed:            50,
		Turn45Ms:             2500,
		Turn90Ms:             3000,
		Turn180Ms:            4000,
		YawToleranceCenti:    500,
		CooldownMs:           300,
		SettleAfterTurnMs:    300,
		UseYaw:               true,
		TurnMode:             car.TurnArc,
	},
	Speed: car.SpeedConfig{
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
}
