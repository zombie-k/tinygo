package main

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
)

// Config 是 arcade 的可调参数。
type Config struct {
	Servo                     car.ServoConfig
	UltrasonicChannel         uint8
	PeriodNs                  uint64
	MaxLevel                  int16
	LevelStep                 int16
	SteeringGainPct           int16
	ManualObstacleThrottleCap int16
	Tracker                   car.TrackerConfig
	LinkTimeout               time.Duration
	StopOnLinkLoss            bool
	Speed                     car.SpeedConfig
}

var defaultConfig = Config{
	Servo: car.ServoConfig{
		MinPulseNs:     500_000,
		MaxPulseNs:     2_500_000,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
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
