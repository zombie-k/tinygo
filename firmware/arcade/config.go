package main

import (
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/control"
)

// cfg is the Arcade car tuning. It is a pure value: the control package never
// guesses defaults, and every field below is fixed by the PCB V2 design.
//
// Arcade is the simplified chassis: arcade (throttle/turn) mixing, no steering
// servo, no IMU and no front IR sensors. Auto avoidance is therefore disabled;
// the car boots in line tracking and Link mode stays available for the host.
var cfg = control.Config{
	DefaultMode:      control.ModeTracker,
	Chassis:          control.ChassisArcade,
	AllowAuto:        false,
	AllowLink:        true,
	HasSteeringServo: false,
	HasIMU:           false,

	MaxLevel:        90,
	SteeringGainPct: 100,
	IRThrottleLimit: 30,

	ObstacleDistThresholdMM: 350,
	SonarValidWindowMs:      150,

	TrackerKp:          300,
	TrackerKi:          0,
	TrackerKd:          0,
	TrackerMaxIntegral: 100000,
	TrackerLostLineMs:  200,
	LostLinePolicy:     control.LostLineSearchThenStop,
	LineOrder:          control.LineTracking1Leftmost,

	StopOnLinkLoss: true,
	LinkTimeoutMs:  500,
}

// pins is the Arcade board layout: Tracking5 is on PC14, unlike the AkeMan's
// PC1. See firmware/internal/board.
var pins = board.Arcade

const (
	// sonarServoChannel is the PCA9685 channel wired to the HC-SR04 pan servo.
	// The steering servo channel (0) is not populated on the Arcade car.
	sonarServoChannel uint8 = 1

	// firmwareVersion is shown on the last OLED line.
	firmwareVersion = "v2.0"

	// Loop cadences, all derived from the single 10ms control tick.
	ps2ReadTicks      uint32 = 5  // 50ms: ReadGamepadFast
	sonarTriggerTicks uint32 = 5  // 50ms: Take previous echo, Trigger next
	encoderReadTicks  uint32 = 10 // 100ms: quadrature deltas -> counts/s

	ps2ReconfigIntervalMs int64 = 1000 // retry a missing receiver at most 1/s
	telemetryIntervalMs   int64 = 100
	drawIntervalMs        int64 = 250
	flushIntervalMs       int64 = 20
)
