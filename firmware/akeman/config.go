package main

import (
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/control"
)

// cfg is the AkeMan car tuning. It is a pure value: the control package never
// guesses defaults, and every field below is fixed by the PCB V2 design.
//
// AkeMan is the full chassis: Ackermann mixing with a steering servo, MPU6050
// yaw, front IR sensors and a scanning sonar. It therefore supports Manual,
// Tracker, Auto avoidance and host Link modes.
var cfg = control.Config{
	DefaultMode:      control.ModeManual,
	Chassis:          control.ChassisAckermann,
	AllowAuto:        true,
	AllowLink:        true,
	HasSteeringServo: true,
	HasIMU:           true,

	MaxLevel:        90,
	SteeringGainPct: 100,
	Servo: control.ServoConfig{
		MinPulseNs: 1_166_666,
		MidPulseNs: 1_500_000,
		MaxPulseNs: 1_833_333,
		TrimNs:     50_000,
	},
	IRThrottleLimit: 30,

	ObstacleDistThresholdMM:   350,
	SonarValidWindowMs:        150,
	ScanSettleMs:              250,
	AvoidCooldownMs:           300,
	AvoidPrefer45HysteresisMM: 100,
	AvoidTurnMode:             control.AvoidTurnTank,
	TankTurnSpeedPct:          50,
	ArcTurnThrottlePct:        60,
	Turn45TimeoutMs:           2500,
	Turn90TimeoutMs:           3000,
	Turn180TimeoutMs:          4000,
	TurnToleranceCentiDeg:     500,
	YawSign:                   1,

	TrackerKp:          300,
	TrackerKi:          0,
	TrackerKd:          800,
	TrackerMaxIntegral: 100000,
	TrackerLostLineMs:  200,
	LostLinePolicy:     control.LostLineSearchThenStop,
	LineOrder:          control.LineTracking1Leftmost,

	StopOnLinkLoss: true,
	LinkTimeoutMs:  500,
}

// pins is the AkeMan board layout: Tracking5 is on PC1, unlike the Arcade's
// PC14. See firmware/internal/board.
var pins = board.Akeman

const (
	// steeringServoChannel is the PCA9685 channel of the front-wheel steering
	// servo; sonarServoChannel pans the HC-SR04.
	steeringServoChannel uint8 = 0
	sonarServoChannel    uint8 = 1

	// firmwareVersion is shown on the last OLED line.
	firmwareVersion = "v2.0"

	// Loop cadences, all derived from the single 10ms control tick.
	ps2ReadTicks      uint32 = 5  // 50ms: ReadGamepadFast
	irReadTicks       uint32 = 5  // 50ms: direct GPIO polling
	sonarTriggerTicks uint32 = 5  // 50ms: Take previous echo, Trigger next
	mpuUpdateTicks    uint32 = 2  // 20ms: MPU6050 sample/integration
	encoderReadTicks  uint32 = 10 // 100ms: quadrature deltas -> counts/s

	ps2ReconfigIntervalMs int64 = 1000 // retry a missing receiver at most 1/s
	ps2FailLimit          uint8 = 3    // consecutive bad packets = receiver gone
	telemetryIntervalMs   int64 = 100
	drawIntervalMs        int64 = 250
	flushIntervalMs       int64 = 20
	mpuCalibrateDelayMs   int64 = 2000 // keep-still prompt before calibration
)
