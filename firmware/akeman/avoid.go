package main

import (
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
)

// 自动避障（从 bak AkeMan 逻辑精简）：超声+红外，非阻塞状态机。
const (
	ObstacleDistThresholdMM = 350
	UltrasonicServoSettleMs = 500
	UltrasonicAngleCenter   = 90
	AutoAvoidAngles         = 4

	UltrasonicAngleShift   = 90
	UltrasonicAngleLeft90  = 90 + UltrasonicAngleShift
	UltrasonicAngleLeft45  = 45 + UltrasonicAngleShift
	UltrasonicAngleRight45 = -45 + UltrasonicAngleShift
	UltrasonicAngleRight90 = -90 + UltrasonicAngleShift

	ArcTurnThrottlePct   = 90
	ArcTurnDuration90Ms  = 3000
	ArcTurnDuration45Ms  = 2500
	ArcTurn180DurationMs = 4000
	TankTurnSpeedPct     = 50

	AvoidLoopInterval = 50 * time.Millisecond
)

var AvoidTurnUseTank = true
var UseYawToEndAvoidTurn = true

const (
	avoidNone = iota
	avoidStop
	avoidScanServo
	avoidScanWait
	avoidScanTrigger
	avoidScanWaitMeas
	avoidScanMeasure
	avoidChoose
	avoidArcTurn
	avoidTurn180
	avoidDone
)

var (
	avoidState          = avoidNone
	avoidPhaseStart     = time.Time{}
	avoidAngleIndex     = 0
	avoidDists          = [AutoAvoidAngles]int32{-1, -1, -1, -1}
	avoidTurnLeft       = false
	avoidTurnDurationMs = ArcTurnDuration90Ms
	isTriggered         = false
	avoidStartYawCenti  = int32(0)
)

var avoidScanAngles = [AutoAvoidAngles]int{
	UltrasonicAngleLeft90, UltrasonicAngleLeft45, UltrasonicAngleRight45, UltrasonicAngleRight90,
}

func handleModeAuto(conn int, throttle *int16, mask uint32, dist int32, tAvoid time.Time) {
	if operateMode != control.ModeAuto {
		return
	}
	if conn == 0 {
		avoidState = avoidNone
		return
	}

	if avoidState == avoidNone {
		setServoAngle(servo.UltrasonicChannel, UltrasonicAngleCenter)
		*throttle = level
		irL := (mask & (1 << BitIrLeft)) != 0
		irR := (mask & (1 << BitIrRight)) != 0
		frontBlocked := (dist >= 0 && dist < ObstacleDistThresholdMM) || irL || irR
		if frontBlocked {
			*throttle = 0
			applyDrive(0, 0)
			avoidState = avoidStop
			avoidPhaseStart = tAvoid
		}
		return
	}

	switch avoidState {
	case avoidStop:
		*throttle = 0
		applyDrive(0, 0)
		if tAvoid.Sub(avoidPhaseStart) >= 200*time.Millisecond {
			avoidAngleIndex = 0
			avoidState = avoidScanServo
		}

	case avoidScanServo:
		setServoAngle(servo.UltrasonicChannel, avoidScanAngles[avoidAngleIndex])
		avoidPhaseStart = tAvoid
		avoidState = avoidScanWait

	case avoidScanWait:
		if tAvoid.Sub(avoidPhaseStart) >= time.Duration(UltrasonicServoSettleMs)*time.Millisecond {
			avoidState = avoidScanTrigger
		}

	case avoidScanTrigger:
		// 主循环已负责 Trigger；这里进入等待测量
		avoidPhaseStart = tAvoid
		avoidState = avoidScanWaitMeas

	case avoidScanWaitMeas:
		if tAvoid.Sub(avoidPhaseStart) >= 40*time.Millisecond {
			avoidState = avoidScanMeasure
		}

	case avoidScanMeasure:
		avoidDists[avoidAngleIndex] = dist
		avoidAngleIndex++
		if avoidAngleIndex >= AutoAvoidAngles {
			avoidState = avoidChoose
		} else {
			avoidState = avoidScanServo
		}

	case avoidChoose:
		best := -1
		bestD := int32(-1)
		for i, d := range avoidDists {
			if d < 0 {
				continue
			}
			if best < 0 || d > bestD {
				best, bestD = i, d
			}
		}
		if best < 0 || bestD < ObstacleDistThresholdMM {
			avoidTurnLeft = true
			avoidTurnDurationMs = ArcTurn180DurationMs
			avoidStartYawCenti = mpu.GetYawCentiDeg()
			avoidPhaseStart = tAvoid
			avoidState = avoidTurn180
			return
		}
		avoidTurnLeft = best <= 1 // 0/1 左侧
		if best == 0 || best == 3 {
			avoidTurnDurationMs = ArcTurnDuration90Ms
		} else {
			avoidTurnDurationMs = ArcTurnDuration45Ms
		}
		avoidStartYawCenti = mpu.GetYawCentiDeg()
		avoidPhaseStart = tAvoid
		avoidState = avoidArcTurn

	case avoidArcTurn:
		turnDir := int16(100)
		if !avoidTurnLeft {
			turnDir = -100
		}
		if AvoidTurnUseTank {
			sp := int16(TankTurnSpeedPct)
			if avoidTurnLeft {
				driver.SetSpeed(-sp, sp)
			} else {
				driver.SetSpeed(sp, -sp)
			}
			servoCtl.SetAngle(servo.TurnChannel, 90)
		} else {
			applyDrive(ArcTurnThrottlePct, turnDir)
		}
		done := tAvoid.Sub(avoidPhaseStart) >= time.Duration(avoidTurnDurationMs)*time.Millisecond
		if UseYawToEndAvoidTurn && mpu != nil {
			dy := mpu.GetYawCentiDeg() - avoidStartYawCenti
			if dy < 0 {
				dy = -dy
			}
			need := int32(9000)
			if avoidTurnDurationMs >= ArcTurn180DurationMs {
				need = 18000
			}
			if dy >= need {
				done = true
			}
		}
		if done {
			applyDrive(0, 0)
			avoidState = avoidDone
			avoidPhaseStart = tAvoid
		}

	case avoidTurn180:
		sp := int16(TankTurnSpeedPct)
		driver.SetSpeed(-sp, sp)
		servoCtl.SetAngle(servo.TurnChannel, 90)
		done := tAvoid.Sub(avoidPhaseStart) >= time.Duration(avoidTurnDurationMs)*time.Millisecond
		if UseYawToEndAvoidTurn && mpu != nil {
			dy := mpu.GetYawCentiDeg() - avoidStartYawCenti
			if dy < 0 {
				dy = -dy
			}
			if dy >= 18000 {
				done = true
			}
		}
		if done {
			applyDrive(0, 0)
			avoidState = avoidDone
			avoidPhaseStart = tAvoid
		}

	case avoidDone:
		setServoAngle(servo.UltrasonicChannel, UltrasonicAngleCenter)
		if tAvoid.Sub(avoidPhaseStart) >= 200*time.Millisecond {
			avoidState = avoidNone
		}
	}
}
