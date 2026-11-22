package main

import (
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"time"
)

// ModeAuto 常量与精简 FSM（无死状态）
const (
	ObstacleDistThresholdMM = 350
	UltrasonicServoSettleMs = 250 // 旧版 500ms 偏钝；MG996R 90° 约 250ms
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

// AvoidTurnUseTank true=坦克（前轮回正） false=弧线差速
var AvoidTurnUseTank = true

// UseYawToEndAvoidTurn 为 true 时以 MPU 偏航达目标结束转弯，否则仅按时间
var UseYawToEndAvoidTurn = true

const (
	avoidNone = iota
	avoidStop
	avoidScanServo
	avoidScanWait
	avoidScanMeasure
	avoidChoose
	avoidArcTurn
	avoidTurn180
	avoidDone
)

var avoidScanAngles = [AutoAvoidAngles]int{
	UltrasonicAngleLeft90,
	UltrasonicAngleLeft45,
	UltrasonicAngleRight45,
	UltrasonicAngleRight90,
}

func handleAuto(rt *Runtime, now time.Time) {
	if rt.Mode != ModeAuto {
		return
	}
	if rt.Conn == 0 {
		rt.resetAvoid()
		return
	}

	if rt.AvoidState == avoidNone {
		setUltrasonicAngle(UltrasonicAngleCenter)
		applyDrive(rt, rt.Level, turnMid)
		irL := (rt.Mask & (1 << ioctrl.BitIrFrontLeft)) != 0
		irR := (rt.Mask & (1 << ioctrl.BitIrFrontRight)) != 0
		if (rt.Dist >= 0 && rt.Dist < ObstacleDistThresholdMM) || irL || irR {
			rt.AvoidState = avoidStop
			rt.AvoidPhaseStart = now
			stopDrive(rt)
		}
		return
	}

	runAvoidFSM(rt, now)
}

func yawDeltaCenti(rt *Runtime) int32 {
	if mpu == nil {
		return 0
	}
	return mpu.GetYawCentiDeg() - rt.AvoidStartYaw
}

func runAvoidFSM(rt *Runtime, now time.Time) {
	elapsed := now.Sub(rt.AvoidPhaseStart)
	irL := (rt.Mask & (1 << ioctrl.BitIrFrontLeft)) != 0
	irR := (rt.Mask & (1 << ioctrl.BitIrFrontRight)) != 0

	switch rt.AvoidState {
	case avoidStop:
		stopDrive(rt)
		rt.AvoidAngleIndex = 0
		rt.AvoidState = avoidScanServo
		rt.AvoidPhaseStart = now

	case avoidScanServo:
		setUltrasonicAngle(avoidScanAngles[rt.AvoidAngleIndex])
		rt.AvoidState = avoidScanWait
		rt.AvoidPhaseStart = now

	case avoidScanWait:
		if elapsed >= UltrasonicServoSettleMs*time.Millisecond {
			rt.AvoidState = avoidScanMeasure
			rt.AvoidPhaseStart = now
		}

	case avoidScanMeasure:
		d := rt.Dist
		if d < 0 {
			d = 999
		}
		rt.AvoidDists[rt.AvoidAngleIndex] = d
		rt.AvoidAngleIndex++
		if rt.AvoidAngleIndex < AutoAvoidAngles {
			rt.AvoidState = avoidScanServo
		} else {
			setUltrasonicStick(rt, 0)
			rt.AvoidState = avoidChoose
		}
		rt.AvoidPhaseStart = now

	case avoidChoose:
		if irL {
			rt.AvoidDists[0] = 0
			rt.AvoidDists[1] = 0
		}
		if irR {
			rt.AvoidDists[2] = 0
			rt.AvoidDists[3] = 0
		}
		bestIdx := 0
		bestDist := rt.AvoidDists[0]
		for i := 1; i < AutoAvoidAngles; i++ {
			if rt.AvoidDists[i] > bestDist {
				bestDist = rt.AvoidDists[i]
				bestIdx = i
			}
		}
		if UseYawToEndAvoidTurn && mpu != nil {
			rt.AvoidStartYaw = mpu.GetYawCentiDeg()
		}
		if bestDist < ObstacleDistThresholdMM {
			rt.AvoidTurnLeft = true
			rt.AvoidTurnMs = ArcTurn180DurationMs
			rt.AvoidState = avoidTurn180
		} else {
			rt.AvoidTurnLeft = bestIdx <= 1
			if bestIdx == 1 || bestIdx == 2 {
				rt.AvoidTurnMs = ArcTurnDuration45Ms
			} else {
				rt.AvoidTurnMs = ArcTurnDuration90Ms
			}
			rt.AvoidState = avoidArcTurn
		}
		rt.AvoidPhaseStart = now

	case avoidArcTurn:
		runTurnPhase(rt, elapsed, targetDeltaForMs(rt.AvoidTurnMs))

	case avoidTurn180:
		runTurnPhase(rt, elapsed, 18000)

	case avoidDone:
		setUltrasonicAngle(UltrasonicAngleCenter)
		rt.resetAvoid()

	default:
		rt.resetAvoid()
	}
}

func targetDeltaForMs(ms int) int32 {
	if ms == ArcTurnDuration45Ms {
		return 4500
	}
	return 9000
}

func runTurnPhase(rt *Runtime, elapsed time.Duration, targetDelta int32) {
	delta := yawDeltaCenti(rt)
	yawOK := UseYawToEndAvoidTurn && mpu != nil &&
		((rt.AvoidTurnLeft && delta <= -targetDelta) || (!rt.AvoidTurnLeft && delta >= targetDelta))
	timeOK := elapsed >= time.Duration(rt.AvoidTurnMs)*time.Millisecond

	if AvoidTurnUseTank {
		doTankTurn(TankTurnSpeedPct, rt.AvoidTurnLeft)
	} else {
		turnDir := int16(100)
		if rt.AvoidTurnLeft {
			turnDir = -100
		}
		applyDrive(rt, ArcTurnThrottlePct, turnDir)
	}

	if yawOK || timeOK {
		stopDrive(rt)
		rt.AvoidState = avoidDone
		rt.AvoidPhaseStart = time.Now()
	}
}
