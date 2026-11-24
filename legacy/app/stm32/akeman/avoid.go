package main

import (
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"time"
)

// MODE_AUTO 自动避障：独立模式，手柄设 level 作为基础速度，超声波+红外融合避障
const (
	OBSTACLE_DIST_THRESHOLD_MM = 350 // 距离低于此值(mm)触发避障
	ULTRASONIC_SERVO_SETTLE_MS = 500 // 舵机到位等待(ms)，MG996R 约 0.17s/60°，90° 约 250ms；供电偏低可适当加大
	ULTRASONIC_ANGLE_CENTER    = 90  // 超声波舵机正前方
	AUTO_AVOID_ANGLES          = 4   // 检测方向数：左90/左45/右45/右90

	ULTRASONIC_ANGLE_SHIFT   = 90
	ULTRASONIC_ANGLE_LEFT90  = 90 + ULTRASONIC_ANGLE_SHIFT
	ULTRASONIC_ANGLE_LEFT45  = 45 + ULTRASONIC_ANGLE_SHIFT
	ULTRASONIC_ANGLE_RIGHT45 = -45 + ULTRASONIC_ANGLE_SHIFT
	ULTRASONIC_ANGLE_RIGHT90 = -90 + ULTRASONIC_ANGLE_SHIFT
	// 弧线转向：前轮打满 + 差速，前轮指向运动方向，不拖胎
	ARC_TURN_THROTTLE_PCT    = 90   // 弧线转向时油门(0~100)
	ARC_TURN_DURATION_90_MS  = 3000 // 约 90° 弧线转向时长(ms)
	ARC_TURN_DURATION_45_MS  = 2500 // 约 45° 弧线转向时长(ms)
	ARC_TURN_180_DURATION_MS = 4000 // 调头 180° 时长(ms)
	// 坦克转向：前轮回正，左右轮反向，可对比测试
	TANK_TURN_SPEED_PCT = 50 // 坦克转向时轮速(0~100)

	// 避障状态机运行周期：比 100ms 更短，转向时长更准、响应更快
	AVOID_LOOP_INTERVAL = 50 * time.Millisecond
)

// AvoidTurnUseTank true=坦克式转向 false=弧线转向，编译时改这里对比测试
var AvoidTurnUseTank = true

// 避障状态机(非阻塞)：4 方向测距 + 红外融合 + 可选 180° 调头
const (
	AVOID_NONE = iota
	AVOID_STOP
	AVOID_SCAN_SERVO
	AVOID_SCAN_WAIT
	AVOID_SCAN_TRIGGER
	AVOID_SCAN_WAIT_MEAS
	AVOID_SCAN_MEASURE
	AVOID_CHOOSE
	AVOID_ARC_TURN
	AVOID_TURN180
	AVOID_DONE
)

var (
	avoidState          = AVOID_NONE
	avoidPhaseStart     = time.Time{}
	avoidAngleIndex     = 0
	avoidDists          = [AUTO_AVOID_ANGLES]int32{-1, -1, -1, -1}
	avoidTurnLeft       = false // true=左转
	avoidTurnDurationMs = ARC_TURN_DURATION_90_MS
	isTriggered         = false    // 预触发已发，由 50ms 环置 true、读距时置 false
	avoidStartYawCenti  = int32(0) // 进入转弯时的偏航(0.01°)，用于按角度结束转弯

	ultrasonicServoTurn = 0
)

// UseYawToEndAvoidTurn 为 true 时，避障转弯以 MPU 偏航角达到目标结束，否则仅按时间
var UseYawToEndAvoidTurn = true

// 4 个检测方向对应的舵机角度(度)
var avoidScanAngles = [AUTO_AVOID_ANGLES]int{ULTRASONIC_ANGLE_LEFT90, ULTRASONIC_ANGLE_LEFT45, ULTRASONIC_ANGLE_RIGHT45, ULTRASONIC_ANGLE_RIGHT90}

func handleModeAuto(conn int, throttle *int16, mask uint32, dist int32, tAvoid time.Time) {
	if operateMode != MODE_AUTO {
		return
	}
	if conn == 0 {
		avoidState = AVOID_NONE
		return
	}

	if avoidState == AVOID_NONE {
		setServoAngle(ULTRASONIC_CHANNEL, ULTRASONIC_ANGLE_CENTER)
		*throttle = level
		UpdateCarState(*throttle, TURN_MID_TICK)
		irL := (mask & (1 << ioctrl.BIT_IR_FRONT_LEFT)) != 0
		irR := (mask & (1 << ioctrl.BIT_IR_FRONT_RIGHT)) != 0
		if (dist >= 0 && dist < OBSTACLE_DIST_THRESHOLD_MM) || (irL || irR) {
			avoidState = AVOID_STOP
			avoidPhaseStart = tAvoid
			UpdateCarState(0, TURN_MID_TICK)
		}
	} else {
		runAvoidanceStateMachine(dist, tAvoid, mask)
	}
}

// TurnFromYawError 根据偏航误差计算转向量，用于航向保持或按角度转弯。
// errorCentiDeg = 目标偏航(0.01°) - 当前偏航(0.01°)；gainP 放大系数，一般 2～5。
// 返回 turn 范围 -100～100，可直接传给 UpdateCarState(throttle, turn)。
func TurnFromYawError(errorCentiDeg int32, gainP int32) int16 {
	raw := int16(errorCentiDeg * gainP / 100)
	if raw > 100 {
		return 100
	}
	if raw < -100 {
		return -100
	}
	return raw
}

// YawDeltaCentiDeg 当前偏航与某次记录值的差值(0.01°)，用于“转够 90° 就停”等逻辑
func YawDeltaCentiDeg(startCentiDeg int32) int32 {
	if mpu == nil {
		return 0
	}
	return mpu.GetYawCentiDeg() - startCentiDeg
}

// setSteeringCenter 前轮转向舵机回正(90°)，坦克转向时使用
func setSteeringCenter() {
	servoCtl.SetPulse(TURN_CHANNEL, MID_PULSE_NS)
}

// DoTankTurn 坦克式原地转向：前轮打满到一侧，左右轮反向。speed 0~100，turnLeft 为 true 则左转
func DoTankTurn(speed int16, turnLeft bool) {
	// setSteeringCenter() // 历史：回正前轮；现行：打满侧向帮助原地转
	if turnLeft {
		servoCtl.SetPulse(TURN_CHANNEL, TURN_MAX_PULSE_NS)
		driver.SetSpeed(-speed, speed)
	} else {
		servoCtl.SetPulse(TURN_CHANNEL, TURN_MIN_PULSE_NS)
		driver.SetSpeed(speed, -speed)
	}
}

func runAvoidanceStateMachine(dist int32, now time.Time, mask uint32) {
	elapsed := now.Sub(avoidPhaseStart)
	obstacleLeft := (mask & (1 << ioctrl.BIT_IR_FRONT_LEFT)) != 0
	obstacleRight := (mask & (1 << ioctrl.BIT_IR_FRONT_RIGHT)) != 0

	switch avoidState {
	case AVOID_STOP:
		UpdateCarState(0, 0)
		avoidAngleIndex = 0
		avoidState = AVOID_SCAN_SERVO
		avoidPhaseStart = now

	case AVOID_SCAN_SERVO:
		setServoAngle(ULTRASONIC_CHANNEL, avoidScanAngles[avoidAngleIndex])
		avoidState = AVOID_SCAN_WAIT
		avoidPhaseStart = now

	case AVOID_SCAN_WAIT:
		if elapsed >= ULTRASONIC_SERVO_SETTLE_MS*time.Millisecond {
			avoidState = AVOID_SCAN_MEASURE
			avoidPhaseStart = now
		}

	case AVOID_SCAN_TRIGGER:
		// 不在此处 Trigger，复用 50ms 环里的预触发，节省耗时
		avoidState = AVOID_SCAN_WAIT_MEAS
		avoidPhaseStart = now

	case AVOID_SCAN_WAIT_MEAS:
		avoidState = AVOID_SCAN_MEASURE

	case AVOID_SCAN_MEASURE:
		if dist < 0 {
			dist = 999
		}
		avoidDists[avoidAngleIndex] = dist
		avoidAngleIndex++
		if avoidAngleIndex < AUTO_AVOID_ANGLES {
			avoidState = AVOID_SCAN_SERVO
		} else {
			setUltrasonicServoPulse(0)
			avoidState = AVOID_CHOOSE
		}
		avoidPhaseStart = now

	case AVOID_CHOOSE:
		// 红外融合：irLeft 有信号则左转方向(左90°、左45°)视为有障；irRight 有信号则右转方向(右45°、右90°)视为有障。
		if obstacleLeft {
			avoidDists[0] = 0
			avoidDists[1] = 0
		}
		if obstacleRight {
			avoidDists[2] = 0
			avoidDists[3] = 0
		}
		bestIdx := 0
		bestDist := avoidDists[0]
		for i := 1; i < AUTO_AVOID_ANGLES; i++ {
			if avoidDists[i] > bestDist {
				bestDist = avoidDists[i]
				bestIdx = i
			}
		}
		if bestDist < OBSTACLE_DIST_THRESHOLD_MM {
			avoidTurnLeft = true
			avoidTurnDurationMs = ARC_TURN_180_DURATION_MS
			if UseYawToEndAvoidTurn && mpu != nil {
				avoidStartYawCenti = mpu.GetYawCentiDeg()
			}
			avoidState = AVOID_TURN180
			avoidPhaseStart = now
		} else {
			avoidTurnLeft = bestIdx <= 1
			if bestIdx == 1 || bestIdx == 2 {
				avoidTurnDurationMs = ARC_TURN_DURATION_45_MS
			} else {
				avoidTurnDurationMs = ARC_TURN_DURATION_90_MS
			}
			if UseYawToEndAvoidTurn && mpu != nil {
				avoidStartYawCenti = mpu.GetYawCentiDeg()
			}
			avoidState = AVOID_ARC_TURN
			avoidPhaseStart = now
		}

	case AVOID_ARC_TURN:
		targetDelta := int32(9000)
		if avoidTurnDurationMs == ARC_TURN_DURATION_45_MS {
			targetDelta = 4500
		}
		delta := YawDeltaCentiDeg(avoidStartYawCenti)
		yawReached := UseYawToEndAvoidTurn && mpu != nil &&
			((avoidTurnLeft && delta <= -targetDelta) || (!avoidTurnLeft && delta >= targetDelta))
		if AvoidTurnUseTank {
			DoTankTurn(TANK_TURN_SPEED_PCT, avoidTurnLeft)
			if yawReached || elapsed >= time.Duration(avoidTurnDurationMs)*time.Millisecond {
				UpdateCarState(0, TURN_MID_TICK)
				avoidState = AVOID_DONE
				avoidPhaseStart = now
			}
		} else {
			turnDir := int16(100)
			if avoidTurnLeft {
				turnDir = -100
			}
			UpdateCarState(ARC_TURN_THROTTLE_PCT, turnDir)
			if yawReached || elapsed >= time.Duration(avoidTurnDurationMs)*time.Millisecond {
				UpdateCarState(0, TURN_MID_TICK)
				avoidState = AVOID_DONE
				avoidPhaseStart = now
			}
		}

	case AVOID_TURN180:
		delta := YawDeltaCentiDeg(avoidStartYawCenti)
		yaw180Reached := UseYawToEndAvoidTurn && mpu != nil &&
			((avoidTurnLeft && delta <= -18000) || (!avoidTurnLeft && delta >= 18000))
		if AvoidTurnUseTank {
			DoTankTurn(TANK_TURN_SPEED_PCT, avoidTurnLeft)
			if yaw180Reached || elapsed >= ARC_TURN_180_DURATION_MS*time.Millisecond {
				UpdateCarState(0, TURN_MID_TICK)
				avoidState = AVOID_DONE
				avoidPhaseStart = now
			}
		} else {
			turnDir := int16(100)
			if avoidTurnLeft {
				turnDir = -100
			}
			UpdateCarState(ARC_TURN_THROTTLE_PCT, turnDir)
			if yaw180Reached || elapsed >= ARC_TURN_180_DURATION_MS*time.Millisecond {
				UpdateCarState(0, TURN_MID_TICK)
				avoidState = AVOID_DONE
				avoidPhaseStart = now
			}
		}
	case AVOID_DONE:
		setServoAngle(ULTRASONIC_CHANNEL, ULTRASONIC_ANGLE_CENTER)
		avoidState = AVOID_NONE

	default:
		avoidState = AVOID_NONE
	}
}
