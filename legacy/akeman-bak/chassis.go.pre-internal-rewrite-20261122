package main

import (
	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"github.com/zombie-k/tinygo/pkg/servoctrl"
)

const turnMid = 0

// applyDrive 应用油门/转向。throttle/turn 已由模式侧按 level 缩放。
// 前轮舵机 + 内侧轮减速差速（非 ArcadeDrive）。
func applyDrive(rt *Runtime, throttle, turn int16) {
	rt.Throttle = throttle
	rt.Turn = turn
	if !rt.Ready {
		driver.SetSpeed(0, 0)
		i2cbus.RunControl(func() {
			servoCtl.SetPulse(servoctrl.TurnChannel, servoctrl.MidPulseNs)
		})
		return
	}

	base := int32(throttle)
	var left, right int32
	if turn > 0 {
		left = base
		right = base * int32(100-turn) / 100
	} else {
		left = base * int32(100+turn) / 100
		right = base
	}

	i2cbus.RunControl(func() {
		servoCtl.SetPulse(servoctrl.TurnChannel, servoctrl.TurnPulseFromStick(turn, 50_000))
	})
	driver.SetSpeed(int16(left), int16(right))
}

func stopDrive(rt *Runtime) {
	applyDrive(rt, 0, turnMid)
}

func setUltrasonicStick(rt *Runtime, stick int16) {
	rt.USServoStick = stick
	i2cbus.RunControl(func() {
		servoCtl.SetFromStick(servoctrl.UltrasonicChannel, stick)
	})
}

func setUltrasonicAngle(angle int) {
	i2cbus.RunControl(func() {
		servoCtl.SetAngle(servoctrl.UltrasonicChannel, angle)
	})
}

func setSteeringCenter() {
	i2cbus.RunControl(func() {
		servoCtl.SetPulse(servoctrl.TurnChannel, servoctrl.MidPulseNs)
	})
}

// doTankTurn 真坦克：前轮回正，左右轮反向。
func doTankTurn(speed int16, turnLeft bool) {
	setSteeringCenter()
	if turnLeft {
		driver.SetSpeed(-speed, speed)
	} else {
		driver.SetSpeed(speed, -speed)
	}
}
