package main

import (
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/remote"
)

func handleManual(rt *Runtime, ps2 *remote.PlayStation) {
	if rt.Mode != ModeManual || rt.Conn != 1 {
		return
	}

	usStick := ps2.GetStick(remote.PSS_LY)
	rawThrottle := -ps2.GetStick(remote.PSS_RY)
	rawTurn := ps2.GetStick(remote.PSS_LX)

	throttle := int16(int32(rawThrottle) * int32(rt.Level) / 100)
	turn := int16(int32(rawTurn) * int32(rt.Level) / 100)

	irL := (rt.Mask & (1 << ioctrl.BitIrFrontLeft)) != 0
	irR := (rt.Mask & (1 << ioctrl.BitIrFrontRight)) != 0
	if (irL || irR) && throttle > 30 {
		throttle = 30
	}

	applyDrive(rt, throttle, turn)
	setUltrasonicStick(rt, usStick)
}
