package main

import (
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/sensor/tracking"
)

func handleTracker(rt *Runtime, tracker *tracking.Tracker, ctl *pid.Controller) {
	if rt.Mode != ModeTracker {
		return
	}

	rt.TrkErr = tracker.GetErrors()
	rt.TrkRaw = ctl.Compute(0, rt.TrkErr)
	turn := int16(rt.TrkRaw / 1000)
	throttle := rt.Level

	maxTurn := rt.Level * 2
	if maxTurn < 30 {
		maxTurn = 30
	}
	if maxTurn > 100 {
		maxTurn = 100
	}
	if turn > maxTurn {
		turn = maxTurn
	}
	if turn < -maxTurn {
		turn = -maxTurn
	}

	applyDrive(rt, throttle, turn)
}
