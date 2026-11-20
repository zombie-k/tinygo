package main

import "time"

// 运行模式（无 ModeConfig 空壳）
const (
	ModeManual  = 0
	ModeTracker = 1
	ModeAuto    = 2
)

// Runtime 是主环唯一可变真相：模式、联锁、遥控量、传感器快照、避障相位。
type Runtime struct {
	Mode  int
	Ready bool
	Level int16

	Conn     int
	Throttle int16
	Turn     int16

	Dist int32
	Mask uint32

	TrkErr int32
	TrkRaw int32

	YawDeg int32

	// 避障
	AvoidState      int
	AvoidPhaseStart time.Time
	AvoidAngleIndex int
	AvoidDists      [AutoAvoidAngles]int32
	AvoidTurnLeft   bool
	AvoidTurnMs     int
	AvoidStartYaw   int32 // 0.01°
	USTriggered     bool
	USServoStick    int16
}

func newRuntime() *Runtime {
	return &Runtime{
		Mode:  ModeManual,
		Ready: false,
		Level: 0,
		Dist:  -1,
	}
}

func (rt *Runtime) setMode(mode int) {
	if rt.Mode == mode {
		return
	}
	rt.Mode = mode
	rt.resetAvoid()
	rt.Throttle = 0
	rt.Turn = 0
}

func (rt *Runtime) resetAvoid() {
	rt.AvoidState = avoidNone
	rt.AvoidAngleIndex = 0
	rt.AvoidTurnLeft = false
	rt.AvoidTurnMs = 0
	rt.AvoidStartYaw = 0
	for i := range rt.AvoidDists {
		rt.AvoidDists[i] = -1
	}
}
