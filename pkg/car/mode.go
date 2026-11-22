package car

import "github.com/zombie-k/tinygo/pkg/pid"

// Mode 是固件运行模式。
type Mode uint8

const (
	ModeManual  Mode = 0
	ModeTracker Mode = 1
	ModeAuto    Mode = 2
	ModeLink    Mode = 3
)

// ManualConfig 是手动模式的缩放参数。
type ManualConfig struct {
	Level               int16
	SteeringGainPct     int16
	ObstacleThrottleCap int16
}

// ManualOutput 计算手动模式的油门与转向。level 只在这里缩放一次。
func ManualOutput(stickY, stickX int16, obstacle bool, cfg ManualConfig) (throttle, turn int16) {
	level := cfg.Level
	if level < 0 {
		level = 0
	}
	if level > 100 {
		level = 100
	}
	throttle = Clamp100(int32(stickY) * int32(level) / 100)
	turn = Clamp100(int32(stickX) * int32(cfg.SteeringGainPct) / 100)
	if obstacle && cfg.ObstacleThrottleCap > 0 && throttle > cfg.ObstacleThrottleCap {
		throttle = cfg.ObstacleThrottleCap
	}
	return throttle, turn
}

// TrackerOutput 返回循迹模式的油门与转向。
func TrackerOutput(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) (throttle, turn int16) {
	return Clamp100(int32(level)), TrackerTurn(err, level, ctrl, cfg)
}

// LinkOutput 对 Link 模式下发值做限幅。
func LinkOutput(throttle, turn int16) (int16, int16) {
	return Clamp100(int32(throttle)), Clamp100(int32(turn))
}
