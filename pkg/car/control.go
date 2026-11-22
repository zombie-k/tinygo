package car

import "github.com/zombie-k/tinygo/pkg/pid"

// PIDConfig 是循迹 PID 的默认参数。
type PIDConfig struct {
	Kp, Ki, Kd  int32
	MaxIntegral int32
}

// TrackerConfig 描述循迹转向的限幅策略。
type TrackerConfig struct {
	MaxTurnMin   int16
	MaxTurnMax   int16
	TurnPerLevel int16
	PID          PIDConfig
}

// TrackerTurn 计算循迹转向量。err 为五路循迹误差（约 -200..200）。
func TrackerTurn(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) int16 {
	if level < 0 {
		level = 0
	}
	if level > 100 {
		level = 100
	}
	turn := Clamp100(ctrl.Compute(0, err) / 1000)

	maxTurn := int16(int32(level) * int32(cfg.TurnPerLevel))
	if maxTurn < cfg.MaxTurnMin {
		maxTurn = cfg.MaxTurnMin
	}
	if maxTurn > cfg.MaxTurnMax {
		maxTurn = cfg.MaxTurnMax
	}
	if turn > maxTurn {
		turn = maxTurn
	}
	if turn < -maxTurn {
		turn = -maxTurn
	}
	return turn
}

// YawTurn 根据偏航误差计算转向量，gainP 一般取 2..5。
func YawTurn(errorCentiDeg, gainP int32) int16 {
	return Clamp100(errorCentiDeg * gainP / 100)
}

// YawReached 判断偏航增量是否达到目标角度。
// 约定右转为正；left=true 时检查负方向。
func YawReached(deltaCentiDeg, targetCentiDeg, toleranceCentiDeg int32, left bool) bool {
	if toleranceCentiDeg < 0 {
		toleranceCentiDeg = 0
	}
	threshold := targetCentiDeg - toleranceCentiDeg
	if threshold < 0 {
		threshold = 0
	}
	if left {
		return deltaCentiDeg <= -threshold
	}
	return deltaCentiDeg >= threshold
}
