package car

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/pid"
)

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

// DriveAllowed 判断当前状态是否允许输出驱动。
// 规则：ready=false 一律禁止；Link 模式允许（UART 保活不依赖 PS2）；
// Manual 必须连接 PS2；Tracker/Auto 在 StopOnLinkLoss=true 时也必须连接 PS2。
// 其他内部模式返回 true，由 control 的 default 分支兜底停车。
func DriveAllowed(ready, conn bool, mode Mode, stopOnLinkLoss bool) bool {
	if !ready {
		return false
	}
	if mode == ModeLink {
		return true
	}
	if !conn {
		if mode == ModeManual {
			return false
		}
		if (mode == ModeTracker || mode == ModeAuto) && stopOnLinkLoss {
			return false
		}
	}
	return true
}

// LinkExpired 判断 Link 控制命令是否已超过 timeout 未刷新。
// last 为零值（从未收到命令）时视为已过期。
func LinkExpired(now, last time.Time, timeout time.Duration) bool {
	if last.IsZero() {
		return true
	}
	return now.Sub(last) > timeout
}
