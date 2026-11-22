package car

// AvoidScanCount 是避障扫描方向数。
const AvoidScanCount = 4

// TurnMode 选择避障转向方式。
type TurnMode uint8

const (
	TurnArc  TurnMode = 0 // 前轮打角 + 差速前行的弧线转向
	TurnTank TurnMode = 1 // 前轮打角 + 左右轮反向的原地转向
)

// AvoidConfig 是避障状态机的全部可调参数。
type AvoidConfig struct {
	ThresholdMM          int32
	ScanAngles           [AvoidScanCount]int
	SettleMs             int64
	MeasureTimeoutMs     int64
	Prefer45HysteresisMM int32
	ArcThrottle          int16
	TankSpeed            int16
	Turn45Ms             int64
	Turn90Ms             int64
	Turn180Ms            int64
	YawToleranceCenti    int32
	CooldownMs           int64
	SettleAfterTurnMs    int64
	UseYaw               bool
	TurnMode             TurnMode
}

// AvoidState 是避障状态机的状态。
type AvoidState uint8

const (
	AvoidIdle AvoidState = iota
	AvoidStop
	AvoidScanServo
	AvoidSettle
	AvoidMeasure
	AvoidDecide
	AvoidTurn
	AvoidSettleAfterTurn
	AvoidCooldown
)

// AvoidInput 是每个控制周期的输入。DistanceMM 为最近一次有效距离，
// SampleSeq 在每次新样本时递增，用于判断测量是否已更新。
type AvoidInput struct {
	NowMs        int64
	DistanceMM   int32
	SampleSeq    uint32
	IRLeft       bool
	IRRight      bool
	YawCentiDeg  int32
	HasIMU       bool
	BaseThrottle int16
}

// AvoidOutput 是状态机输出。Tank 模式下 Throttle/Turn 为 0，
// 由 app 根据 TurnLeft 自行执行原地转向。
type AvoidOutput struct {
	Throttle   int16
	Turn       int16
	SonarAngle int
	TurnLeft   bool
	State      AvoidState
	Done       bool
}

// AvoidChoice 是选向结果。
type AvoidChoice struct {
	TurnLeft       bool
	TargetCentiDeg int32
	TargetDeg      int
}

// ChooseDirection 融合红外并选择转向方向。dists 顺序为左90/左45/右45/右90。
func ChooseDirection(dists [AvoidScanCount]int32, irLeft, irRight bool, cfg AvoidConfig) AvoidChoice {
	d := dists
	if irLeft {
		d[0] = 0
		d[1] = 0
	}
	if irRight {
		d[2] = 0
		d[3] = 0
	}

	best := 0
	for i := 1; i < AvoidScanCount; i++ {
		if d[i] > d[best] {
			best = i
		}
	}
	if d[best] < cfg.ThresholdMM {
		return AvoidChoice{TurnLeft: true, TargetCentiDeg: 18000, TargetDeg: 180}
	}

	// 45° 与最优 90° 差距不大时，优先 45°，避免过度转向。
	if best == 0 && d[1] >= d[0]-cfg.Prefer45HysteresisMM {
		best = 1
	}
	if best == 3 && d[2] >= d[3]-cfg.Prefer45HysteresisMM {
		best = 2
	}

	switch best {
	case 0:
		return AvoidChoice{TurnLeft: true, TargetCentiDeg: 9000, TargetDeg: 90}
	case 1:
		return AvoidChoice{TurnLeft: true, TargetCentiDeg: 4500, TargetDeg: 45}
	case 2:
		return AvoidChoice{TurnLeft: false, TargetCentiDeg: 4500, TargetDeg: 45}
	default:
		return AvoidChoice{TurnLeft: false, TargetCentiDeg: 9000, TargetDeg: 90}
	}
}

// Avoider 是非阻塞避障状态机。
type Avoider struct {
	cfg AvoidConfig

	state           AvoidState
	phaseMs         int64
	angle           int
	dists           [AvoidScanCount]int32
	scanSeq         uint32
	turnLeft        bool
	turnTargetCenti int32
	startYawCenti   int32
}

// NewAvoider 创建并复位避障状态机。
func NewAvoider(cfg AvoidConfig) *Avoider {
	a := &Avoider{cfg: cfg}
	a.Reset()
	return a
}

// Reset 恢复到空闲状态。
func (a *Avoider) Reset() {
	a.state = AvoidIdle
	a.phaseMs = 0
	a.angle = 0
	a.dists = [AvoidScanCount]int32{-1, -1, -1, -1}
	a.scanSeq = 0
	a.turnLeft = false
	a.turnTargetCenti = 0
	a.startYawCenti = 0
}

// State 返回当前状态。
func (a *Avoider) State() AvoidState {
	return a.state
}

// currentScanAngle 返回当前扫描舵机角度，越界时回落到 90°。
func (a *Avoider) currentScanAngle() int {
	if a.angle < 0 || a.angle >= AvoidScanCount {
		return 90
	}
	return a.cfg.ScanAngles[a.angle]
}

// turnReached 判断偏航是否到达目标。有 IMU 时按偏航结束转向；
// 无 IMU（或未启用偏航）时返回 false，由转向时长兜底。
func (a *Avoider) turnReached(in AvoidInput) bool {
	if !a.cfg.UseYaw || !in.HasIMU {
		return false
	}
	return YawReached(in.YawCentiDeg-a.startYawCenti,
		a.turnTargetCenti, a.cfg.YawToleranceCenti, a.turnLeft)
}

// turnDurationMs 返回当前目标角度对应的转向兜底时长。
func (a *Avoider) turnDurationMs() int64 {
	switch a.turnTargetCenti {
	case 4500:
		return a.cfg.Turn45Ms
	case 18000:
		return a.cfg.Turn180Ms
	default:
		return a.cfg.Turn90Ms
	}
}

// turnCommand 按转向模式给出驱动量。Tank 模式返回 0，由 app 原地转向。
func (a *Avoider) turnCommand() (throttle, turn int16) {
	if a.cfg.TurnMode == TurnTank {
		return 0, 0
	}
	turn = 100
	if a.turnLeft {
		turn = -100
	}
	return a.cfg.ArcThrottle, turn
}

// Update 推进状态机。每次调用最多返回一个 20ms 控制周期的输出。
func (a *Avoider) Update(in AvoidInput) AvoidOutput {
	out := AvoidOutput{State: a.state, SonarAngle: a.currentScanAngle()}

	switch a.state {
	case AvoidIdle:
		out.SonarAngle = 90
		out.Throttle = Clamp100(int32(in.BaseThrottle))
		if in.IRLeft || in.IRRight ||
			(in.DistanceMM >= 0 && in.DistanceMM < a.cfg.ThresholdMM) {
			a.state = AvoidStop
			a.phaseMs = in.NowMs
			a.angle = 0
			a.dists = [AvoidScanCount]int32{-1, -1, -1, -1}
			out.Throttle = 0
			out.Turn = 0
			out.State = a.state
		}
		return out

	case AvoidStop:
		out.Throttle = 0
		out.Turn = 0
		a.angle = 0
		out.SonarAngle = a.currentScanAngle()
		a.state = AvoidScanServo
		a.phaseMs = in.NowMs
		out.State = a.state
		return out

	case AvoidScanServo:
		out.SonarAngle = a.currentScanAngle()
		a.scanSeq = in.SampleSeq
		a.state = AvoidSettle
		a.phaseMs = in.NowMs
		out.State = a.state
		return out

	case AvoidSettle:
		out.SonarAngle = a.currentScanAngle()
		if in.NowMs-a.phaseMs >= a.cfg.SettleMs {
			a.state = AvoidMeasure
			a.phaseMs = in.NowMs
		}
		out.State = a.state
		return out

	case AvoidMeasure:
		out.SonarAngle = a.currentScanAngle()
		got := false
		if in.SampleSeq != a.scanSeq && in.DistanceMM >= 0 {
			a.dists[a.angle] = in.DistanceMM
			got = true
		} else if in.NowMs-a.phaseMs >= a.cfg.MeasureTimeoutMs {
			// 超时视为无遮挡，避免状态机卡死。
			a.dists[a.angle] = 999
			got = true
		}
		if got {
			a.angle++
			if a.angle >= AvoidScanCount {
				a.state = AvoidDecide
			} else {
				a.state = AvoidScanServo
			}
			a.phaseMs = in.NowMs
		}
		out.State = a.state
		return out

	case AvoidDecide:
		choice := ChooseDirection(a.dists, in.IRLeft, in.IRRight, a.cfg)
		a.turnLeft = choice.TurnLeft
		a.turnTargetCenti = choice.TargetCentiDeg
		a.startYawCenti = in.YawCentiDeg
		a.state = AvoidTurn
		a.phaseMs = in.NowMs
		out.State = a.state
		out.TurnLeft = a.turnLeft
		// 决策周期立即给出转向驱动，避免多空转一个控制周期。
		out.Throttle, out.Turn = a.turnCommand()
		return out

	case AvoidTurn:
		out.TurnLeft = a.turnLeft
		out.Throttle, out.Turn = a.turnCommand()
		if a.turnReached(in) || in.NowMs-a.phaseMs >= a.turnDurationMs() {
			a.state = AvoidSettleAfterTurn
			a.phaseMs = in.NowMs
			out.Throttle = 0
			out.Turn = 0
		}
		out.State = a.state
		return out

	case AvoidSettleAfterTurn:
		out.Throttle = 0
		out.Turn = 0
		out.SonarAngle = 90
		if in.NowMs-a.phaseMs >= a.cfg.SettleAfterTurnMs {
			a.state = AvoidCooldown
			a.phaseMs = in.NowMs
		}
		out.State = a.state
		return out

	case AvoidCooldown:
		out.Throttle = Clamp100(int32(in.BaseThrottle))
		out.Turn = 0
		out.SonarAngle = 90
		if in.NowMs-a.phaseMs >= a.cfg.CooldownMs {
			a.state = AvoidIdle
			out.Done = true
		}
		out.State = a.state
		return out

	default:
		a.Reset()
		out.State = AvoidIdle
		out.SonarAngle = 90
		return out
	}
}
