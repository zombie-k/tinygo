package car

/*
================================================================================
避障状态机总览（先看这里）
================================================================================
触发条件：距离 < ThresholdMM 或 左/右红外触发
    │
    v
  Stop ──> ScanServo(0..3) ──> Settle(300ms) ──> Measure
    ^                                              │
    │                                              ├─ 有新样本/超时 → 下一个角度
    │                                              └─ 4 个角度完成 → Decide
    │                                                                  │
    │                                                                  v
    │                                                               Turn
    │                                                                  │
    │                              SettleAfterTurn <── 偏航到角/超时 ─┘
    │                                    │
    │                                    v
    └──────────────── Done <── Cooldown(300ms)
--------------------------------------------------------------------------------
扫描角度与距离下标：
  下标 0：左 90°，舵机 180°
  下标 1：左 45°，舵机 135°
  下标 2：右 45°，舵机  45°
  下标 3：右 90°，舵机   0°
--------------------------------------------------------------------------------
选向规则：
  1) 左侧红外触发 → 下标 0/1 距离置 0；右侧红外 → 下标 2/3 置 0；
  2) 取最大距离方向；
  3) 最大距离仍 < ThresholdMM → 180° 调头；
  4) 45° 与最优 90° 距离差 ≤ Prefer45HysteresisMM → 优先 45°；
  5) 有 IMU：按偏航角到角结束；无 IMU：按 Turn45/90/180Ms 时间兜底。
--------------------------------------------------------------------------------
关键设计：状态机不阻塞、不做 I/O；时间/距离/偏航由调用方注入，
因此可在电脑上模拟完整扫描/转向/冷却过程。
================================================================================
*/

// ===========================================================================
// 避障常量、配置与状态定义
// ===========================================================================

// AvoidScanCount 是避障扫描方向数。
// 4 个方向依次为：左90、左45、右45、右90。
const AvoidScanCount = 4

// TurnMode 选择避障转向方式。
type TurnMode uint8

// 可选转向方式。
const (
	TurnArc  TurnMode = 0 // 前轮打角 + 差速前行的弧线转向
	TurnTank TurnMode = 1 // 前轮打角 + 左右轮反向的原地转向
)

// AvoidConfig 是避障状态机的全部可调参数。
type AvoidConfig struct {
	// ThresholdMM 是触发避障、以及判定“无路可走”的距离阈值（毫米）。
	ThresholdMM int32
	// ScanAngles 是 4 个扫描方向对应的舵机角度，顺序与 dists 一致：
	// 左90、左45、右45、右90。具体数值取决于舵机安装方式。
	ScanAngles [AvoidScanCount]int
	// SettleMs 是舵机转到扫描角后的稳定等待时间。
	SettleMs int64
	// MeasureTimeoutMs 是单次测距等待新样本的超时；超时按无遮挡处理。
	MeasureTimeoutMs int64
	// Prefer45HysteresisMM 是优先 45° 的回差：45° 方向距离不低于
	// 90° 方向距离减去该值时，选 45° 而不是 90°。
	Prefer45HysteresisMM int32
	// ArcThrottle 是弧线转向时的前进油门。
	ArcThrottle int16
	// TankSpeed 是原地转向的目标速度（由 app 使用）。
	TankSpeed int16
	// Turn45Ms/Turn90Ms/Turn180Ms 是无 IMU 时对应角度的转向兜底时长。
	Turn45Ms  int64
	Turn90Ms  int64
	Turn180Ms int64
	// YawToleranceCenti 是偏航到位容差（0.01 度）。
	YawToleranceCenti int32
	// CooldownMs 是转向结束后的冷却时间，冷却期间直行、不再次触发。
	CooldownMs int64
	// SettleAfterTurnMs 是转向结束后的停车稳定时间。
	SettleAfterTurnMs int64
	// UseYaw 为 true 且输入带 IMU 时，用偏航角判定转向结束。
	UseYaw bool
	// TurnMode 选择弧线还是原地转向。
	TurnMode TurnMode
}

// AvoidState 是避障状态机的状态。完整流程：
//
//	AvoidIdle
//	  → AvoidStop（触发：红外遮挡或距离小于阈值）
//	  → AvoidScanServo（舵机转向第 i 个扫描角）
//	  → AvoidSettle（等待舵机稳定 SettleMs）
//	  → AvoidMeasure（等待 SampleSeq 更新或超时）
//	  → 回到 AvoidScanServo（i<4）或进入 AvoidDecide（4 个角测完）
//	  → AvoidTurn（按偏航或时长结束）
//	  → AvoidSettleAfterTurn（停车稳定 SettleAfterTurnMs）
//	  → AvoidCooldown（恢复直行 CooldownMs，期间不重复触发）
//	  → AvoidIdle
type AvoidState uint8

// 状态常量按流程顺序用 iota 编号。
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
//
// 字段说明：
//   - NowMs：调用方提供的单调毫秒时钟，状态机所有超时都基于它；
//   - DistanceMM：超声波最近距离，负数表示暂无有效值；
//   - SampleSeq：测距样本序号，只有序号变化才认为拿到“新”距离，
//     避免在舵机稳定期间把旧样本误当作当前方向的数据；
//   - IRLeft/IRRight：左右红外是否被遮挡（有障碍）；
//   - YawCentiDeg/HasIMU：偏航角及 IMU 是否可用；
//   - BaseThrottle：直行时希望保持的油门。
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
// SonarAngle 是本周期扫描舵机应处的角度；Done 在冷却结束的那一拍置位。
type AvoidOutput struct {
	Throttle   int16
	Turn       int16
	SonarAngle int
	TurnLeft   bool
	State      AvoidState
	Done       bool
}

// AvoidChoice 是选向结果。
// TurnLeft 表示向左转；TargetCentiDeg/TargetDeg 是期望转过的角度大小，
// 方向由 TurnLeft 决定（YawReached 在 left=true 时按负方向比较）。
type AvoidChoice struct {
	TurnLeft       bool
	TargetCentiDeg int32
	TargetDeg      int
}

// ===========================================================================
// 选向算法
// ===========================================================================

// ChooseDirection 融合红外并选择转向方向。dists 顺序为左90/左45/右45/右90。
//
// 步骤：
//  1. 拷贝距离数组，把被红外遮挡一侧的两个方向距离置 0（视作堵死）。
//     左红外遮挡 -> 左90/左45；右红外遮挡 -> 右45/右90。
//  2. 在 4 个方向中取距离最大者（并列时取更靠左的索引，行为确定）。
//  3. 若最大值仍小于 ThresholdMM，说明四周都无路，返回 180° 掉头兜底。
//  4. 45° 优先回差：若最优是左90/右90，而相邻 45° 的距离只比它小
//     Prefer45HysteresisMM 以内，则改选 45°。这样不会为了几毫米的
//     距离优势多做一次大角度转向，减少无效摆动。
//  5. 按最优索引返回方向与目标角度（9000/4500/4500/9000，单位 0.01°）。
//
// 红外与超声波是互补的：超声波只能测一个方向，红外能立即发现侧向
// 近障碍；融合后可以排除“超声看到远处空当、但侧面已被挡住”的方向。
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

// ===========================================================================
// 非阻塞状态机
// ===========================================================================

// Avoider 是非阻塞避障状态机。
// 它不睡眠、不阻塞：每次 Update 只根据 NowMs 判断当前阶段是否结束，
// 由调用方按固定周期（如 20ms）驱动，适合放在单线程控制循环中。
type Avoider struct {
	cfg AvoidConfig // 只读配置

	state           AvoidState            // 当前状态
	phaseMs         int64                 // 进入当前阶段/状态的时间戳
	angle           int                   // 当前扫描方向索引 0..3
	dists           [AvoidScanCount]int32 // 各方向距离，-1 表示尚未测到
	scanSeq         uint32                // 舵机就位时的样本序号基线
	turnLeft        bool                  // 本次转向方向
	turnTargetCenti int32                 // 本次目标角度（0.01°）
	startYawCenti   int32                 // 开始转向时的偏航角
}

// NewAvoider 创建并复位避障状态机。
// 返回指针是因为状态需要跨周期保留；构造时立即 Reset 到 Idle，
// 因此第一次 Update 也返回确定输出。
func NewAvoider(cfg AvoidConfig) *Avoider {
	a := &Avoider{cfg: cfg}
	a.Reset()
	return a
}

// Reset 恢复到空闲状态，并清空扫描结果和转向上下文。
// dists 用 -1 标记“未测量”，与合法距离 0 区分。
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

// State 返回当前状态（用于调试/显示）。
func (a *Avoider) State() AvoidState {
	return a.state
}

// currentScanAngle 返回当前扫描舵机角度，越界时回落到 90°。
// angle 是扫描方向索引，ScanAngles 才是实际舵机角度；回落到 90°
// 可让异常索引不至于把舵机打到极限。
func (a *Avoider) currentScanAngle() int {
	if a.angle < 0 || a.angle >= AvoidScanCount {
		return 90
	}
	return a.cfg.ScanAngles[a.angle]
}

// turnReached 判断偏航是否到达目标。有 IMU 时按偏航结束转向；
// 无 IMU（或未启用偏航）时返回 false，由转向时长兜底。
// 偏航增量 = 当前偏航 - 开始转向时的偏航；方向与目标角度一起交给
// YawReached 做带容差的方向相关比较。
func (a *Avoider) turnReached(in AvoidInput) bool {
	if !a.cfg.UseYaw || !in.HasIMU {
		return false
	}
	return YawReached(in.YawCentiDeg-a.startYawCenti,
		a.turnTargetCenti, a.cfg.YawToleranceCenti, a.turnLeft)
}

// turnDurationMs 返回当前目标角度对应的转向兜底时长。
// 4500、18000 有专用参数，其余（9000）使用 Turn90Ms。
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
// Arc 模式：固定 ArcThrottle 前进，转向量按方向取 ±100，走弧线。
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
//
// 各状态职责：
//   - Idle：直行输出 BaseThrottle、舵机回中；红外遮挡或距离小于阈值
//     时立刻清零输出并进入 Stop。
//   - Stop：输出停车一拍，为扫描做准备，随后进入 ScanServo。
//   - ScanServo：把舵机指向第 angle 个扫描角，记录当前 SampleSeq
//     作为基线，然后进入 Settle 等舵机稳定。
//   - Settle：等待 SettleMs，让超声波波束稳定后再测。
//   - Measure：只有 SampleSeq 变化且距离非负才收下样本；超时则按
//     999（视为无遮挡）记录，避免状态机因传感器无回波而卡死。
//     每收一个方向前进一个索引，4 个方向测完进入 Decide。
//   - Decide：调用 ChooseDirection 选向，记录起始偏航；本拍立即给出
//     转向驱动，少空转一个控制周期。
//   - Turn：持续输出转向驱动，直到偏航到位（有 IMU）或兜底时长到。
//   - SettleAfterTurn：先停车稳定，避免刚转完就测量带入车体晃动。
//   - Cooldown：恢复直行油门并保持 CooldownMs，避免刚避障完又因
//     同一障碍立即触发；冷却结束时置 Done=true。
//   - default：状态异常时防御性 Reset，保证恢复到 Idle。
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
