// 非阻塞自动避障状态机（纯 Go，零堆分配，uint32 毫秒时钟）：
// Idle(航向保持巡航) -> Stopping(100ms 刹车) -> 4 扇区 [180°,135°,45°,0°] ScanSet/ScanSettle/ScanSample
// -> Choose(融合 IR + 45° 滞回优先) -> Turn(复用 maneuver.go TurnLoopState 闭环转向) -> Cooldown -> Idle。
//
// 关键改进：
//   - AvoidInput 仅传 *AvoidConfig 与 *HeadingHoldConfig 指针，杜绝每拍栈拷贝整块 Config；
//   - ResetAvoid 永不清零 State.Heading 热调参数；
//   - 扫描稳定等待时间动态对齐 max(ScanSettleMs, muteMs + 3×SonarPeriodMs)，保证每扇区采满 3 点中值；
//   - AVOID_TURN 复用 TurnLoopState 梯形/PD 闭环并在遥测中上报真实 Turn 值。
package control

const (
	AVOID_STOPPING_MS         uint32 = 100
	AVOID_TURN_BRAKE_MS       uint32 = 120
	AVOID_INVALID_DISTANCE_MM int32  = 0
	AVOID_MIN_ECHO_WAIT_MS    uint32 = 50
	AVOID_MAX_TOTAL_MS        uint32 = 10_000

	AVOID_TARGET_45_CENTI_DEG  int32 = 4500
	AVOID_TARGET_90_CENTI_DEG  int32 = 9000
	AVOID_TARGET_180_CENTI_DEG int32 = 18000
)

// avoidScanAngles 为四个扫描扇区对应的声呐舵机角：左90° / 左前45° / 右前45° / 右90°（正前=90°）。
var avoidScanAngles = [4]int16{180, 135, 45, 0}

// AvoidInput 是单拍避障快照；Config 与 Heading 以只读指针传入，零栈拷贝。
type AvoidInput struct {
	NowMs          uint32
	DistMM         int32
	DistValid      bool
	IRLeft         bool
	IRRight        bool
	YawCentiDeg    int32
	IMUOK          bool
	Armed          bool
	CruiseThrottle int16
	Steer          SteerStrategy
	Caps           Caps
	Config         *AvoidConfig
	Heading        *HeadingHoldConfig
}

// AvoidOutput 是单拍避障输出。
type AvoidOutput struct {
	Throttle   int16
	Turn       int16
	Left       int16
	Right      int16
	Steering   int16
	SonarAngle int16
	Avoiding   bool
	Brake      bool
}

// ResetAvoid 将避障 FSM 复位回 Idle 并清空扫描/转向/航向运行态（绝不触碰 State.Heading 热调配置）。
func ResetAvoid(st *AvoidState) {
	*st = AvoidState{PrevScanAngle: SONAR_CENTER_DEG}
}

// CalcSonarMuteMs 根据舵机跨角绝对值估算静音屏蔽窗（ms），与 runtime.SonarServo 同源公式。
func CalcSonarMuteMs(diffDeg int16, baseMs, msPerDeg, maxMs uint32) uint32 {
	if diffDeg < 0 {
		diffDeg = -diffDeg
	}
	ms := baseMs + uint32(diffDeg)*msPerDeg
	if maxMs > 0 && ms > maxMs {
		return maxMs
	}
	return ms
}

// avoidScanSettleWaitMs 计算扫描稳定等待时间：取 ScanSettleMs 与 (muteMs + 3×SonarPeriodMs) 的较大值，
// 确保静音窗结束后有足够时间采满 3 点中值滤波样本。
func avoidScanSettleWaitMs(cfg *AvoidConfig, fromDeg, toDeg int16) uint32 {
	wait := cfg.ScanSettleMs
	if cfg.SonarPeriodMs > 0 {
		mute := CalcSonarMuteMs(toDeg-fromDeg, cfg.SonarMuteBaseMs, cfg.SonarMuteMsPerDeg, cfg.SonarMuteMaxMs)
		req := mute + 3*cfg.SonarPeriodMs
		if req > wait {
			wait = req
		}
	}
	return wait
}

// UpdateAvoid 推进非阻塞避障状态机一个 10ms 拍（纯函数、零分配）。
func UpdateAvoid(st *AvoidState, in AvoidInput) AvoidOutput {
	var zeroCfg AvoidConfig
	cfg := in.Config
	if cfg == nil {
		cfg = &zeroCfg
	}
	heading := in.Heading
	if heading == nil {
		heading = &cfg.Heading
	}

	if !in.Armed {
		ResetAvoid(st)
		return AvoidOutput{SonarAngle: SONAR_CENTER_DEG}
	}

	out := AvoidOutput{SonarAngle: SONAR_CENTER_DEG}

	// 单次避障整体硬超时兜底（10s），超时后进入 Cooldown 防止障碍在眼前时无限重入。
	if st.Phase != AVOID_IDLE && st.Phase != AVOID_COOLDOWN && st.HasAvoidStart &&
		in.NowMs-st.AvoidStartMs >= AVOID_MAX_TOTAL_MS {
		st.Phase = AVOID_COOLDOWN
		st.PhaseStartMs = in.NowMs
		st.CooldownStartMs = in.NowMs
		st.HasAvoidStart = false
		st.CruiseHeading.Reset()
		st.TurnLoop.Reset()
		out.Avoiding = true
		out.Brake = true
		return out
	}

	switch st.Phase {
	case AVOID_IDLE:
		if in.CruiseThrottle > 0 && obstacleDetected(in.IRLeft, in.IRRight, in.DistValid, in.DistMM, cfg.ObstacleDistThresholdMM) {
			st.Phase = AVOID_STOPPING
			st.AvoidStartMs = in.NowMs
			st.HasAvoidStart = true
			st.PhaseStartMs = in.NowMs
			st.AngleIndex = 0
			st.PrevScanAngle = SONAR_CENTER_DEG
			st.Dists = [4]int32{}
			st.CruiseHeading.Reset()
			st.TurnLoop.Reset()
			out.Avoiding = true
			out.Brake = true
			break
		}
		cruise := Clamp100(int32(in.CruiseThrottle))
		turn := UpdateHeadingHold(&st.CruiseHeading, in.NowMs, in.YawCentiDeg, in.IMUOK, cfg.YawSign, heading, cruise)
		out.Throttle = cruise
		out.Turn = turn
		if turn == 0 {
			out.Left = cruise
			out.Right = cruise
		} else {
			out.Left, out.Right, out.Steering = mixSteer(in.Steer, in.Caps, cruise, turn)
		}

	case AVOID_STOPPING:
		out.Avoiding = true
		out.Brake = true
		if in.NowMs-st.PhaseStartMs >= AVOID_STOPPING_MS {
			st.Phase = AVOID_SCAN_SET
			st.AngleIndex = 0
			st.PrevScanAngle = SONAR_CENTER_DEG
			st.PhaseStartMs = in.NowMs
			out.SonarAngle = avoidScanAngles[0]
			out.Brake = false
		}

	case AVOID_SCAN_SET:
		out.Avoiding = true
		idx := clampScanIndex(st.AngleIndex)
		targetDeg := avoidScanAngles[idx]
		out.SonarAngle = targetDeg
		st.SettleWaitMs = avoidScanSettleWaitMs(cfg, st.PrevScanAngle, targetDeg)
		st.PrevScanAngle = targetDeg
		st.Phase = AVOID_SCAN_SETTLE
		st.PhaseStartMs = in.NowMs

	case AVOID_SCAN_SETTLE:
		out.Avoiding = true
		idx := clampScanIndex(st.AngleIndex)
		st.AngleIndex = idx
		out.SonarAngle = avoidScanAngles[idx]
		elapsed := in.NowMs - st.PhaseStartMs
		if elapsed < st.SettleWaitMs {
			break
		}
		if !in.DistValid && elapsed < st.SettleWaitMs+avoidEchoGrace(cfg) {
			break
		}
		st.Dists[idx] = avoidSample(in)
		st.Phase = AVOID_SCAN_SAMPLE
		st.PhaseStartMs = in.NowMs

	case AVOID_SCAN_SAMPLE:
		out.Avoiding = true
		st.AngleIndex = clampScanIndex(st.AngleIndex) + 1
		st.PhaseStartMs = in.NowMs
		if st.AngleIndex < len(avoidScanAngles) {
			st.Phase = AVOID_SCAN_SET
			out.SonarAngle = avoidScanAngles[st.AngleIndex]
		} else {
			st.Phase = AVOID_CHOOSE
			out.SonarAngle = SONAR_CENTER_DEG
		}

	case AVOID_CHOOSE:
		out.Avoiding = true
		out.SonarAngle = SONAR_CENTER_DEG
		avoidChoose(st, in, cfg)

	case AVOID_TURN:
		out.Avoiding = true
		out.SonarAngle = SONAR_CENTER_DEG
		turnCmd, brake, res := st.TurnLoop.Step(in.NowMs, in.YawCentiDeg, in.IMUOK, cfg.YawSign)
		if res != TURN_LOOP_RUNNING {
			st.Phase = AVOID_COOLDOWN
			st.PhaseStartMs = in.NowMs
			st.CooldownStartMs = in.NowMs
			out.Brake = true
			break
		}
		if brake {
			out.Brake = true
			break
		}
		out.Throttle = 0
		out.Turn = turnCmd
		out.Steering = 0
		out.Left, out.Right = ArcadeMix(0, turnCmd)

	case AVOID_COOLDOWN:
		out.SonarAngle = SONAR_CENTER_DEG
		if in.NowMs-st.CooldownStartMs >= cfg.CooldownMs {
			ResetAvoid(st)
			break
		}
		out.Avoiding = true
		if in.NowMs-st.CooldownStartMs < AVOID_TURN_BRAKE_MS {
			out.Brake = true
		}

	default:
		ResetAvoid(st)
	}

	return out
}

func clampScanIndex(idx int) int {
	if idx < 0 || idx >= len(avoidScanAngles) {
		return 0
	}
	return idx
}

func avoidEchoGrace(cfg *AvoidConfig) uint32 {
	if cfg.SonarValidWindowMs > AVOID_MIN_ECHO_WAIT_MS {
		return cfg.SonarValidWindowMs
	}
	return AVOID_MIN_ECHO_WAIT_MS
}

func avoidSample(in AvoidInput) int32 {
	if !in.DistValid || in.DistMM < 0 {
		return AVOID_INVALID_DISTANCE_MM
	}
	return in.DistMM
}

func avoidChoose(st *AvoidState, in AvoidInput, cfg *AvoidConfig) {
	dists := &st.Dists
	if in.IRLeft {
		dists[0] = 0
		dists[1] = 0
	}
	if in.IRRight {
		dists[2] = 0
		dists[3] = 0
	}

	best := 0
	for i := 1; i < len(dists); i++ {
		if dists[i] > dists[best] {
			best = i
		}
	}

	var (
		turnLeft  bool
		targetDeg int32
		timeoutMs uint32
	)
	if dists[best] < cfg.ObstacleDistThresholdMM {
		turnLeft = !(in.IRLeft && !in.IRRight)
		targetDeg = AVOID_TARGET_180_CENTI_DEG
		timeoutMs = cfg.Turn180TimeoutMs
	} else {
		switch best {
		case 0:
			if dists[1] >= cfg.ObstacleDistThresholdMM && dists[1] >= dists[0]-cfg.Prefer45HysteresisMM {
				best = 1
			}
		case 3:
			if dists[2] >= cfg.ObstacleDistThresholdMM && dists[2] >= dists[3]-cfg.Prefer45HysteresisMM {
				best = 2
			}
		}
		turnLeft = best <= 1
		switch best {
		case 1, 2:
			targetDeg = AVOID_TARGET_45_CENTI_DEG
			timeoutMs = cfg.Turn45TimeoutMs
		default:
			targetDeg = AVOID_TARGET_90_CENTI_DEG
			timeoutMs = cfg.Turn90TimeoutMs
		}
	}

	// 统一 CCW 正方向约定：左转 = +targetDeg，右转 = -targetDeg。
	signedDelta := targetDeg
	if !turnLeft {
		signedDelta = -targetDeg
	}
	st.TurnLoop.Start(
		in.NowMs,
		in.YawCentiDeg,
		signedDelta,
		cfg.TankTurnSpeedPct,
		cfg.TurnToleranceCentiDeg,
		timeoutMs,
		false, // Avoid 允许无 IMU 走时间兜底
		false, // Avoid 结束后立即进入 Cooldown 施加 120ms 短路制动
	)
	st.PhaseStartMs = in.NowMs
	st.Phase = AVOID_TURN
}
