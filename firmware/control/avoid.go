// 本文件实现非阻塞自动避障 FSM：
// Idle → Stopping(100ms) → 四个扇区 [180°,135°,45°,0°] 依次
// ScanSet → ScanSettle(ScanSettleMs，默认 250ms) → ScanSample
// → Choose → Turn → Cooldown(AvoidCooldownMs，默认 300ms) → Idle。
// 声呐中位为 90°；无效回波按 0mm（阻塞）记录，绝不把缺失读数当成通畅。
// IR 会否决整侧扇区；45° 扇区带滞回优先；全部阻塞时转 180°；
// 转向由 yaw 到达判据或时间兜底结束；disarm 立即复位回 Idle。
package control

const (
	// AVOID_STOPPING_MS 是扫描前的刹车时间，先让车身停稳，避免声呐首读被
	// 自身运动污染。
	AVOID_STOPPING_MS int64 = 100
	// AVOID_TURN_BRAKE_MS 是转向到达目标进入 Cooldown 后的短路刹车时长（ms），
	// 用于迅速吸收旋转惯性过冲，提高 45°/90°/180° 转向一致性；超时后自动释回滑行。
	AVOID_TURN_BRAKE_MS int64 = 120
	// AVOID_INVALID_DISTANCE_MM 是无效回波的占位：记为 0（完全阻塞），
	// 选择方向时不会把“没测到”当成最通畅扇区。旧实现用 999mm，
	// 会在全无效扫描时朝未知方向转向。
	AVOID_INVALID_DISTANCE_MM int32 = 0
	// AVOID_MIN_ECHO_WAIT_MS 是舵机到位后再等一帧超声的下限（板上 50ms 触发）。
	AVOID_MIN_ECHO_WAIT_MS int64 = 50
	// AVOID_MAX_TOTAL_MS 是单次避障全流程硬超时（10s），超时强制复位回 Idle。
	AVOID_MAX_TOTAL_MS int64 = 10_000

	// 转向目标角，单位 0.01°。
	AVOID_TARGET_45_CENTI_DEG  int32 = 4500
	AVOID_TARGET_90_CENTI_DEG  int32 = 9000
	AVOID_TARGET_180_CENTI_DEG int32 = 18000
)

// avoidScanAngles 是扫描顺序下的声呐舵机角度 180°/135°/45°/0°，对应车体
// 左侧 90°、左前 45°、右前 45°、右侧 90°；舵机正前方为 90°。
var avoidScanAngles = [4]int16{180, 135, 45, 0}

// AvoidInput 是一个避障 tick 的完整、硬件无关快照。DistValid 表示 DistMM
// 是否足够新（SonarValidWindowMs 由调用方判定）；FSM 把所有无效采样按
// 0mm（阻塞）处理。
type AvoidInput struct {
	NowMs          int64
	DistMM         int32
	DistValid      bool
	IRLeft         bool // 左前 IR 见障碍
	IRRight        bool // 右前 IR 见障碍
	YawCentiDeg    int32
	IMUOK          bool
	Armed          bool
	CruiseThrottle int16 // Idle 巡航油门（来自操作员速度档）
	Config         Config
}

// AvoidOutput 是一个避障 tick 的执行器命令。Avoiding 仅在 FSM 为 Idle 且
// 把控制权交还 AutoAvoid 巡航时为 false；Left/Right 是最终轮速。
type AvoidOutput struct {
	Throttle   int16
	Turn       int16
	Left       int16
	Right      int16
	Steering   int16
	SonarAngle int16
	Avoiding   bool
	Brake      bool // true 表示本拍建议短路刹车（如 AVOID_STOPPING 100ms 停稳期）
}

// ResetAvoid 把避障 FSM 复位回 Idle 并清空所有扫描/转向记忆。
func ResetAvoid(st *AvoidState) {
	*st = AvoidState{}
}

// UpdateAvoid 推进非阻塞避障 FSM 一个 tick。
//
// 相位顺序：Idle → Stopping(100ms) → 每个扫描角 ScanSet → ScanSettle
// (ScanSettleMs) → ScanSample → Choose → Turn → Cooldown(AvoidCooldownMs)
// → Idle。Idle 时按 CruiseThrottle 巡航；其他相位由 FSM 独占轮子。
//
// 函数是纯的：时间只来自 in.NowMs。disarm 会立刻复位 FSM 并返回零运动，
// 即使正在坦克转向中也不例外。
func UpdateAvoid(st *AvoidState, in AvoidInput) AvoidOutput {
	cfg := in.Config

	// 没有武装的操作员时绝不继续转向。ApplySafety 是最终门控，但这里必须
	// 主动停止，确保重新武装时从 Idle 干净起步。
	if !in.Armed {
		ResetAvoid(st)
		return AvoidOutput{SonarAngle: SONAR_CENTER_DEG}
	}

	out := AvoidOutput{SonarAngle: SONAR_CENTER_DEG}

	// 单次避障整体硬超时兜底（OI-11）：防止任意异常导致 FSM 长期滞留非 Idle。
	// 超时后进入 Cooldown（而非直接回 Idle），避免障碍仍在眼前时下一拍立刻死循环重入。
	if st.Phase != AVOID_IDLE && st.Phase != AVOID_COOLDOWN && st.HasAvoidStart && in.NowMs-st.AvoidStartMs >= AVOID_MAX_TOTAL_MS {
		st.Phase = AVOID_COOLDOWN
		st.PhaseStartMs = in.NowMs
		st.CooldownStartMs = in.NowMs
		st.HasAvoidStart = false
		st.CruiseYawSet = false
		st.CruiseIntegral = 0
		out.Avoiding = true
		out.Brake = true
		return out
	}

	switch st.Phase {
	case AVOID_IDLE:
		// 仅在有正向巡航速度时触发自动避障；Level==0 静止武装时不会原地猛转。
		if in.CruiseThrottle > 0 && avoidTriggered(in, cfg) {
			st.Phase = AVOID_STOPPING
			st.AvoidStartMs = in.NowMs
			st.HasAvoidStart = true
			st.PhaseStartMs = in.NowMs
			st.AngleIndex = 0
			st.Dists = [4]int32{}
			st.CruiseYawSet = false
			st.CruiseIntegral = 0
			out.Avoiding = true
			out.Brake = true
			break
		}
		// 无障碍：定速直行；启用 HeadingHoldKp 且 IMU 健康时，闭环锁定当前航向修正跑偏。
		cruise := Clamp100(int32(in.CruiseThrottle))
		turn := avoidCruiseHeadingTurn(st, in, cfg, cruise)
		out.Throttle = cruise
		out.Turn = turn
		out.Steering = turn
		if turn == 0 {
			out.Left = cruise
			out.Right = cruise
		} else {
			out.Left, out.Right = mixWheels(cfg.Chassis, cruise, turn)
		}

	case AVOID_STOPPING:
		out.Avoiding = true
		out.Brake = true
		if in.NowMs-st.PhaseStartMs >= AVOID_STOPPING_MS {
			st.Phase = AVOID_SCAN_SET
			st.AngleIndex = 0
			st.PhaseStartMs = in.NowMs
			out.SonarAngle = avoidScanAngles[0]
			out.Brake = false
		}

	case AVOID_SCAN_SET:
		// 进入本相位时已经下发角度，这里只启动稳定计时，保证舵机获得
		// 完整的 ScanSettleMs。
		out.Avoiding = true
		out.SonarAngle = avoidScanAngle(st.AngleIndex)
		st.Phase = AVOID_SCAN_SETTLE
		st.PhaseStartMs = in.NowMs

	case AVOID_SCAN_SETTLE:
		out.Avoiding = true
		idx := avoidScanIndex(st)
		out.SonarAngle = avoidScanAngles[idx]
		elapsed := in.NowMs - st.PhaseStartMs
		if elapsed < cfg.ScanSettleMs {
			break
		}
		// 舵机到位后还要等至少一帧超声；否则 TryRead 的可能是上一角度的回波。
		if !in.DistValid && elapsed < cfg.ScanSettleMs+avoidEchoGrace(cfg) {
			break
		}
		st.Dists[idx] = avoidSample(in)
		st.Phase = AVOID_SCAN_SAMPLE
		st.PhaseStartMs = in.NowMs

	case AVOID_SCAN_SAMPLE:
		out.Avoiding = true
		st.AngleIndex = avoidScanIndexValue(st.AngleIndex) + 1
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
		if avoidTurnDone(st, in, cfg) {
			// 结束转向的这一 tick 立刻施加短路刹车，并在 Cooldown 前 AVOID_TURN_BRAKE_MS 保持制动，
			// 压低旋转惯性过冲；随后余下 Cooldown 释回滑行并让声呐稳定。
			st.Phase = AVOID_COOLDOWN
			st.PhaseStartMs = in.NowMs
			st.CooldownStartMs = in.NowMs
			out.Brake = true
			break
		}
		avoidDriveTurn(st, &out, cfg)

	case AVOID_COOLDOWN:
		out.SonarAngle = SONAR_CENTER_DEG
		if in.NowMs-st.CooldownStartMs >= cfg.AvoidCooldownMs {
			ResetAvoid(st)
			break
		}
		out.Avoiding = true
		if in.NowMs-st.CooldownStartMs < AVOID_TURN_BRAKE_MS {
			out.Brake = true
		}

	default:
		// 相位被破坏时绝不能继续驱动轮子。
		ResetAvoid(st)
	}

	return out
}

// avoidTriggered 判断 Auto 是否应启动避障：声呐有效且距离小于阈值，或任一
// 前向 IR 见障碍。距离等于阈值仍视为可通行。
func avoidTriggered(in AvoidInput, cfg Config) bool {
	if in.IRLeft || in.IRRight {
		return true
	}
	return in.DistValid && in.DistMM >= 0 && in.DistMM < cfg.ObstacleDistThresholdMM
}

// avoidScanAngle 返回扫描索引对应的舵机角度；损坏的索引防御性夹回首个扇区。
func avoidScanAngle(idx int) int16 {
	return avoidScanAngles[avoidScanIndexValue(idx)]
}

// avoidScanIndex 就地夹紧 st.AngleIndex，保证损坏状态不会越界访问四个扇区。
func avoidScanIndex(st *AvoidState) int {
	st.AngleIndex = avoidScanIndexValue(st.AngleIndex)
	return st.AngleIndex
}

// avoidScanIndexValue 把任意索引夹到 [0,len(avoidScanAngles))。
func avoidScanIndexValue(idx int) int {
	if idx < 0 || idx >= len(avoidScanAngles) {
		return 0
	}
	return idx
}

// avoidEchoGrace 是到位后再等回波的时间。优先用配置的有效窗，至少 50ms。
func avoidEchoGrace(cfg Config) int64 {
	if cfg.SonarValidWindowMs > AVOID_MIN_ECHO_WAIT_MS {
		return cfg.SonarValidWindowMs
	}
	return AVOID_MIN_ECHO_WAIT_MS
}

// avoidSample 把一次声呐读数转成存入扫描表的距离；无效/负值记 0（阻塞）。
func avoidSample(in AvoidInput) int32 {
	if !in.DistValid || in.DistMM < 0 {
		return AVOID_INVALID_DISTANCE_MM
	}
	return in.DistMM
}

// AVOID_CHOOSE 把 IR 结果融合进扫描结果，选出最通畅的方向，并启动转向相位。
func avoidChoose(st *AvoidState, in AvoidInput, cfg Config) {
	dists := &st.Dists
	// IR 触发会否决整侧扇区：声呐锥形波束可能漏掉低矮或细窄障碍，而 IR
	// 看到了。融合后的 0 会保留在状态里，便于遥测解释为何否决该侧。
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

	st.StartYaw = in.YawCentiDeg
	st.PhaseStartMs = in.NowMs
	st.Phase = AVOID_TURN

	// 四个扇区全部阻塞：转 180°。默认向左；若仅左侧 IR 触发则改为向右（远离障碍侧）。
	if dists[best] < cfg.ObstacleDistThresholdMM {
		st.TurnLeft = !(in.IRLeft && !in.IRRight)
		st.TargetCentiDeg = AVOID_TARGET_180_CENTI_DEG
		st.TurnTimeoutMs = cfg.Turn180TimeoutMs
		return
	}

	// 当 45° 扇区与最佳 90° 扇区差距在滞回范围内时优先 45°：短转欠调小、
	// 回正更快。
	switch best {
	case 0:
		if dists[1] >= cfg.ObstacleDistThresholdMM && dists[1] >= dists[0]-cfg.AvoidPrefer45HysteresisMM {
			best = 1
		}
	case 3:
		if dists[2] >= cfg.ObstacleDistThresholdMM && dists[2] >= dists[3]-cfg.AvoidPrefer45HysteresisMM {
			best = 2
		}
	}

	st.TurnLeft = best <= 1
	switch best {
	case 1, 2:
		st.TargetCentiDeg = AVOID_TARGET_45_CENTI_DEG
		st.TurnTimeoutMs = cfg.Turn45TimeoutMs
	default:
		st.TargetCentiDeg = AVOID_TARGET_90_CENTI_DEG
		st.TurnTimeoutMs = cfg.Turn90TimeoutMs
	}
}

// avoidTurnDone 判断转向是否到达 yaw 目标（IMU 健康时）或时间兜底。
// 时间兜底在 IMUOK=false 时也必须生效，否则缺失 MPU 会一直旋转。
// YawSign=0 等于关闭 yaw 判据，只依赖超时。
// yaw 是驱动累计角（不是 ±180° 归一化角）：跨越 180°/360° 不清零，delta
// 直接相减仍然连续；只有在累计角达到 int32 饱和极限时才可能失真，时间兜底
// 仍会结束转向。这里刻意不做最短角差归一化，否则 180° 目标会被折叠。
func avoidTurnDone(st *AvoidState, in AvoidInput, cfg Config) bool {
	if in.IMUOK && cfg.YawSign != 0 {
		// 统一到“左转 delta 为负、右转 delta 为正”的约定，防御性归一化为 ±1。
		sign := int32(1)
		if cfg.YawSign < 0 {
			sign = -1
		}
		delta := (in.YawCentiDeg - st.StartYaw) * sign
		tolerance := cfg.TurnToleranceCentiDeg
		if tolerance < 0 {
			tolerance = 0
		}
		reach := st.TargetCentiDeg - tolerance
		if reach < 0 {
			reach = 0
		}
		if st.TurnLeft {
			if delta <= -reach {
				return true
			}
		} else if delta >= reach {
			return true
		}
	}
	return in.NowMs-st.PhaseStartMs >= st.TurnTimeoutMs
}

// avoidDriveTurn 填充当前转向的轮速/舵机命令。坦克模式原地反向旋转、舵机
// 保持中位；弧线模式打前轮并按阿克曼混控前进。
func avoidDriveTurn(st *AvoidState, out *AvoidOutput, cfg Config) {
	if cfg.AvoidTurnMode == AVOID_TURN_ARC {
		turn := int16(100)
		if st.TurnLeft {
			turn = -100
		}
		out.Throttle = Clamp100(int32(cfg.ArcTurnThrottlePct))
		out.Turn = turn
		out.Steering = turn
		out.Left, out.Right = mixWheels(cfg.Chassis, cfg.ArcTurnThrottlePct, turn)
		return
	}

	// 坦克转向（默认）：前轮保持中位，左右轮反向等速。
	out.Throttle = 0
	out.Turn = 0
	out.Steering = 0
	out.Left, out.Right = TankMix(cfg.TankTurnSpeedPct, st.TurnLeft)
}

// avoidCruiseHeadingTurn 在 Auto Idle 巡航阶段利用 IMU 偏航角实现 PI 航向保持：
//   - 首次以正油门巡航（含避障 Cooldown 结束复位后）锁定当前 Yaw 为目标航向；
//   - 符号约定与 avoidTurnDone 一致：右偏 delta>0 → err<0 → 负 turn 向左纠偏；
//   - 积分项带抗饱和限幅，可自动吸收 TT 无编码器左右电机的固有转速差；
//   - 纠偏幅值同时受 HeadingHoldMaxTurn 与当前 cruise 限制，保证内侧轮只减速不反转。
func avoidCruiseHeadingTurn(st *AvoidState, in AvoidInput, cfg Config, cruise int16) int16 {
	if cruise <= 0 || !in.IMUOK || cfg.YawSign == 0 || cfg.HeadingHoldKp <= 0 {
		st.CruiseYawSet = false
		st.CruiseIntegral = 0
		st.HasCruiseLastMs = false
		st.CruiseYawRate = 0
		return 0
	}
	if !st.CruiseYawSet {
		st.CruiseYaw = in.YawCentiDeg
		st.CruiseYawSet = true
		st.CruiseIntegral = 0
		st.CruiseLastMs = in.NowMs
		st.HasCruiseLastMs = true
		st.CruiseLastYaw = in.YawCentiDeg
		st.CruiseLastYawMs = in.NowMs
		st.CruiseYawRate = 0
		return 0
	}

	dtMs := int64(10)
	if st.HasCruiseLastMs {
		if d := in.NowMs - st.CruiseLastMs; d > 0 {
			if d > 100 {
				dtMs = 100
			} else {
				dtMs = d
			}
		}
	}
	st.CruiseLastMs = in.NowMs
	st.HasCruiseLastMs = true

	// err > 0 表示车向左偏，需要正 turn 向右纠偏；err < 0 表示车向右偏，需要负 turn 向左纠偏。
	sign := int32(1)
	if cfg.YawSign < 0 {
		sign = -1
	}

	// 基于实测 Yaw 变化率估算有符号偏航角速度（0.01°/s，右转为正），经一阶低通（tau=40ms）平滑：
	// 仅在 Yaw 变化或间隔 >=20ms 时更新，兼容 20ms MPU 采样与偶发 OLED DMA 保持拍，避免 0/2ω 锯齿。
	if yawDtMs := in.NowMs - st.CruiseLastYawMs; yawDtMs > 0 && (in.YawCentiDeg != st.CruiseLastYaw || yawDtMs >= 20) {
		if yawDtMs <= 200 {
			const maxRate int32 = 50000 // 限幅 ±500°/s
			dyaw := (in.YawCentiDeg - st.CruiseLastYaw) * sign
			var rawRate int32
			switch {
			case dyaw > 20000:
				rawRate = maxRate
			case dyaw < -20000:
				rawRate = -maxRate
			default:
				// dyaw ∈ [-20000, 20000]，×1000 ≤ 2e7 严格落入 int32，使用硬件 SDIV 避免 64 位软除法。
				rawRate = (dyaw * 1000) / int32(yawDtMs)
				if rawRate > maxRate {
					rawRate = maxRate
				} else if rawRate < -maxRate {
					rawRate = -maxRate
				}
			}
			const tauMs int32 = 40
			dt32 := int32(yawDtMs)
			st.CruiseYawRate = (st.CruiseYawRate*tauMs + rawRate*dt32) / (tauMs + dt32)
		} else {
			st.CruiseYawRate = 0
		}
		st.CruiseLastYaw = in.YawCentiDeg
		st.CruiseLastYawMs = in.NowMs
	}

	err := (st.CruiseYaw - in.YawCentiDeg) * sign
	db := cfg.HeadingHoldDeadbandCentiDeg
	if db < 0 {
		db = 0
	}
	if err >= -db && err <= db {
		err = 0
	}

	maxTurn := cfg.HeadingHoldMaxTurn
	if maxTurn <= 0 {
		maxTurn = 25
	}
	if maxTurn > cruise {
		maxTurn = cruise
	}

	// 统一在毫转向（×1000）精度下累加 P / I / D，避免三项各自整除截断丢失最多 ~3 个单位纠偏量。
	// 中间乘积按 int32 安全范围裁剪（最大有效输出 ±maxTurn*1000 ≤ ±100000），全程使用硬件 int32 SDIV。
	const clampMilli int32 = 200_000
	pProd := int64(err) * int64(cfg.HeadingHoldKp)
	var pMilli int32
	switch {
	case pProd >= int64(clampMilli)*10:
		pMilli = clampMilli
	case pProd <= -int64(clampMilli)*10:
		pMilli = -clampMilli
	default:
		pMilli = int32(pProd) / 10
	}

	// 微分阻尼（Derivative on Measurement）：车头向右甩（yawRate>0）时输出负向阻尼提前刹停摆头，
	// 即使刚进入角度死区也持续压制残余角速度，避免冲出死区另一侧形成左右甩尾。
	var dMilli int32
	if cfg.HeadingHoldKd > 0 {
		dProd := int64(st.CruiseYawRate) * int64(cfg.HeadingHoldKd)
		switch {
		case dProd >= int64(clampMilli)*100:
			dMilli = -clampMilli
		case dProd <= -int64(clampMilli)*100:
			dMilli = clampMilli
		default:
			dMilli = -(int32(dProd) / 100)
		}
	}

	var iMilli int32
	if cfg.HeadingHoldKi > 0 {
		iLimit := int32(maxTurn) / 2
		if iLimit < 1 && maxTurn > 0 {
			iLimit = 1
		}
		maxInt := (iLimit * 1_000_000) / cfg.HeadingHoldKi
		curIMilli := (int32(st.CruiseIntegral) * cfg.HeadingHoldKi) / 1000
		preTotalMilli := pMilli + curIMilli + dMilli
		maxTurnMilli := int32(maxTurn) * 1000
		// 条件抗饱和：输出已顶到 ±maxTurn 且误差继续推向饱和侧时冻结积分，避免超调反推。
		if err != 0 && !(preTotalMilli >= maxTurnMilli && err > 0) && !(preTotalMilli <= -maxTurnMilli && err < 0) {
			incProd := int64(err) * dtMs
			var inc int32
			switch {
			case incProd >= int64(maxInt)*10:
				inc = maxInt
			case incProd <= -int64(maxInt)*10:
				inc = -maxInt
			default:
				inc = int32(incProd) / 10
			}
			nextInt := st.CruiseIntegral + int64(inc)
			if nextInt > int64(maxInt) {
				nextInt = int64(maxInt)
			} else if nextInt < -int64(maxInt) {
				nextInt = -int64(maxInt)
			}
			st.CruiseIntegral = nextInt
		}
		// st.CruiseIntegral ∈ [-maxInt, maxInt]，乘以 HeadingHoldKi 严格 ≤ iLimit*1e6 ≤ 5e7，落入 int32。
		iMilli = (int32(st.CruiseIntegral) * cfg.HeadingHoldKi) / 1000
	}

	totalMilli := pMilli + iMilli + dMilli
	maxTurnMilli := int32(maxTurn) * 1000
	if totalMilli > maxTurnMilli {
		totalMilli = maxTurnMilli
	} else if totalMilli < -maxTurnMilli {
		totalMilli = -maxTurnMilli
	}
	var total int32
	if totalMilli >= 0 {
		total = (totalMilli + 500) / 1000
	} else {
		total = (totalMilli - 500) / 1000
	}
	return int16(total)
}
