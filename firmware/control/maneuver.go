// 100Hz 本地闭环机动原语：定角原地旋转（TurnAngle）与定距直行（DriveDistance）。
//
// 核心设计：
//   - TurnAngle 在 STM32 100Hz 主循环内以梯形/PD 减速逼近目标角至 ±1.5°，
//     进入容差带立即施加短路制动 Brake() 并稳态确认 100ms，规避无线链路滞后与断连过冲；
//   - 在 AkeMan（STEER_ACKERMANN）上启动 TurnAngle 时自动回正前轮并临时切换差速原地旋转，
//     退出（完成/超时/中止/抢占/急停/切换模式）时无条件恢复原转向策略；
//   - DriveDistance 利用编码器累计里程 + heading.go 航向保持 PID + 前向 IR/声呐安全门控实现定距闭环；
//   - TurnLoopState 同时被 avoid.go 的 AVOID_TURN 复用，全车共享同一套高精度闭环转向引擎。
//
// 统一正负号约定（CCW 为正）：
//   - delta_cdeg > 0：逆时针左转（CCW），要求底盘 turn < 0（left < 0, right > 0），归一化 Yaw 递增；
//   - delta_cdeg < 0：顺时针右转（CW），要求底盘 turn > 0（left > 0, right < 0），归一化 Yaw 递减；
//   - YawSign（+1/-1）用于将输入 YawCentiDeg 对齐到 CCW 正方向（0 表示关闭 IMU 仅走超时兜底）。
package control

const (
	// TurnAngle 默认闭环参数
	TURN_DEFAULT_TOL_CDEG   int32  = 150  // ±1.50° 到达容差
	TURN_SETTLE_MS          uint32 = 100  // 进入容差带后短路制动稳态确认时长（ms）
	TURN_MIN_SPEED_PCT      int16  = 18   // 克服静摩擦的最低有效转向轮速（%）
	TURN_DECEL_BAND_CDEG    int32  = 3000 // 30° 线性/梯形减速带
	TURN_RATE_KD            int32  = 10   // 角速度阻尼系数：dTurn = yawRate_cdeg_s * Kd / 10000
	TURN_SETTLE_MAX_RATE    int32  = 2500 // 25°/s 以内允许稳态计时
	TURN_MIN_TIMEOUT_MS     uint32 = 200
	TURN_MAX_TIMEOUT_MS     uint32 = 15_000
	DRIVE_SETTLE_MS         uint32 = 100 // 定距到达后短路制动稳态确认时长（ms）
	DRIVE_MIN_SPEED_PCT     int16  = 16  // 定距减速末端最低有效油门（%）
	DRIVE_DEFAULT_TOL_PULSE int32  = 15  // 最小到达容差脉冲数
)

// TurnLoopResult 是单拍闭环转向推进的结果。
type TurnLoopResult uint8

const (
	TURN_LOOP_RUNNING TurnLoopResult = iota
	TURN_LOOP_DONE
	TURN_LOOP_ABORTED
)

// TurnLoopState 是可复用的 100Hz 闭环定角旋转引擎（Offboard TurnAngle 与 Avoid AVOID_TURN 共用）。
type TurnLoopState struct {
	Active         bool
	StartMs        uint32
	TimeoutMs      uint32
	StartYaw       int32 // 起始偏航角（原始输入 0.01°）
	TargetDelta    int32 // 目标相对转角（0.01°，CCW 左转为正，CW 右转为负）
	MaxSpeedPct    int16 // 最大旋转速度（%）
	ToleranceCdeg  int32 // 到达容差（0.01°）
	RequireIMU     bool  // true=IMU 丢失立即中止（Offboard）；false=允许无 IMU 走超时兜底（Avoid）
	SettleRequired bool  // true=容差内 Brake 保持 100ms 稳态确认
	Settling       bool
	SettleSinceMs  uint32
	LastYaw        int32
	LastYawMs      uint32
	YawRateCCW     int32 // 滤波后 CCW 有符号角速度（0.01°/s）
}

// Start 初始化一次闭环转向任务。
func (t *TurnLoopState) Start(
	nowMs uint32,
	startYaw int32,
	deltaCentiDeg int32,
	maxSpeedPct int16,
	toleranceCdeg int32,
	timeoutMs uint32,
	requireIMU bool,
	settleRequired bool,
) {
	if maxSpeedPct < 1 {
		maxSpeedPct = TURN_MIN_SPEED_PCT
	} else if maxSpeedPct > 100 {
		maxSpeedPct = 100
	}
	if toleranceCdeg <= 0 {
		toleranceCdeg = TURN_DEFAULT_TOL_CDEG
	}
	if timeoutMs < TURN_MIN_TIMEOUT_MS {
		timeoutMs = TURN_MIN_TIMEOUT_MS
	} else if timeoutMs > TURN_MAX_TIMEOUT_MS {
		timeoutMs = TURN_MAX_TIMEOUT_MS
	}
	*t = TurnLoopState{
		Active:         true,
		StartMs:        nowMs,
		TimeoutMs:      timeoutMs,
		StartYaw:       startYaw,
		TargetDelta:    deltaCentiDeg,
		MaxSpeedPct:    maxSpeedPct,
		ToleranceCdeg:  toleranceCdeg,
		RequireIMU:     requireIMU,
		SettleRequired: settleRequired,
		LastYaw:        startYaw,
		LastYawMs:      nowMs,
	}
}

// Reset 清空转向引擎状态。
func (t *TurnLoopState) Reset() {
	*t = TurnLoopState{}
}

// Step 推进一拍闭环定角旋转，输出底盘转向指令 turnCmd（右正左负）与是否建议短路制动 brake。
func (t *TurnLoopState) Step(
	nowMs uint32,
	yawCentiDeg int32,
	imuOK bool,
	yawSign int32,
) (turnCmd int16, brake bool, res TurnLoopResult) {
	if !t.Active {
		return 0, false, TURN_LOOP_DONE
	}

	// 零角度目标直接完成。
	if t.TargetDelta == 0 {
		t.Active = false
		return 0, true, TURN_LOOP_DONE
	}

	// 单调安全超时检查。
	if nowMs-t.StartMs >= t.TimeoutMs {
		t.Active = false
		if !t.RequireIMU && (!imuOK || yawSign == 0) {
			// Avoid 无 IMU 时间兜底正常结束。
			return 0, true, TURN_LOOP_DONE
		}
		return 0, true, TURN_LOOP_ABORTED
	}

	// IMU 不可用处理：Offboard 立即安全中止；Avoid 允许按开环定时兜底继续转。
	if !imuOK || yawSign == 0 {
		if t.RequireIMU {
			t.Active = false
			return 0, true, TURN_LOOP_ABORTED
		}
		if t.TargetDelta > 0 {
			return -t.MaxSpeedPct, false, TURN_LOOP_RUNNING
		}
		return t.MaxSpeedPct, false, TURN_LOOP_RUNNING
	}

	sign := normalizeSign(yawSign)

	// 估算 CCW 有符号偏航角速度（0.01°/s，tau=30ms 低通），兼容 20ms MPU 轮询。
	if yawDt := nowMs - t.LastYawMs; yawDt > 0 && (yawCentiDeg != t.LastYaw || yawDt >= 20) {
		if yawDt <= 200 {
			const maxRate int32 = 50_000
			dyaw := clampInt32((yawCentiDeg-t.LastYaw)*sign, -20_000, 20_000)
			rawRate := clampInt32((dyaw*1000)/int32(yawDt), -maxRate, maxRate)
			const tauMs int32 = 30
			dt32 := int32(yawDt)
			t.YawRateCCW = (t.YawRateCCW*tauMs + rawRate*dt32) / (tauMs + dt32)
		} else {
			t.YawRateCCW = 0
		}
		t.LastYaw = yawCentiDeg
		t.LastYawMs = nowMs
	}

	// 归一化相对角（CCW 为正）与剩余误差 rem（>0 需左转 CCW -> turn<0；<0 需右转 CW -> turn>0）。
	curCCW := (yawCentiDeg - t.StartYaw) * sign
	rem := t.TargetDelta - curCCW
	absRem := rem
	if absRem < 0 {
		absRem = -absRem
	}

	// 进入 ±Tolerance 容差带：施加短路制动并稳态确认 100ms。
	if absRem <= t.ToleranceCdeg {
		if !t.SettleRequired {
			t.Active = false
			return 0, true, TURN_LOOP_DONE
		}
		absRate := t.YawRateCCW
		if absRate < 0 {
			absRate = -absRate
		}
		if absRate <= TURN_SETTLE_MAX_RATE {
			if !t.Settling {
				t.Settling = true
				t.SettleSinceMs = nowMs
			} else if nowMs-t.SettleSinceMs >= TURN_SETTLE_MS {
				t.Active = false
				return 0, true, TURN_LOOP_DONE
			}
		} else {
			t.Settling = false
		}
		return 0, true, TURN_LOOP_RUNNING
	}
	t.Settling = false

	// 梯形比例减速：距离目标 >=30° 满速，进入 30° 线性降至 MinSpeed。
	minSpd := TURN_MIN_SPEED_PCT
	if minSpd > t.MaxSpeedPct {
		minSpd = t.MaxSpeedPct
	}
	var mag int32
	if absRem >= TURN_DECEL_BAND_CDEG {
		mag = int32(t.MaxSpeedPct)
	} else {
		mag = int32(minSpd) + int32(t.MaxSpeedPct-minSpd)*absRem/TURN_DECEL_BAND_CDEG
	}

	// 将比例期望转为底盘转向坐标（CCW rem>0 -> 负 turn；CW rem<0 -> 正 turn）。
	var pCmd int32
	if rem > 0 {
		pCmd = -mag
	} else {
		pCmd = mag
	}

	// 角速度阻尼：CCW 旋转（YawRateCCW > 0）时叠加正阻尼提前减速抑制过冲。
	dCmd := clampInt32((t.YawRateCCW*TURN_RATE_KD)/10000, -int32(t.MaxSpeedPct), int32(t.MaxSpeedPct))
	cmd := clampInt32(pCmd+dCmd, -int32(t.MaxSpeedPct), int32(t.MaxSpeedPct))

	// 若车体已近乎停稳但仍在容差外，保证至少输出 minSpd 克服静摩擦，防止死区挂停。
	absRate := t.YawRateCCW
	if absRate < 0 {
		absRate = -absRate
	}
	if absRate < 800 {
		if rem > 0 && cmd > -int32(minSpd) {
			cmd = -int32(minSpd)
		} else if rem < 0 && cmd < int32(minSpd) {
			cmd = int32(minSpd)
		}
	} else {
		// 高速接近目标且阻尼已要求反向刹停时，改施加短路制动而不是强反转冲击。
		if (rem > 0 && cmd >= 0) || (rem < 0 && cmd <= 0) {
			return 0, true, TURN_LOOP_RUNNING
		}
	}

	return Clamp100(cmd), false, TURN_LOOP_RUNNING
}

// ManeuverState 是 Offboard 100Hz 闭环机动原语（TurnAngle / DriveDistance）热状态。
type ManeuverState struct {
	Status ManeuverStatus
	Kind   ManeuverKind

	// AkeMan 自动转向策略保存/恢复槽（原地旋转期间强制切 STEER_ARCADE 回正前轮）。
	SavedSteer    SteerStrategy
	HasSavedSteer bool

	// TurnAngle 子状态
	Turn TurnLoopState

	// DriveDistance 子状态
	StartMs         uint32
	TimeoutMs       uint32
	TargetPulses    int32 // 目标平均编码器脉冲（正前进/负后退）
	TraveledPulses2 int32 // 2 倍累计脉冲（dL+dR），避免奇偶截断漂移
	MaxSpeedPct     int16
	HoldHeading     bool
	Settling        bool
	SettleSinceMs   uint32
	Heading         HeadingState
}

// IsRunning 返回当前是否有 Offboard 闭环机动原语正在执行。
func (m *ManeuverState) IsRunning() bool {
	return m.Status == MANEUVER_RUNNING
}

// restoreSteer 在任意退出路径上恢复 AkeMan 原转向策略。
func (m *ManeuverState) restoreSteer(st *State) {
	if m.HasSavedSteer {
		st.Steer = m.SavedSteer
		m.HasSavedSteer = false
	}
}

// CancelManeuver 取消当前机动并恢复原转向策略，状态置为 MANEUVER_IDLE。
func CancelManeuver(st *State) {
	st.Maneuver.restoreSteer(st)
	st.Maneuver = ManeuverState{Status: MANEUVER_IDLE}
}

// AbortManeuver 因故障/急停/堵转/断连中止当前机动并恢复原转向策略，状态置为 MANEUVER_ABORTED。
func AbortManeuver(st *State) {
	wasRunning := st.Maneuver.IsRunning()
	st.Maneuver.restoreSteer(st)
	st.Maneuver = ManeuverState{}
	if wasRunning {
		st.Maneuver.Status = MANEUVER_ABORTED
	} else {
		st.Maneuver.Status = MANEUVER_IDLE
	}
}

// startManeuver 按请求启动 TurnAngle 或 DriveDistance。
func startManeuver(st *State, in *Inputs, cfg *Config, caps Caps, req ManeuverReq, nowMs uint32) {
	// 若已有在途机动，先保留原始 SavedSteer 再重置内部任务态。
	savedSteer := st.Steer
	hasSaved := false
	if st.Maneuver.HasSavedSteer {
		savedSteer = st.Maneuver.SavedSteer
		hasSaved = true
	}

	maxSpd := int16(req.MaxSpeedPct)
	if maxSpd <= 0 {
		maxSpd = 40
	}
	if cfg.MaxLevel > 0 && maxSpd > cfg.MaxLevel {
		maxSpd = cfg.MaxLevel
	}

	timeout := uint32(req.TimeoutMs)
	if timeout < TURN_MIN_TIMEOUT_MS {
		timeout = TURN_MIN_TIMEOUT_MS
	} else if timeout > TURN_MAX_TIMEOUT_MS {
		timeout = TURN_MAX_TIMEOUT_MS
	}

	switch req.Kind {
	case MANEUVER_KIND_TURN_ANGLE:
		// 在 AkeMan（STEER_ACKERMANN）上自动保存策略并切差速原地转（前轮自动回正）。
		if !hasSaved && st.Steer == STEER_ACKERMANN {
			savedSteer = st.Steer
			hasSaved = true
		}
		if st.Steer == STEER_ACKERMANN {
			st.Steer = STEER_ARCADE
		}
		st.Maneuver = ManeuverState{
			Status:        MANEUVER_RUNNING,
			Kind:          MANEUVER_KIND_TURN_ANGLE,
			SavedSteer:    savedSteer,
			HasSavedSteer: hasSaved,
		}
		tol := cfg.Avoid.TurnToleranceCentiDeg
		if tol <= 0 || tol > TURN_DEFAULT_TOL_CDEG {
			// Offboard TurnAngle 严格收敛至 ±1.5°（除非显式配置更严容差）
			tol = TURN_DEFAULT_TOL_CDEG
		}
		st.Maneuver.Turn.Start(
			nowMs,
			in.YawCentiDeg,
			int32(req.DeltaCentiDeg),
			maxSpd,
			tol,
			timeout,
			true, // Offboard 要求有效 IMU，丢失立即安全中止
			true, // 容差内 Brake + 100ms 稳态确认
		)

	case MANEUVER_KIND_DRIVE_DIST:
		// 若此前处于临时切差速状态，DriveDistance 恢复原转向策略再直行。
		if hasSaved {
			st.Steer = savedSteer
		}
		st.Maneuver = ManeuverState{
			Status:       MANEUVER_RUNNING,
			Kind:         MANEUVER_KIND_DRIVE_DIST,
			StartMs:      nowMs,
			TimeoutMs:    timeout,
			TargetPulses: req.DistPulses,
			MaxSpeedPct:  maxSpd,
			HoldHeading:  req.HoldHeading && caps&CAP_IMU != 0,
		}
	}
}

// stepManeuver 推进一拍在途 Offboard 闭环机动原语，输出 DriveFrame。
func stepManeuver(st *State, in *Inputs, cfg *Config, caps Caps, nowMs uint32) DriveFrame {
	f := DriveFrame{SonarAngle: -1}
	m := &st.Maneuver
	if m.Status != MANEUVER_RUNNING {
		return f
	}

	switch m.Kind {
	case MANEUVER_KIND_TURN_ANGLE:
		turnCmd, brake, res := m.Turn.Step(nowMs, in.YawCentiDeg, in.IMUOK, cfg.Avoid.YawSign)
		switch res {
		case TURN_LOOP_DONE:
			m.Status = MANEUVER_DONE
			m.Kind = MANEUVER_KIND_NONE
			m.restoreSteer(st)
			f.Flags |= FLAG_BRAKE
			return f
		case TURN_LOOP_ABORTED:
			m.Status = MANEUVER_ABORTED
			m.Kind = MANEUVER_KIND_NONE
			m.restoreSteer(st)
			f.Flags |= FLAG_BRAKE
			return f
		default:
			if brake {
				f.Flags |= FLAG_BRAKE
				return f
			}
			f.Throttle = 0
			f.Turn = turnCmd
			f.Steering = 0 // 前轮严格回正
			f.Left, f.Right = ArcadeMix(0, turnCmd)
			return f
		}

	case MANEUVER_KIND_DRIVE_DIST:
		return stepDriveDistance(st, in, cfg, caps, nowMs)
	}
	return f
}

func stepDriveDistance(st *State, in *Inputs, cfg *Config, caps Caps, nowMs uint32) DriveFrame {
	f := DriveFrame{SonarAngle: -1}
	m := &st.Maneuver

	if m.TargetPulses == 0 {
		m.Status = MANEUVER_DONE
		m.Kind = MANEUVER_KIND_NONE
		f.Flags |= FLAG_BRAKE
		return f
	}

	// 单调安全超时检查。
	if nowMs-m.StartMs >= m.TimeoutMs {
		m.Status = MANEUVER_ABORTED
		m.Kind = MANEUVER_KIND_NONE
		f.Flags |= FLAG_BRAKE
		return f
	}

	// 累计 50ms 编码器位移（使用方向修正后的左右脉冲之和，除以 2 得平均里程）。
	if in.EncValid {
		signL, signR := st.Speed.EncoderSigns()
		dL := in.EncDeltaL * int32(signL)
		dR := in.EncDeltaR * int32(signR)
		m.TraveledPulses2 += dL + dR
	}

	// 前向行驶强制安全门控：前向 IR 或声呐 <350mm 立即急停中止！
	if m.TargetPulses > 0 {
		if obstacleDetected(in.IRLeft, in.IRRight, in.SonarValid, in.SonarMM, cfg.Avoid.ObstacleDistThresholdMM) {
			m.Status = MANEUVER_ABORTED
			m.Kind = MANEUVER_KIND_NONE
			f.Flags |= FLAG_OBSTACLE | FLAG_BRAKE
			return f
		}
	}

	traveled := m.TraveledPulses2 / 2
	rem := m.TargetPulses - traveled
	maxL, maxR := st.Speed.MaxPulses()
	avgMax := (maxL + maxR) / 2
	tol := avgMax / 20
	if tol < DRIVE_DEFAULT_TOL_PULSE {
		tol = DRIVE_DEFAULT_TOL_PULSE
	}

	// 到达容差带或越过目标位移：施加短路制动并稳态确认 100ms。
	reached := (m.TargetPulses > 0 && rem <= tol) || (m.TargetPulses < 0 && rem >= -tol)
	if reached {
		f.Flags |= FLAG_BRAKE
		if !m.Settling {
			m.Settling = true
			m.SettleSinceMs = nowMs
		} else if nowMs-m.SettleSinceMs >= DRIVE_SETTLE_MS {
			m.Status = MANEUVER_DONE
			m.Kind = MANEUVER_KIND_NONE
		}
		return f
	}
	m.Settling = false

	// 梯形减速：距目标 <= 2×avgMax（约 0.1s 满速行程，下限 200 脉冲）线性降至 MinSpeed。
	absRem := rem
	if absRem < 0 {
		absRem = -absRem
	}
	decelBand := avgMax * 2
	if decelBand < 200 {
		decelBand = 200
	}
	minSpd := DRIVE_MIN_SPEED_PCT
	if minSpd > m.MaxSpeedPct {
		minSpd = m.MaxSpeedPct
	}
	var mag int32
	if absRem >= decelBand {
		mag = int32(m.MaxSpeedPct)
	} else {
		mag = int32(minSpd) + int32(m.MaxSpeedPct-minSpd)*absRem/decelBand
	}
	throttle := Clamp100(mag)
	if m.TargetPulses < 0 {
		throttle = -throttle
	}

	// 可选航向保持 PID（复用 heading.go）。
	var turn int16
	if m.HoldHeading {
		capTurn := throttle
		if capTurn < 0 {
			capTurn = -capTurn
		}
		turn = UpdateHeadingHold(&m.Heading, nowMs, in.YawCentiDeg, in.IMUOK, cfg.Avoid.YawSign, &st.Heading, capTurn)
		// 阿克曼倒车时左右转向对车头偏航方向反向。
		if st.Steer == STEER_ACKERMANN && throttle < 0 {
			turn = -turn
		}
	}

	f.Throttle = throttle
	f.Turn = turn
	f.Left, f.Right, f.Steering = mixSteer(st.Steer, caps, throttle, turn)
	return f
}
