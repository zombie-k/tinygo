// 通用 IMU 航向保持 PID（纯 32 位运算，零堆分配，供 AutoAvoid 巡航与 DriveDistance 复用）。
//
// 统一符号约定（右手坐标系）：
//   - 经 yawSign 归一化后的偏航角 yawCCW 以逆时针左转（CCW）为正；
//   - 输出转向指令 turn 以右转（CW）为正（ArcadeMix: left=t+u, right=t-u）；
//   - 当车头向左偏（yawCCW > targetCCW -> errCCW > 0），输出正 turn 向右纠偏；
//   - 当车头正在向左摆动（yawRateCCW > 0），微分阻尼输出正 dTerm 提前刹停摆头。
package control

// HeadingState 保存单个航向保持控制器的跨拍记忆（零值可用）。
type HeadingState struct {
	Locked    bool
	TargetYaw int32  // 锁定的目标偏航角（原始输入量纲 0.01°）
	Integral  int32  // 积分累加器（单位 0.01°·10ms，纯 int32 限幅）
	LastMs    uint32 // 上一控制拍时间戳（ms）
	HasLastMs bool
	LastYaw   int32  // 上一次计算角速度的原始 Yaw（0.01°）
	LastYawMs uint32 // LastYaw 对应时间戳（ms）
	YawRate   int32  // 低通滤波后的 CCW 有符号偏航角速度（0.01°/s，左转为正）
}

// Reset 清空航向保持运行态。
func (h *HeadingState) Reset() {
	*h = HeadingState{}
}

// UpdateHeadingHold 推进一拍航向保持 PID，返回转向纠偏量（%，右转为正，幅值受 maxTurnCap 与 cfg.MaxTurn 共同限制）。
// 首次启用时自动锁定当前 yawCentiDeg 为目标航向并返回 0。
func UpdateHeadingHold(
	hs *HeadingState,
	nowMs uint32,
	yawCentiDeg int32,
	imuOK bool,
	yawSign int32,
	cfg *HeadingHoldConfig,
	maxTurnCap int16,
) int16 {
	if cfg == nil || !imuOK || yawSign == 0 || cfg.Kp <= 0 || maxTurnCap <= 0 {
		hs.Reset()
		return 0
	}
	if !hs.Locked {
		hs.Locked = true
		hs.TargetYaw = yawCentiDeg
		hs.Integral = 0
		hs.LastMs = nowMs
		hs.HasLastMs = true
		hs.LastYaw = yawCentiDeg
		hs.LastYawMs = nowMs
		hs.YawRate = 0
		return 0
	}

	dtMs := clampDtMs(nowMs, hs.LastMs, hs.HasLastMs)
	hs.LastMs = nowMs
	hs.HasLastMs = true

	sign := normalizeSign(yawSign)

	// 估算 CCW 有符号偏航角速度（0.01°/s，一阶低通 tau=40ms），兼容 20ms MPU 轮询。
	if yawDt := nowMs - hs.LastYawMs; yawDt > 0 && (yawCentiDeg != hs.LastYaw || yawDt >= 20) {
		if yawDt <= 200 {
			const maxRate int32 = 50_000 // ±500 °/s
			dyaw := clampInt32((yawCentiDeg-hs.LastYaw)*sign, -20_000, 20_000)
			rawRate := clampInt32((dyaw*1000)/int32(yawDt), -maxRate, maxRate)
			const tauMs int32 = 40
			dt32 := int32(yawDt)
			hs.YawRate = (hs.YawRate*tauMs + rawRate*dt32) / (tauMs + dt32)
		} else {
			hs.YawRate = 0
		}
		hs.LastYaw = yawCentiDeg
		hs.LastYawMs = nowMs
	}

	// errCCW > 0 表示车向左偏，需要输出正 turn（右转 CW）回正。
	errCCW := (yawCentiDeg - hs.TargetYaw) * sign
	db := cfg.DeadbandCentiDeg
	if db < 0 {
		db = 0
	}
	if errCCW >= -db && errCCW <= db {
		errCCW = 0
	}

	maxTurn := cfg.MaxTurn
	if maxTurn <= 0 {
		maxTurn = 25
	}
	if maxTurn > maxTurnCap {
		maxTurn = maxTurnCap
	}

	// 毫转向（×1000）精度统一叠加 P / I / D，全程纯 int32 运算。
	const clampMilli int32 = 200_000
	errClamped := clampInt32(errCCW, -18000, 18000)
	kp := clampInt32(cfg.Kp, 0, 10000)
	pMilli := clampInt32((errClamped*kp)/10, -clampMilli, clampMilli)

	// 微分阻尼（Derivative on Measurement）：向左甩（YawRate > 0）时输出正阻尼向右刹停摆头。
	var dMilli int32
	if cfg.Kd > 0 {
		kd := clampInt32(cfg.Kd, 0, 10000)
		// |YawRate| <= 50000, kd <= 10000 -> 先 /10 避免 int32 溢出（5000*10000 = 5e7 << MaxInt32）
		dMilli = clampInt32(((hs.YawRate/10)*kd)/10, -clampMilli, clampMilli)
	}

	var iMilli int32
	if cfg.Ki > 0 {
		ki := clampInt32(cfg.Ki, 1, 10000)
		iLimit := int32(maxTurn) / 2
		if iLimit < 1 {
			iLimit = 1
		}
		maxInt := (iLimit * 1_000_000) / ki
		curIMilli := (hs.Integral * ki) / 1000
		preTotal := pMilli + curIMilli + dMilli
		maxTurnMilli := int32(maxTurn) * 1000
		if errCCW != 0 && !(preTotal >= maxTurnMilli && errCCW > 0) && !(preTotal <= -maxTurnMilli && errCCW < 0) {
			inc := (errClamped * dtMs) / 10
			hs.Integral = clampInt32(hs.Integral+inc, -maxInt, maxInt)
		}
		iMilli = (hs.Integral * ki) / 1000
	}

	maxTurnMilli := int32(maxTurn) * 1000
	totalMilli := clampInt32(pMilli+iMilli+dMilli, -maxTurnMilli, maxTurnMilli)
	if totalMilli >= 0 {
		return int16((totalMilli + 500) / 1000)
	}
	return int16((totalMilli - 500) / 1000)
}

func normalizeSign(s int32) int32 {
	if s < 0 {
		return -1
	}
	return 1
}
