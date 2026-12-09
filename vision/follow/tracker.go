package follow

import (
	"math"
	"time"
)

// ============================================================================
// Tracker：目标跟踪状态机、二维云台快内环与差速底盘串级慢外环
// ============================================================================
//
// 三种工作模式（由 Params.YawEnabled 与 Params.ChassisFollowEnabled 控制）：
//  1. TrackChassis（YawEnabled=false, ChassisFollowEnabled=true）：
//     经典模式。水平舵机锁在 90°；俯仰云台追垂直误差，差速底盘 PD 直接追水平误差。
//  2. TrackGimbal（YawEnabled=true, ChassisFollowEnabled=false）：
//     纯二维云台模式。俯仰 + 水平双轴云台按帧率解耦角速度紧盯目标居中，
//     底盘油门与转向强制为 0（适合桌面追脸或单独整定云台内环）。
//  3. TrackCascade（YawEnabled=true, ChassisFollowEnabled=true）：
//     二维云台 + 底盘串级双环协同跟随：
//       - 快内环（云台 Yaw，默认 50°/s）：直接追图像水平误差 horizErr，目标高速横穿不丢视野；
//       - 慢外环（底盘 Turn）：不直接追 horizErr（防双执行器打架/画龙），而是追踪云台相对
//         车头的偏航角 yawOffsetDeg = (yawF - ForwardYaw) * YawSign，把车头平稳拉回正对目标；
//       - 安全联动：云台偏角超过 ChassisTurnOnlyYawDeg（默认 35°）时油门归零先原地转正，
//         中等偏角按 cos(yawOffsetDeg) 衰减油门，保护前向固定超声/IR 始终对准行进方向。

// Tracker 维护目标关联、三层防抖滤波、云台双轴浮点积分角以及连续时间 PD 微分状态。
type Tracker struct {
	p          Params
	last       Command
	lastBox    Box     // 上一拍原始选中框（用于 IoU 关联与恒速运动预测）
	velCX      float64 // 目标中心 X 像素速度（px/s，Alpha-Beta 滤波）
	velCY      float64 // 目标中心 Y 像素速度（px/s）
	velW       float64 // 目标宽变化速度（px/s）
	velH       float64 // 目标高变化速度（px/s）
	hasVel     bool
	hasBox     bool
	lastSeen   time.Time
	lastUpdate time.Time
	seen       bool

	// 二维云台俯仰 / 水平状态（浮点累积 + 整数下发，保证跨 5–60fps 角速度精确一致）
	pitch           int
	pitchF          float64
	yaw             int
	yawF            float64
	prevGimbalVErr  float64
	dGimbalVErrFilt float64
	hasPrevGimbalV  bool
	prevGimbalHErr  float64
	dGimbalHErrFilt float64
	hasPrevGimbalH  bool
	gimbalHorizHyst deadzoneHysteresis
	gimbalVertHyst  deadzoneHysteresis

	// 转向 PD 微分状态（TrackChassis 对图像水平误差微分；TrackCascade 对云台偏角微分）
	prevErr       float64
	dErrFilt      float64
	hasPrevErr    bool
	prevYawErr    float64
	dYawFilt      float64
	hasPrevYawErr bool

	// 三层防抖与外环滞回状态（与目标生命周期同步复位）
	boxFilter      boxOneEuro          // 选中框 (cx, cy, w, h) 自适应 One-Euro 滤波器
	horizHyst      deadzoneHysteresis  // 图像水平死区施密特滞回
	vertHyst       deadzoneHysteresis  // 图像垂直死区施密特滞回
	chassisYawHyst deadzoneHysteresis  // 串级外环云台偏角死区施密特滞回
	thSlew         throttleSlewLimiter // 油门连续时间斜率限幅（目标 0 立即旁路急停）
}

// NewTracker 按参数 p 创建跟踪器，云台初始置于 ForwardPitch / ForwardYaw（按机械限位夹紧）。
func NewTracker(p Params) *Tracker {
	fy := p.ForwardYaw
	if fy <= 0 && p.MinYaw == 0 && p.MaxYaw == 0 {
		fy = 90
	}
	tr := &Tracker{
		p:      p,
		pitchF: float64(p.ForwardPitch),
		yawF:   float64(fy),
	}
	plo, phi := tr.pitchBounds()
	tr.pitchF = clamp(tr.pitchF, plo, phi)
	tr.pitch = int(math.Round(tr.pitchF))
	ylo, yhi := tr.yawBounds()
	tr.yawF = clamp(tr.yawF, ylo, yhi)
	tr.yaw = int(math.Round(tr.yawF))
	return tr
}

// SetPitch 将当前俯仰角直接同步到指定角度（按机械限位夹紧），供仿真/单元测试使用。
func (tr *Tracker) SetPitch(deg int) {
	plo, phi := tr.pitchBounds()
	tr.pitchF = clamp(float64(deg), plo, phi)
	tr.pitch = int(math.Round(tr.pitchF))
}

// UpdateParams 在线热更新跟踪参数，保留当前目标锁定、滤波状态与云台积分角度。
// 仅当跟踪模式（YawEnabled / ChassisFollowEnabled）切换时重置微分与滞回记忆，避免切模式瞬间微分冲击。
func (tr *Tracker) UpdateParams(p Params) {
	modeChanged := tr.p.YawEnabled != p.YawEnabled || tr.p.ChassisFollowEnabled != p.ChassisFollowEnabled
	tr.p = p
	plo, phi := tr.pitchBounds()
	tr.pitchF = clamp(tr.pitchF, plo, phi)
	tr.pitch = int(math.Round(tr.pitchF))
	ylo, yhi := tr.yawBounds()
	tr.yawF = clamp(tr.yawF, ylo, yhi)
	tr.yaw = int(math.Round(tr.yawF))
	if modeChanged {
		tr.resetControlMemory()
		// 清理 HOLD 期可能被重放的旧模式底盘指令与 Yaw 标志
		if !p.ChassisFollowEnabled {
			tr.last.Throttle = 0
			tr.last.Turn = 0
			tr.thSlew.resetToZero()
		}
		tr.last.YawSet = p.YawEnabled
		tr.last.Yaw = tr.yaw
	}
}

// Update 根据这一拍的检测框计算油门、转向与云台目标角。
func (tr *Tracker) Update(now time.Time, boxes []Box) Command {
	cmd, _ := tr.UpdateDebug(now, boxes)
	return cmd
}

// UpdateDebug 与 Update 计算完全相同的控制指令，同时返回本拍内部决策快照 Decision。
func (tr *Tracker) UpdateDebug(now time.Time, boxes []Box) (Command, Decision) {
	p := tr.p
	dec := Decision{State: "IDLE", Mode: p.TrackMode(), SelectedIndex: -1}
	if !(p.FrameW > 0 && p.FrameH > 0) || math.IsInf(p.FrameW, 0) || math.IsInf(p.FrameH, 0) {
		return Command{}, dec
	}
	var dt float64
	if !tr.lastUpdate.IsZero() {
		if now.Before(tr.lastUpdate) {
			// 时间戳回跳（如 NTP/非单调 PTS）：绝不倒退 lastUpdate，避免后续 lost() 产生负 since 永久锁死在 HOLD。
			dt = 0
		} else {
			dt = now.Sub(tr.lastUpdate).Seconds()
			tr.lastUpdate = now
		}
	} else {
		tr.lastUpdate = now
	}

	// 仅在未超过 LostAfter 时启用上一目标框（含恒速运动预测框）的 IoU 连续性锁存。
	usePrev := tr.hasBox && tr.seen && now.Sub(tr.lastSeen) < p.LostAfter
	predBox := tr.lastBox
	hasPred := false
	if usePrev && tr.hasVel {
		predDt := now.Sub(tr.lastSeen).Seconds()
		if predDt > 0 && predDt <= 0.5 {
			predBox = predictBox(tr.lastBox, tr.velCX, tr.velCY, tr.velW, tr.velH, predDt, p.FrameW, p.FrameH)
			hasPred = true
		}
	}
	idx, b, locked, ok := pickIndex(p, boxes, tr.lastBox, predBox, usePrev)
	if !ok {
		return tr.lost(now, dt)
	}
	seenDt := 0.0
	if tr.seen {
		seenDt = now.Sub(tr.lastSeen).Seconds()
	}
	if locked && seenDt >= 0.005 && seenDt <= 0.5 {
		tr.updateBoxVelocity(b, seenDt)
	} else {
		tr.velCX, tr.velCY, tr.velW, tr.velH = 0, 0, 0, 0
		tr.hasVel = false
		// 仅统计通过置信度与高度门槛的合格候选框，避免低分噪点框在单目标高速瞬失 IoU 时误清滤波与 PD 阻尼。
		qualified := 0
		for _, cand := range boxes {
			if isFiniteBox(cand) && cand.Score >= p.MinScore && cand.W > 0 && cand.H > 0 && cand.H/p.FrameH >= p.MinHeight {
				qualified++
				if qualified > 1 {
					break
				}
			}
		}
		timedOut := tr.seen && (now.Sub(tr.lastSeen) >= p.LostAfter || now.Before(tr.lastSeen))
		if (!locked && qualified > 1) || timedOut {
			tr.resetControlMemory()
			if timedOut {
				tr.thSlew.resetToZero()
			}
		}
	}

	// 原始框 b 留在 lastBox 供下拍 IoU 关联，平滑框 filteredBox 驱动全部控制律。
	filteredBox := tr.boxFilter.filter(b, seenDt, p.FrameW, p.FrameH, p.BoxFilterMinCutoff, p.BoxFilterBeta, p.BoxFilterDCutoff)
	cmd, dec := tr.commandFor(b, filteredBox, idx, locked, dt, seenDt)
	dec.VelCX = tr.velCX
	dec.HasPredBox = hasPred
	if hasPred {
		dec.PredBox = predBox
	}
	cmd.Seen = true
	tr.last = cmd
	tr.lastBox = b
	tr.hasBox = true
	tr.lastSeen = now
	tr.seen = true
	return cmd, dec
}

func (tr *Tracker) resetControlMemory() {
	tr.hasPrevErr = false
	tr.dErrFilt = 0
	tr.hasPrevYawErr = false
	tr.dYawFilt = 0
	tr.hasPrevGimbalV = false
	tr.dGimbalVErrFilt = 0
	tr.hasPrevGimbalH = false
	tr.dGimbalHErrFilt = 0
	tr.boxFilter.reset()
	tr.horizHyst.reset()
	tr.vertHyst.reset()
	tr.gimbalHorizHyst.reset()
	tr.gimbalVertHyst.reset()
	tr.chassisYawHyst.reset()
}

// lost 处理这一拍没有合格目标。
//   - 从未见到目标：油门/转向为 0，云台停在正前视位置；
//   - < LostAfter（300ms）：沿用上一拍指令跨过单帧漏检；
//   - LostAfter .. LostAfter+PitchHold：油门/转向归零，云台保持最后角度防眨眼甩头；
//   - >= LostAfter+PitchHold：Pitch 与 Yaw 按各自角速度平滑回正前方中位。
func (tr *Tracker) lost(now time.Time, dt float64) (Command, Decision) {
	p := tr.p
	dec := Decision{
		State:         "IDLE",
		Mode:          p.TrackMode(),
		SelectedIndex: -1,
		YawOffsetDeg:  tr.currentYawOffsetDeg(),
	}
	gimbalCmd := func() Command {
		return Command{
			PitchSet: true,
			Pitch:    tr.pitch,
			YawSet:   p.YawEnabled,
			Yaw:      tr.yaw,
		}
	}
	if !tr.seen {
		tr.thSlew.resetToZero()
		return gimbalCmd(), dec
	}
	since := now.Sub(tr.lastSeen)
	// 时间戳回跳（since < 0）按超时安全停车处理，绝不锁死在 HOLD 持续重放旧油门。
	if since >= 0 && since < p.LostAfter {
		prev := tr.last
		prev.Seen = false
		dec.State = "HOLD"
		return prev, dec
	}

	// 超过 LostAfter 解除旧目标关联与滤波记忆，避免重新入画时被陈旧状态冲击。
	tr.hasBox = false
	tr.hasVel = false
	tr.resetControlMemory()
	tr.thSlew.resetToZero()

	if since < p.LostAfter+p.PitchHold {
		dec.State = "HOLD"
		return gimbalCmd(), dec
	}
	tr.stepPitchToward(p.ForwardPitch, tr.pitchMaxDeltaForDt(dt))
	if p.YawEnabled {
		tr.stepYawToward(tr.forwardYaw(), tr.yawMaxDeltaForDt(dt))
	}
	dec.State = "RETURN"
	dec.YawOffsetDeg = tr.currentYawOffsetDeg()
	return gimbalCmd(), dec
}

// commandFor 基于平滑目标框 b（原始观测框 rawB）按三种模式分别计算云台与底盘输出。
func (tr *Tracker) commandFor(rawB, b Box, idx int, locked bool, dt, seenDt float64) (Command, Decision) {
	p := tr.p
	mode := p.TrackMode()
	rawErr := horizontalRawErr(p, b)
	err := tr.horizHyst.apply(rawErr, p.Deadzone, p.DeadzoneHysteresis)
	rawVErr := verticalRawErr(p, b)
	verr := tr.vertHyst.apply(rawVErr, p.VertDeadzone, p.DeadzoneHysteresis)

	// 云台专用死区（若配置了 GimbalDeadzone，优先防止 1° 整数舵机量化与回差引发中心抽搐）。
	gPitchDZ := p.VertDeadzone
	if p.YawEnabled && p.GimbalDeadzone > gPitchDZ {
		gPitchDZ = p.GimbalDeadzone
	}
	gVErr := tr.gimbalVertHyst.apply(rawVErr, gPitchDZ, p.DeadzoneHysteresis)
	gYawDZ := p.Deadzone
	if p.GimbalDeadzone > gYawDZ {
		gYawDZ = p.GimbalDeadzone
	}
	gHErr := tr.gimbalHorizHyst.apply(rawErr, gYawDZ, p.DeadzoneHysteresis)

	// 1. 云台俯仰（所有模式通用，连续时间角速度 PD）
	pitch, pitchMoved := tr.trackPitchErr(rawVErr, gVErr, dt, seenDt)

	// 2. 云台水平（TrackGimbal / TrackCascade 启用快内环，连续时间角速度 PD）
	yaw := tr.yaw
	yawMoved := false
	if p.YawEnabled {
		yaw, yawMoved = tr.trackYawErr(rawErr, gHErr, dt, seenDt)
	}
	yawOffsetDeg := tr.currentYawOffsetDeg()

	// 3. 底盘转向与油门（按模式分流，彻底消除双执行器冗余耦合）
	hRatio := b.H / p.FrameH
	cy := b.Y + b.H/2
	dp, okP := pitchDistanceMMWithCenterY(p, pitch, cy)
	db, okB := boxDistanceMM(p, b.H)
	disagree := okP && okB && db > 0 && math.Abs(dp-db)/db > p.DisagreeRatio
	bottomClipped := (rawB.Y+rawB.H >= p.FrameH*0.96) || (b.Y+b.H >= p.FrameH*0.96)
	topClipped := (rawB.Y <= p.FrameH*0.04) || (b.Y <= p.FrameH*0.04)

	var turn int8
	var turnP, turnD float64
	var th int8
	var chassisYawErrDeg float64
	state := "TRACK"

	switch mode {
	case TrackGimbal:
		// 纯二维云台模式：底盘保持静止，仅双轴云台追踪居中。
		tr.thSlew.resetToZero()
		turn = 0
		th = 0

	case TrackCascade:
		// 串级双环模式：底盘外环追云台相对车头偏角 yawOffsetDeg，而非直接追图像误差 horizErr。
		turn, chassisYawErrDeg = tr.cascadeChassisTurn(yawOffsetDeg, seenDt)
		thRaw := throttleFromHeight(p, hRatio)
		// 大偏角安全策略：保护前向固定超声/IR，偏角过大先原地转正，中等偏角按余弦衰减油门。
		thRaw = scaleThrottleForYaw(p, thRaw, yawOffsetDeg)
		// 双估距 VETO：仅在底盘不转、双轴云台误差已归零且本拍未动且近似正前（<10°）时允许否决油门，
		// 避免 30-60 FPS 下慢速平滑步进 <0.5°/帧时误判 pitchMoved==false 而间歇切断油门。
		if chassisYawErrDeg == 0 && gVErr == 0 && gHErr == 0 && !pitchMoved && !yawMoved && math.Abs(yawOffsetDeg) < 10.0 &&
			!bottomClipped && !topClipped && disagree {
			thRaw = 0
			state = "VETO"
		}
		th = tr.thSlew.apply(thRaw, dt, p.ThrottleMaxAccelPerSec, p.ThrottleMaxDecelPerSec, p.MaxThrottle)

	default: // TrackChassis（经典单轴俯仰 + 底盘直接追 horizErr）
		turn, turnP, turnD = tr.directChassisTurn(rawErr, err, seenDt)
		thRaw := throttleFromHeight(p, hRatio)
		if err == 0 && gVErr == 0 && !pitchMoved && !bottomClipped && !topClipped && disagree {
			thRaw = 0
			state = "VETO"
		}
		th = tr.thSlew.apply(thRaw, dt, p.ThrottleMaxAccelPerSec, p.ThrottleMaxDecelPerSec, p.MaxThrottle)
	}

	dec := Decision{
		State:            state,
		Mode:             mode,
		HasSelected:      true,
		SelectedIndex:    idx,
		RawSelected:      rawB,
		Selected:         b,
		TrackLocked:      locked,
		HorizErr:         err,
		VertErr:          verr,
		HeightRatio:      hRatio,
		BoxDistMM:        db,
		PitchDistMM:      dp,
		DistDisagree:     disagree,
		BottomClipped:    bottomClipped,
		TopClipped:       topClipped,
		PitchMoved:       pitchMoved,
		YawMoved:         yawMoved,
		YawOffsetDeg:     yawOffsetDeg,
		ChassisYawErrDeg: chassisYawErrDeg,
		TurnP:            turnP,
		TurnD:            turnD,
	}
	return Command{
		Throttle: th,
		Turn:     turn,
		PitchSet: true,
		Pitch:    pitch,
		YawSet:   p.YawEnabled,
		Yaw:      yaw,
	}, dec
}

// directChassisTurn 计算经典单轴模式（TrackChassis）的连续时间 PD 转向。
func (tr *Tracker) directChassisTurn(rawErr, err, seenDt float64) (int8, float64, float64) {
	p := tr.p
	dTerm := 0.0
	if tr.hasPrevErr && p.TurnKd > 0 && seenDt >= 0.005 && seenDt <= 0.5 {
		rawDeriv := (rawErr - tr.prevErr) / seenDt
		const tau = 0.10
		alpha := seenDt / (tau + seenDt)
		tr.dErrFilt = (1-alpha)*tr.dErrFilt + alpha*rawDeriv
		if err != 0 {
			dTerm = tr.dErrFilt * p.TurnKd
		}
	} else {
		tr.dErrFilt = 0
	}
	tr.prevErr = rawErr
	tr.hasPrevErr = true

	if err == 0 {
		return 0, 0, 0
	}
	pTerm := err * p.TurnGain
	turnRaw := pTerm + dTerm
	return int8(clamp(math.Round(turnRaw), float64(-p.MaxTurn), float64(p.MaxTurn))), pTerm, dTerm
}

// cascadeChassisTurn 计算串级外环（TrackCascade）底盘转向：
// 以云台相对车头的偏角 yawOffsetDeg（右为正）为误差，经施密特滞回死区与连续时间 PD 输出转向。
func (tr *Tracker) cascadeChassisTurn(yawOffsetDeg, seenDt float64) (turn int8, activeDeg float64) {
	p := tr.p
	activeDeg = tr.chassisYawHyst.apply(yawOffsetDeg, p.ChassisYawDeadzoneDeg, p.DeadzoneHysteresis)

	dTerm := 0.0
	if tr.hasPrevYawErr && p.ChassisYawKd > 0 && seenDt >= 0.005 && seenDt <= 0.5 {
		rawDeriv := (yawOffsetDeg - tr.prevYawErr) / seenDt
		const tau = 0.12
		alpha := seenDt / (tau + seenDt)
		tr.dYawFilt = (1-alpha)*tr.dYawFilt + alpha*rawDeriv
		if activeDeg != 0 {
			dTerm = tr.dYawFilt * p.ChassisYawKd
		}
	} else {
		tr.dYawFilt = 0
	}
	tr.prevYawErr = yawOffsetDeg
	tr.hasPrevYawErr = true

	if activeDeg == 0 {
		return 0, 0
	}
	gain := p.ChassisYawGain
	if gain <= 0 {
		gain = 1.4
	}
	turnRaw := activeDeg*gain + dTerm
	return int8(clamp(math.Round(turnRaw), float64(-p.MaxTurn), float64(p.MaxTurn))), activeDeg
}

// scaleThrottleForYaw 在串级模式下按云台偏角对前进油门做安全衰减：
//   - |yawOffsetDeg| >= ChassisTurnOnlyYawDeg（默认 35°）：油门置 0，先原地转正车头；
//   - ChassisYawDeadzoneDeg < |yawOffsetDeg| < 35°：按 cos(yawOffsetDeg) 平滑衰减。
func scaleThrottleForYaw(p Params, th int8, yawOffsetDeg float64) int8 {
	if th <= 0 {
		return 0
	}
	absYaw := math.Abs(yawOffsetDeg)
	if p.ChassisTurnOnlyYawDeg > 0 && absYaw >= p.ChassisTurnOnlyYawDeg {
		return 0
	}
	if absYaw <= p.ChassisYawDeadzoneDeg {
		return th
	}
	cosScale := math.Cos(absYaw * math.Pi / 180)
	if cosScale <= 0 {
		return 0
	}
	return int8(clamp(math.Round(float64(th)*cosScale), 0, float64(p.MaxThrottle)))
}

// ---- 云台俯仰（Pitch）运动学辅助 ----

func (tr *Tracker) pitchMaxDeltaForDt(dt float64) float64 {
	base := float64(tr.p.PitchStep)
	if base < 1 {
		base = 1
	}
	if tr.p.PitchMaxDegPerSec <= 0 || dt < 0.005 || dt > 0.5 {
		return base
	}
	step := tr.p.PitchMaxDegPerSec * dt
	maxCap := base
	if maxCap < 8 {
		maxCap = 8
	}
	if step > maxCap {
		step = maxCap
	}
	return step
}

// gimbalPDDelta 计算单轴云台的连续时间角速度 PD 位移（度）：
//
//	omega = kp * err + kd * d(rawErr)/dt   [°/s]
//	delta = clamp(omega * dt * sign, -maxDelta, +maxDelta)
//
// 相比旧版直接用 err*gain 不乘 dt（高帧率下等效把增益放大 fps 倍，退化成满速邦邦开关），
// 连续时间速度型 PD 在接近中心时按比例减速，并用微分阻尼提前抵消相机/串口/舵机传输延迟。
// 因位置舵机本身无自由滑行惯性，微分项仅负责提前刹车至 0，不允许把同向误差反向推离目标。
func gimbalPDDelta(
	rawErr, err, prevErr, dFilt float64,
	hasPrev bool,
	dt, seenDt, kp, kd, maxStep, sign float64,
) (delta, nextDFilt float64) {
	nextDFilt = 0
	if hasPrev && seenDt >= 0.005 && seenDt <= 0.5 {
		const tau = 0.08
		rawDeriv := (rawErr - prevErr) / seenDt
		alpha := seenDt / (tau + seenDt)
		nextDFilt = (1-alpha)*dFilt + alpha*rawDeriv
	}
	if err == 0 {
		return 0, nextDFilt
	}
	omega := err * kp
	if kd > 0 {
		omega += nextDFilt * kd
	}
	// 防止微分阻尼在误差未过零时反推舵机，只刹车到 0°/s 让在途延迟自然收进死区。
	if (err > 0 && omega < 0) || (err < 0 && omega > 0) {
		omega = 0
	}
	dtEff := dt
	if dtEff < 0.005 || dtEff > 0.5 {
		// 首帧或 dt<5ms 的合成测试：按 100ms 标称周期缩放，并受 ±maxStep（PitchStep/YawStep）限幅。
		dtEff = 0.1
	}
	return clamp(omega*dtEff*sign, -maxStep, maxStep), nextDFilt
}

func (tr *Tracker) trackPitchErr(rawVErr, verr, dt, seenDt float64) (pitch int, moved bool) {
	p := tr.p
	sign := p.PitchSign
	if sign == 0 {
		sign = 1
	}
	step := tr.pitchMaxDeltaForDt(dt)
	delta, nextDFilt := gimbalPDDelta(
		rawVErr, verr, tr.prevGimbalVErr, tr.dGimbalVErrFilt,
		tr.hasPrevGimbalV, dt, seenDt, p.PitchGain, p.PitchKd, step, sign,
	)
	tr.prevGimbalVErr = rawVErr
	tr.dGimbalVErrFilt = nextDFilt
	tr.hasPrevGimbalV = true
	return tr.applyPitchDelta(delta)
}

func (tr *Tracker) stepPitchToward(target int, step float64) {
	delta := float64(target) - tr.pitchF
	if step <= 0 {
		step = 1
	}
	tr.applyPitchDelta(clamp(delta, -step, step))
}

func (tr *Tracker) pitchBounds() (lo, hi float64) {
	lo = float64(tr.p.MinPitch)
	hi = float64(tr.p.MaxPitch)
	if hi <= 0 {
		hi = 180
	}
	if lo < 0 {
		lo = 0
	}
	if hi > 180 {
		hi = 180
	}
	if lo > hi {
		lo, hi = 0, 180
	}
	return lo, hi
}

func (tr *Tracker) applyPitchDelta(delta float64) (pitch int, moved bool) {
	lo, hi := tr.pitchBounds()
	nextF := clamp(tr.pitchF+delta, lo, hi)
	next := int(math.Round(nextF))
	moved = next != tr.pitch
	tr.pitchF = nextF
	tr.pitch = next
	return next, moved
}

// ---- 云台水平（Yaw）运动学辅助 ----

func (tr *Tracker) forwardYaw() int {
	if tr.p.ForwardYaw <= 0 && tr.p.MinYaw == 0 && tr.p.MaxYaw == 0 {
		return 90
	}
	return tr.p.ForwardYaw
}

func (tr *Tracker) yawSign() float64 {
	if tr.p.YawSign == 0 {
		return 1
	}
	return tr.p.YawSign
}

// currentYawOffsetDeg 返回云台水平轴相对正前中位（ForwardYaw）的有符号偏角（右为正，度）。
func (tr *Tracker) currentYawOffsetDeg() float64 {
	if !tr.p.YawEnabled {
		return 0
	}
	return (tr.yawF - float64(tr.forwardYaw())) * tr.yawSign()
}

func (tr *Tracker) yawMaxDeltaForDt(dt float64) float64 {
	base := float64(tr.p.YawStep)
	if base < 1 {
		base = 3
	}
	if tr.p.YawMaxDegPerSec <= 0 || dt < 0.005 || dt > 0.5 {
		return base
	}
	step := tr.p.YawMaxDegPerSec * dt
	maxCap := base
	if maxCap < 12 {
		maxCap = 12
	}
	if step > maxCap {
		step = maxCap
	}
	return step
}

func (tr *Tracker) trackYawErr(rawErr, horizErr, dt, seenDt float64) (yaw int, moved bool) {
	p := tr.p
	gain := p.YawGain
	if gain <= 0 {
		gain = 36
	}
	step := tr.yawMaxDeltaForDt(dt)
	delta, nextDFilt := gimbalPDDelta(
		rawErr, horizErr, tr.prevGimbalHErr, tr.dGimbalHErrFilt,
		tr.hasPrevGimbalH, dt, seenDt, gain, p.YawKd, step, tr.yawSign(),
	)
	tr.prevGimbalHErr = rawErr
	tr.dGimbalHErrFilt = nextDFilt
	tr.hasPrevGimbalH = true
	return tr.applyYawDelta(delta)
}

func (tr *Tracker) stepYawToward(target int, step float64) {
	delta := float64(target) - tr.yawF
	if step <= 0 {
		step = 1
	}
	tr.applyYawDelta(clamp(delta, -step, step))
}

func (tr *Tracker) yawBounds() (lo, hi float64) {
	lo = float64(tr.p.MinYaw)
	hi = float64(tr.p.MaxYaw)
	if hi <= 0 {
		hi = 180
	}
	if lo < 0 {
		lo = 0
	}
	if hi > 180 {
		hi = 180
	}
	if lo > hi {
		lo, hi = 0, 180
	}
	return lo, hi
}

func (tr *Tracker) applyYawDelta(delta float64) (yaw int, moved bool) {
	lo, hi := tr.yawBounds()
	nextF := clamp(tr.yawF+delta, lo, hi)
	next := int(math.Round(nextF))
	moved = next != tr.yaw
	tr.yawF = nextF
	tr.yaw = next
	return next, moved
}

// ---- 目标速度估计（Alpha-Beta 滤波，供 IoU 恒速预测用） ----

func (tr *Tracker) updateBoxVelocity(b Box, dt float64) {
	newCX := b.X + b.W/2
	newCY := b.Y + b.H/2
	oldCX := tr.lastBox.X + tr.lastBox.W/2
	oldCY := tr.lastBox.Y + tr.lastBox.H/2
	maxVX := tr.p.FrameW
	maxVY := tr.p.FrameH
	instVCX := clamp((newCX-oldCX)/dt, -maxVX, maxVX)
	instVCY := clamp((newCY-oldCY)/dt, -maxVY, maxVY)
	instVW := clamp((b.W-tr.lastBox.W)/dt, -0.5*maxVX, 0.5*maxVX)
	instVH := clamp((b.H-tr.lastBox.H)/dt, -0.5*maxVY, 0.5*maxVY)
	if !tr.hasVel {
		tr.velCX, tr.velCY, tr.velW, tr.velH = instVCX, instVCY, instVW, instVH
		tr.hasVel = true
		return
	}
	const beta = 0.45
	tr.velCX = (1-beta)*tr.velCX + beta*instVCX
	tr.velCY = (1-beta)*tr.velCY + beta*instVCY
	tr.velW = (1-beta)*tr.velW + beta*instVW
	tr.velH = (1-beta)*tr.velH + beta*instVH
}
