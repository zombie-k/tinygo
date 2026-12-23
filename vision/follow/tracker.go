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
//       - 快内环（云台 Yaw，默认 80°/s）：直接追图像水平误差 horizErr，目标高速横穿不丢视野；
//       - 慢外环（底盘 Turn）：不直接追 horizErr（防双执行器打架/画龙），而是追踪云台相对
//         车头的偏航角 yawOffsetDeg = (yawF - ForwardYaw) * YawSign，把车头平稳拉回正对目标；
//       - 安全联动：云台偏角超过 ChassisTurnOnlyYawDeg（默认 35°）时油门归零先转正
//         （akeman 在 MODE_OFFBOARD 下零油门纯转向由固件自动切后轮差速原地转），
//         中等偏角按 cos(yawOffsetDeg) 衰减油门，保护前向固定超声/IR 始终对准行进方向。
//
// 关键点增强（仅当检测框附带 Keypoints 时自动生效，无关键点模型零开销）：
//   - 5 点人脸（YuNet / SCRFD）：正面瞳距估距，抗帽檐/刘海/口罩框高畸变；
//   - 17 点人体（YOLO26n-pose）：双肩宽估距（半身裁切/坐姿近距必刹）+ 举手过头顶 0.5s 切换暂停/恢复。

const (
	gestureHoldSec          = 0.50                    // 连续举手满 0.5s 切换底盘暂停/恢复
	gestureReleaseSec       = 0.20                    // 手放下持续 0.2s 复位计时并解除防连发锁（同时容忍单帧手腕漏检）
	defaultScanHalfRangeDeg = 60                      // 默认相对 ForwardYaw 的单侧扫描幅度（度）
	defaultScanDegPerSec    = 30.0                    // 默认定时扫描水平角速度（°/s）
	approxHalfHFOVDeg       = 22.0                    // 估算目标相对车头逻辑方位时的半水平视场角（度）
	reacquirePitchUpDeg     = 20.0                    // 上沿出画（起身）时云台主动抬头增量（度）
	reacquireYawProbeDeg    = 25.0                    // 侧沿出画时云台朝消失侧多探角度（度）
	reacquireTurnMaxDur     = 1200 * time.Millisecond // 方案 D1 可选车体转向最长时长
	reacquireTurnSpeed      = 32                      // 方案 D1 可选车体原地转向速度幅值
	scanHighPitchUpDeg      = 10.0                    // 丢目标双层主动扫描第一轮高仰角（相对 ForwardPitch 抬头 10°，65->55°）
	scanMidPitchDownDeg     = 5.0                     // 丢目标双层主动扫描第二轮中仰角（相对 ForwardPitch 低头 5°，65->70°）
)

type scanPhase uint8

const (
	scanIdle        scanPhase = iota // 待机计时中（未在扫描）
	scanToFirst                      // 中位 -> 首侧端点（优先目标最后消失侧，默认左侧）
	scanDwellFirst                   // 首侧端点短暂停顿（防运动模糊）
	scanToSecond                     // 首侧端点 -> 对侧端点
	scanDwellSecond                  // 对侧端点短暂停顿
	scanToCenter                     // 对侧端点 -> 回正前中位
)

// derivFilter 实现带一阶低通滤波的连续时间微分器（供云台与底盘 PD 共用）。
type derivFilter struct {
	prev    float64
	filt    float64
	hasPrev bool
}

func (d *derivFilter) reset() {
	d.hasPrev = false
	d.filt = 0
}

func (d *derivFilter) update(val, dt, tau float64, enabled bool) float64 {
	if d.hasPrev && enabled && dt >= 0.005 && dt <= 0.5 {
		rawDeriv := (val - d.prev) / dt
		alpha := dt / (tau + dt)
		d.filt = (1-alpha)*d.filt + alpha*rawDeriv
	} else {
		d.filt = 0
	}
	d.prev = val
	d.hasPrev = true
	return d.filt
}

// gimbalAxis 封装单轴云台（Pitch / Yaw）的浮点积分角、整数下发角与微分状态，
// 保证跨 5–60fps 角速度精确一致且双轴共用同一套限位/斜率/PD 运动学辅助。
type gimbalAxis struct {
	angle  int
	angleF float64
	deriv  derivFilter
}

func servoBounds(minV, maxV int) (lo, hi float64) {
	lo = float64(minV)
	hi = float64(maxV)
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

func axisMaxDeltaForDt(stepCfg int, defaultBase, maxDegPerSec, maxCapFloor, dt float64) float64 {
	base := float64(stepCfg)
	if base < 1 {
		base = defaultBase
	}
	if maxDegPerSec <= 0 || dt < 0.005 || dt > 0.5 {
		return base
	}
	step := maxDegPerSec * dt
	maxCap := max(base, maxCapFloor)
	if step > maxCap {
		step = maxCap
	}
	return step
}

func (a *gimbalAxis) set(deg, minV, maxV int) {
	lo, hi := servoBounds(minV, maxV)
	a.angleF = clamp(float64(deg), lo, hi)
	a.angle = int(math.Round(a.angleF))
}

func (a *gimbalAxis) clampTo(minV, maxV int) {
	lo, hi := servoBounds(minV, maxV)
	a.angleF = clamp(a.angleF, lo, hi)
	a.angle = int(math.Round(a.angleF))
}

func (a *gimbalAxis) applyDelta(delta float64, minV, maxV int) (int, bool) {
	lo, hi := servoBounds(minV, maxV)
	nextF := clamp(a.angleF+delta, lo, hi)
	next := int(math.Round(nextF))
	moved := next != a.angle
	a.angleF = nextF
	a.angle = next
	return next, moved
}

func (a *gimbalAxis) stepToward(target int, step float64, minV, maxV int) bool {
	delta := float64(target) - a.angleF
	if step <= 0 {
		step = 1
	}
	_, moved := a.applyDelta(clamp(delta, -step, step), minV, maxV)
	return moved
}

// trackErr 计算单轴云台的连续时间角速度 PD 位移并推进浮点/整数角：
//
//	omega = kp * err + kd * d(rawErr)/dt   [°/s]
//	delta = clamp(omega * dt * sign, -maxStep, +maxStep)
//
// 连续时间速度型 PD 在接近中心时按比例减速，并用微分阻尼提前抵消相机/串口/舵机传输延迟。
// 因位置舵机本身无自由滑行惯性，微分项仅负责提前刹车至 0，不允许把同向误差反向推离目标。
func (a *gimbalAxis) trackErr(rawErr, err, dt, seenDt, kp, kd, maxStep, sign float64, minV, maxV int) (int, bool) {
	dFilt := a.deriv.update(rawErr, seenDt, 0.08, true)
	if err == 0 {
		return a.applyDelta(0, minV, maxV)
	}
	omega := err * kp
	if kd > 0 {
		omega += dFilt * kd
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
	return a.applyDelta(clamp(omega*dtEff*sign, -maxStep, maxStep), minV, maxV)
}

// Tracker 维护目标关联、三层防抖滤波、云台双轴浮点积分角、连续时间 PD 微分状态与姿态手势暂停态。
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
	pitch           gimbalAxis
	yaw             gimbalAxis
	gimbalHorizHyst deadzoneHysteresis
	gimbalVertHyst  deadzoneHysteresis

	// 转向 PD 微分状态（TrackChassis 对图像水平误差微分；TrackCascade 对云台偏角微分）
	turnDeriv       derivFilter
	chassisYawDeriv derivFilter

	// 三层防抖与外环滞回状态（与目标生命周期同步复位）
	boxFilter      boxOneEuro          // 选中框 (cx, cy, w, h) 自适应 One-Euro 滤波器
	horizHyst      deadzoneHysteresis  // 图像水平死区施密特滞回
	vertHyst       deadzoneHysteresis  // 图像垂直死区施密特滞回
	chassisYawHyst deadzoneHysteresis  // 串级外环云台偏角死区施密特滞回
	thSlew         throttleSlewLimiter // 油门连续时间斜率限幅（目标 0 立即旁路急停）

	// 17 点姿态手势暂停状态机（零值即非暂停、就绪态）
	gesturePaused   bool    // true 表示已暂停底盘跟随（云台仍追踪操作员，等待再次举手恢复）
	gestureHeldSec  float64 // 连续检测到举手过头顶的累计时长（秒）
	gestureClearSec float64 // 手放下后的连续时长（秒，抗单帧漏检与释放二次触发锁）
	gestureLatched  bool    // true 表示本轮举手已触发过切换，须放下手 ≥0.2s 后才允许再次切换

	// 丢目标/待机定时云台水平扫描状态机
	scanPhase      scanPhase // 当前扫描阶段（scanIdle 表示待机计时中）
	scanFirstDir   int       // 本轮扫描首侧逻辑方向：-1=左，+1=右（实际舵机角乘以 YawSign）
	scanSince      time.Time // 复用计时锚点：scanIdle 时记待机起点，端点停顿时记停顿起点
	scanDualTier   bool      // true 表示丢目标后立即触发的高/中双仰角主动扫描
	scanTier       int       // 0=第一层（双层时为高仰角，单层时为 ForwardPitch），1=双层第二轮中仰角
	lastTargetSide int       // 最近一次见到目标时的逻辑方位：-1=左，+1=右，0=未记录

	// 丢目标重捕（REACQUIRE）出画方向线索与锁存目标角
	lastTopClipped       bool
	lastHorizErr         float64
	lastExitVelCX        float64
	lastExitVelCY        float64
	reacquireInit        bool
	reacquireTargetPitch int
	reacquireTargetYaw   int
	reacquireScanDone    bool

	// 树莓派侧遥测融合防撞状态（方案 C1，仅在 SensorFeedback.Valid 时推进）
	irLastHitAt    time.Time
	irActive       bool
	sonarBlocked   bool
	lastFwdSonarMM float64
	lastFwdSonarAt time.Time
	hasFwdSonar    bool
	blockedSince   time.Time
}

// NewTracker 按参数 p 创建跟踪器，云台初始置于 ForwardPitch / ForwardYaw（按机械限位夹紧）。
func NewTracker(p Params) *Tracker {
	tr := &Tracker{p: p}
	tr.pitch.set(p.ForwardPitch, p.MinPitch, p.MaxPitch)
	tr.yaw.set(tr.forwardYaw(), p.MinYaw, p.MaxYaw)
	return tr
}

// SetPitch 将当前俯仰角直接同步到指定角度（按机械限位夹紧），供仿真/单元测试使用。
func (tr *Tracker) SetPitch(deg int) {
	tr.pitch.set(deg, tr.p.MinPitch, tr.p.MaxPitch)
}

// Paused 返回当前是否处于举手暂停态（底盘停转、云台保持追踪）。
func (tr *Tracker) Paused() bool { return tr.gesturePaused }

// SetPaused 手动设置或解除暂停态（同时清空手势计时、防连发锁、定时扫描状态与底盘转向微分记忆）。
func (tr *Tracker) SetPaused(paused bool) {
	tr.gesturePaused = paused
	tr.resetGestureTimers()
	tr.resetScanState()
	if paused {
		tr.resetChassisMemory()
	}
}

// UpdateParams 在线热更新跟踪参数，保留当前目标锁定、滤波状态与云台积分角度。
// 仅当跟踪模式（YawEnabled / ChassisFollowEnabled）切换时重置微分与滞回记忆，避免切模式瞬间微分冲击。
func (tr *Tracker) UpdateParams(p Params) {
	modeChanged := tr.p.YawEnabled != p.YawEnabled || tr.p.ChassisFollowEnabled != p.ChassisFollowEnabled
	tr.p = p
	tr.pitch.clampTo(p.MinPitch, p.MaxPitch)
	tr.yaw.clampTo(p.MinYaw, p.MaxYaw)
	if modeChanged {
		tr.resetControlMemory()
		// 清理 HOLD 期可能被重放的旧模式底盘指令与 Yaw 标志
		if !p.ChassisFollowEnabled {
			tr.last.Throttle = 0
			tr.last.Turn = 0
			tr.thSlew.resetToZero()
		}
		tr.last.YawSet = p.YawEnabled
		tr.last.Yaw = tr.yaw.angle
	}
	if !p.YawEnabled || p.ScanInterval <= 0 {
		tr.resetScanState()
	}
}

// Update 根据这一拍的检测框计算油门、转向与云台目标角（纯视觉兼容入口）。
func (tr *Tracker) Update(now time.Time, boxes []Box) Command {
	cmd, _ := tr.UpdateWithSensors(now, boxes, SensorFeedback{})
	return cmd
}

// UpdateDebug 与 Update 计算完全相同的控制指令，同时返回本拍内部决策快照 Decision（纯视觉兼容入口）。
func (tr *Tracker) UpdateDebug(now time.Time, boxes []Box) (Command, Decision) {
	return tr.UpdateWithSensors(now, boxes, SensorFeedback{})
}

// UpdateWithSensors 融合视觉检测框与可选下位机传感器反馈（超声/前向 IR/转向模式）计算控制指令与决策快照。
// 当 fb.Valid == false 时，行为与纯视觉 UpdateDebug 完全一致。
func (tr *Tracker) UpdateWithSensors(now time.Time, boxes []Box, fb SensorFeedback) (Command, Decision) {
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
		return tr.lost(now, dt, fb)
	}
	tr.resetScanState()
	tr.reacquireInit = false
	tr.reacquireScanDone = false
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
		// 单目标瞬失 IoU 但中心大幅跳变（如一帧内旧人离开新人入画）同样视作目标切换，避免残留微分尖峰与手势计时。
		jumped := false
		if !locked && tr.hasBox && tr.seen && p.FrameW > 0 && p.FrameH > 0 {
			oldCX, oldCY := tr.lastBox.X+tr.lastBox.W/2, tr.lastBox.Y+tr.lastBox.H/2
			newCX, newCY := b.X+b.W/2, b.Y+b.H/2
			if math.Hypot((newCX-oldCX)/p.FrameW, (newCY-oldCY)/p.FrameH) > 0.35 {
				jumped = true
			}
		}
		if (!locked && (qualified > 1 || jumped)) || timedOut {
			tr.resetControlMemory()
			tr.resetGestureTimers()
			if timedOut {
				tr.thSlew.resetToZero()
			}
		}
	}

	// 原始框 b 留在 lastBox 供下拍 IoU 关联，平滑框 filteredBox 驱动全部控制律。
	filteredBox := tr.boxFilter.filter(b, seenDt, p.FrameW, p.FrameH, p.BoxFilterMinCutoff, p.BoxFilterBeta, p.BoxFilterDCutoff)
	cmd, dec := tr.commandFor(now, b, filteredBox, idx, locked, dt, seenDt, fb)
	dec.VelCX = tr.velCX
	dec.HasPredBox = hasPred
	if hasPred {
		dec.PredBox = predBox
	}
	cmd.Seen = true
	tr.last = cmd
	tr.lastBox = b
	tr.hasBox = true
	tr.lastTopClipped = dec.TopClipped
	tr.lastHorizErr = horizontalRawErr(p, filteredBox)
	tr.lastExitVelCX = tr.velCX
	tr.lastExitVelCY = tr.velCY
	if !tr.seen || !now.Before(tr.lastSeen) {
		tr.lastSeen = now
	}
	tr.seen = true
	return cmd, dec
}

func (tr *Tracker) resetControlMemory() {
	tr.turnDeriv.reset()
	tr.chassisYawDeriv.reset()
	tr.pitch.deriv.reset()
	tr.yaw.deriv.reset()
	tr.boxFilter.reset()
	tr.horizHyst.reset()
	tr.vertHyst.reset()
	tr.gimbalHorizHyst.reset()
	tr.gimbalVertHyst.reset()
	tr.chassisYawHyst.reset()
}

func (tr *Tracker) resetChassisMemory() {
	tr.thSlew.resetToZero()
	tr.turnDeriv.reset()
	tr.chassisYawDeriv.reset()
	tr.chassisYawHyst.reset()
}

func (tr *Tracker) resetGestureTimers() {
	tr.gestureHeldSec = 0
	tr.gestureClearSec = 0
	tr.gestureLatched = false
}

func (tr *Tracker) resetScanState() {
	tr.scanPhase = scanIdle
	tr.scanFirstDir = 0
	tr.scanSince = time.Time{}
	tr.scanDualTier = false
	tr.scanTier = 0
}

// updateGesturePause 推进 17 点姿态“举手过头顶 0.5s”暂停/恢复切换状态机。
// 仅在 GesturePauseEnabled==true 且检测到 17 点关键点时更新计时，默认关闭防室内日常动作误锁。
func (tr *Tracker) updateGesturePause(rawB Box, seenDt float64) bool {
	if !tr.p.GesturePauseEnabled || len(rawB.Keypoints) != 17 {
		tr.resetGestureTimers()
		return tr.gesturePaused
	}
	stepDt := 0.0
	if seenDt >= 0.005 && seenDt <= 0.5 {
		stepDt = seenDt
	}
	if isHandRaised(rawB) {
		tr.gestureClearSec = 0
		if !tr.gestureLatched {
			tr.gestureHeldSec += stepDt
			if tr.gestureHeldSec >= gestureHoldSec {
				tr.gesturePaused = !tr.gesturePaused
				tr.gestureLatched = true
				tr.gestureHeldSec = 0
			}
		}
	} else {
		tr.gestureClearSec += stepDt
		if tr.gestureClearSec >= gestureReleaseSec {
			tr.gestureHeldSec = 0
			tr.gestureLatched = false
		}
	}
	return tr.gesturePaused
}

// updateSensorSafety 融合前向 IR、正前窗口超声（900mm 减速 / 500mm 软刹 / 660mm 滞回 + 500ms 丢回波防穿透）
// 与固件 FLAG_OBSTACLE 状态，返回受阻原因、速度缩放因子 [0,1] 及本拍正前超声有效读数。
func (tr *Tracker) updateSensorSafety(now time.Time, fb SensorFeedback) (blockReason string, sonarScale, fwdSonarMM float64, hasFwdSonar bool) {
	sonarScale = 1.0
	if !fb.Valid {
		return "", 1.0, 0, false
	}
	p := tr.p

	// 1. 前向 IR 立即禁前进 + 释放防抖
	if fb.IRLeft || fb.IRRight {
		tr.irLastHitAt = now
		tr.irActive = true
	} else if tr.irActive {
		if now.Before(tr.irLastHitAt) {
			tr.irLastHitAt = now
		} else if now.Sub(tr.irLastHitAt) >= p.IRReleaseDebounce {
			tr.irActive = false
		}
	}

	// 2. 正前窗口校验（默认 [80°, 100°] 或 ANGLE_INVALID），兼容未来 ch1 声呐左右扫描不误刹
	halfDeg := p.SonarForwardHalfDeg
	if halfDeg <= 0 {
		halfDeg = 10
	}
	sonarForward := !fb.SonarDegValid || (int(fb.SonarDeg) >= 90-halfDeg && int(fb.SonarDeg) <= 90+halfDeg)
	sonarDropHold := false
	if sonarForward {
		if fb.SonarValid {
			d := float64(fb.SonarMM)
			tr.lastFwdSonarMM = d
			tr.lastFwdSonarAt = now
			tr.hasFwdSonar = true
			fwdSonarMM = d
			hasFwdSonar = true
			if p.SonarStopDistMM > 0 && d <= p.SonarStopDistMM {
				tr.sonarBlocked = true
			} else if d >= p.SonarReleaseDistMM {
				tr.sonarBlocked = false
			}
			if !tr.sonarBlocked && p.SonarSlowDistMM > p.SonarStopDistMM && d < p.SonarSlowDistMM {
				sonarScale = clamp((d-p.SonarStopDistMM)/(p.SonarSlowDistMM-p.SonarStopDistMM), 0, 1)
			}
		} else {
			dropThresh := p.SonarReleaseDistMM
			if dropThresh <= 0 {
				dropThresh = p.SonarStopDistMM + 160
			}
			if tr.hasFwdSonar && tr.lastFwdSonarMM < dropThresh && !now.Before(tr.lastFwdSonarAt) && now.Sub(tr.lastFwdSonarAt) < p.SonarDropHold {
				sonarDropHold = true
			} else {
				tr.sonarBlocked = false
			}
		}
	}

	switch {
	case tr.irActive:
		return "ir", 0, fwdSonarMM, hasFwdSonar
	case sonarForward && (tr.sonarBlocked || sonarDropHold):
		return "sonar", 0, fwdSonarMM, hasFwdSonar
	case fb.FWObstacle:
		return "fw_gate", 0, fwdSonarMM, hasFwdSonar
	default:
		return "", sonarScale, fwdSonarMM, hasFwdSonar
	}
}

// lost 处理这一拍没有合格目标：
//   - 未见目标（IDLE）：居中待机，启用二维云台定时扫描时每满 ScanInterval 扫一轮；
//   - < LostAfter（500ms）：沿用上一拍指令跨过瞬时漏检（仍受传感安全禁前进约束）；
//   - LostAfter..+ReacquireDuration（0.5s..3.0s，REACQUIRE）：不归中，云台沿上沿/侧沿出画方向定向抬头/侧探；
//     默认方案 D2 车体静止，开启 ReacquireTurnEnabled（方案 D1）时允许最多 1.2s 低速原地转向；
//   - >= 3.0s：有水平云台且开启扫描时立即启动高/中双仰角主动扫描，扫完未果才 RETURN 回中并进入 ScanInterval 周期待机。
func (tr *Tracker) lost(now time.Time, dt float64, fb SensorFeedback) (Command, Decision) {
	p := tr.p
	blockReason, _, fwdSonarMM, hasFwdSonar := tr.updateSensorSafety(now, fb)
	tr.blockedSince = time.Time{}

	dec := Decision{
		State:         "IDLE",
		Mode:          p.TrackMode(),
		SelectedIndex: -1,
		YawOffsetDeg:  tr.currentYawOffsetDeg(),
	}
	if hasFwdSonar {
		dec.EffectiveDistMM = fwdSonarMM
	}
	gimbalCmd := func() Command {
		return Command{PitchSet: true, Pitch: tr.pitch.angle, YawSet: p.YawEnabled, Yaw: tr.yaw.angle}
	}
	finish := func(cmd Command, state string) (Command, Decision) {
		dec.State = state
		if tr.gesturePaused {
			cmd.Throttle, cmd.Turn, dec.State = 0, 0, "PAUSED"
		}
		return cmd, dec
	}
	tryScan := func() (Command, Decision, bool) {
		if tr.gesturePaused {
			tr.resetScanState()
			return Command{}, Decision{}, false
		}
		scanning, sPitch, sYaw := tr.stepIdleScan(now, dt)
		if !scanning {
			return Command{}, Decision{}, false
		}
		dec.PitchMoved = dec.PitchMoved || sPitch
		dec.YawMoved = dec.YawMoved || sYaw
		dec.YawOffsetDeg = tr.currentYawOffsetDeg()
		cmd, d := finish(gimbalCmd(), "SCAN")
		return cmd, d, true
	}

	if !tr.seen {
		tr.thSlew.resetToZero()
		if cmd, d, ok := tryScan(); ok {
			return cmd, d
		}
		return finish(gimbalCmd(), "IDLE")
	}
	since := now.Sub(tr.lastSeen)
	// 时间戳回跳（since < 0）按超时安全停车处理，绝不锁死在 HOLD 持续重放旧油门。
	if since >= 0 && since < p.LostAfter {
		prev := tr.last
		prev.Seen = false
		if blockReason != "" && prev.Throttle > 0 {
			prev.Throttle = 0
			if p.MaxSpotTurn > 0 {
				prev.Turn = int8(clamp(float64(prev.Turn), float64(-p.MaxSpotTurn), float64(p.MaxSpotTurn)))
			}
		}
		return finish(prev, "HOLD")
	}

	// 超过 LostAfter 解除旧目标关联与滤波记忆，但保留 gesturePaused（防止暂停后操作员离开被路人误唤醒）。
	tr.hasBox, tr.hasVel = false, false
	tr.resetGestureTimers()
	tr.resetControlMemory()
	tr.thSlew.resetToZero()

	reacquireDur := p.ReacquireDuration
	useReacquire := reacquireDur > 0 && !tr.gesturePaused
	if !useReacquire {
		reacquireDur = p.PitchHold
	}
	if since >= 0 && since < p.LostAfter+reacquireDur {
		tr.resetScanState()
		if !useReacquire {
			return finish(gimbalCmd(), "HOLD")
		}
		if !tr.reacquireInit {
			tr.reacquireInit = true
			tr.reacquireTargetPitch = tr.pitch.angle
			tr.reacquireTargetYaw = tr.yaw.angle
			// 上沿出画或明显向上移动（起身）：按 PitchSign 严格向抬头方向移动（PitchSign=+1 时角度减小）。
			if tr.lastTopClipped || tr.lastExitVelCY < -0.15*p.FrameH {
				tr.reacquireTargetPitch = clampDeg(tr.pitch.angle-int(math.Round(reacquirePitchUpDeg*tr.pitchSign())), p.MinPitch, p.MaxPitch)
			}
			if p.YawEnabled {
				exitSide := 0
				if tr.lastHorizErr > 0.35 || tr.lastExitVelCX > 0.25*p.FrameW {
					exitSide = 1
				} else if tr.lastHorizErr < -0.35 || tr.lastExitVelCX < -0.25*p.FrameW {
					exitSide = -1
				}
				if exitSide != 0 {
					tr.reacquireTargetYaw = clampDeg(tr.yaw.angle+int(math.Round(float64(exitSide)*tr.yawSign()*reacquireYawProbeDeg)), p.MinYaw, p.MaxYaw)
				}
			}
		}
		dec.PitchMoved = tr.pitch.stepToward(tr.reacquireTargetPitch, axisMaxDeltaForDt(p.PitchStep, 1, p.PitchMaxDegPerSec, 8, dt), p.MinPitch, p.MaxPitch)
		if p.YawEnabled {
			dec.YawMoved = tr.yaw.stepToward(tr.reacquireTargetYaw, axisMaxDeltaForDt(p.YawStep, 3, p.YawMaxDegPerSec, 12, dt), p.MinYaw, p.MaxYaw)
		}
		dec.YawOffsetDeg = tr.currentYawOffsetDeg()
		cmd := gimbalCmd()
		// 方案 D2 默认车体静止；开启 ReacquireTurnEnabled（方案 D1）时限幅原地转向最多 1.2s。
		if p.ReacquireTurnEnabled && p.ChassisFollowEnabled && tr.lastTargetSide != 0 && since-p.LostAfter <= reacquireTurnMaxDur {
			turnMag := int8(reacquireTurnSpeed)
			if p.MaxSpotTurn > 0 && turnMag > p.MaxSpotTurn {
				turnMag = p.MaxSpotTurn
			}
			if p.MaxTurn > 0 && turnMag > p.MaxTurn {
				turnMag = p.MaxTurn
			}
			cmd.Turn = int8(tr.lastTargetSide) * turnMag
		}
		return finish(cmd, "REACQUIRE")
	}

	if tr.scanPhase != scanIdle {
		if cmd, d, ok := tryScan(); ok {
			return cmd, d
		}
	}
	// 超过 3.0s（LostAfter+ReacquireDuration）仍未找回：不等 10s，立即启动高/中双仰角主动扫描。
	if useReacquire && since >= 0 && !tr.reacquireScanDone && p.YawEnabled && p.ScanInterval > 0 && !tr.gesturePaused {
		tr.reacquireScanDone = true
		tr.scanDualTier = true
		tr.scanTier = 0
		tr.scanFirstDir = -1
		if tr.lastTargetSide != 0 {
			tr.scanFirstDir, tr.lastTargetSide = tr.lastTargetSide, 0
		}
		tr.scanPhase = scanToFirst
		if cmd, d, ok := tryScan(); ok {
			return cmd, d
		}
	}

	pitchTarget := clampDeg(p.ForwardPitch, p.MinPitch, p.MaxPitch)
	yawTarget := clampDeg(tr.forwardYaw(), p.MinYaw, p.MaxYaw)
	dec.PitchMoved = tr.pitch.stepToward(pitchTarget, axisMaxDeltaForDt(p.PitchStep, 1, p.PitchMaxDegPerSec, 8, dt), p.MinPitch, p.MaxPitch)
	if p.YawEnabled {
		dec.YawMoved = tr.yaw.stepToward(yawTarget, axisMaxDeltaForDt(p.YawStep, 3, p.YawMaxDegPerSec, 12, dt), p.MinYaw, p.MaxYaw)
	}
	dec.YawOffsetDeg = tr.currentYawOffsetDeg()

	centered := math.Abs(tr.pitch.angleF-float64(pitchTarget)) <= 1e-6 &&
		(!p.YawEnabled || math.Abs(tr.yaw.angleF-float64(yawTarget)) <= 1e-6)
	if centered {
		if cmd, d, ok := tryScan(); ok {
			return cmd, d
		}
	}
	return finish(gimbalCmd(), "RETURN")
}

func clampDeg(deg, minV, maxV int) int {
	lo, hi := servoBounds(minV, maxV)
	return int(math.Round(clamp(float64(deg), lo, hi)))
}

// stepIdleScan 推进无目标中位待机时的定时云台水平扫描：
// 中位待机满 ScanInterval -> 首侧端点（停顿 ScanDwell）-> 对侧端点（停顿 ScanDwell）-> 回中并重新计时。
func (tr *Tracker) stepIdleScan(now time.Time, dt float64) (scanning, pitchMoved, yawMoved bool) {
	p := tr.p
	if !p.YawEnabled || p.ScanInterval <= 0 || tr.gesturePaused {
		tr.resetScanState()
		return false, false, false
	}
	if tr.scanPhase == scanIdle {
		if tr.scanSince.IsZero() || now.Before(tr.scanSince) {
			tr.scanSince = now
			return false, false, false
		}
		if now.Sub(tr.scanSince) < p.ScanInterval {
			return false, false, false
		}
		tr.scanFirstDir = -1
		if tr.lastTargetSide != 0 {
			tr.scanFirstDir, tr.lastTargetSide = tr.lastTargetSide, 0
		}
		tr.scanPhase = scanToFirst
	}

	center := clampDeg(tr.forwardYaw(), p.MinYaw, p.MaxYaw)
	halfRange := p.ScanHalfRangeDeg
	if halfRange <= 0 {
		halfRange = defaultScanHalfRangeDeg
	}
	dir := tr.scanFirstDir
	if dir == 0 {
		dir = -1
	}
	offset := int(math.Round(float64(dir) * tr.yawSign() * float64(halfRange)))
	first := clampDeg(center+offset, p.MinYaw, p.MaxYaw)
	second := clampDeg(center-offset, p.MinYaw, p.MaxYaw)
	if first == center && second == center {
		tr.resetScanState()
		tr.scanSince = now
		return false, false, false
	}

	if tr.scanPhase == scanDwellFirst || tr.scanPhase == scanDwellSecond {
		if tr.scanSince.IsZero() || now.Before(tr.scanSince) {
			tr.scanSince = now
		}
		if p.ScanDwell > 0 && now.Sub(tr.scanSince) < p.ScanDwell {
			return true, false, false
		}
		if tr.scanPhase == scanDwellFirst {
			if tr.scanDualTier && tr.scanTier == 1 {
				tr.scanPhase = scanToCenter
			} else if second != center {
				tr.scanPhase = scanToSecond
			} else {
				tr.scanPhase = scanToCenter
			}
		} else if tr.scanDualTier && tr.scanTier == 0 {
			// 高仰角轮扫完两侧端点后，切换至中仰角从对侧反扫回首侧，再回中。
			tr.scanTier = 1
			tr.scanPhase = scanToFirst
		} else {
			tr.scanPhase = scanToCenter
		}
	}
	if tr.scanPhase == scanToFirst && first == center {
		if tr.scanDualTier && tr.scanTier == 1 {
			tr.scanPhase = scanToCenter
		} else {
			tr.scanPhase = scanToSecond
		}
	}
	if tr.scanPhase == scanToSecond && second == center {
		tr.scanPhase = scanToCenter
	}

	targetYaw := center
	if tr.scanPhase == scanToFirst {
		targetYaw = first
	} else if tr.scanPhase == scanToSecond {
		targetYaw = second
	}

	pitchTarget := clampDeg(p.ForwardPitch, p.MinPitch, p.MaxPitch)
	if tr.scanDualTier {
		if tr.scanTier == 0 {
			// 高仰角（找站立人）：严格按 PitchSign 向抬头方向偏移（PitchSign=+1 时 65°->55°）。
			pitchTarget = clampDeg(p.ForwardPitch-int(math.Round(scanHighPitchUpDeg*tr.pitchSign())), p.MinPitch, p.MaxPitch)
		} else {
			// 中仰角（找坐姿/普通高度人）：相对 ForwardPitch 略微下压（PitchSign=+1 时 65°->70°）。
			pitchTarget = clampDeg(p.ForwardPitch+int(math.Round(scanMidPitchDownDeg*tr.pitchSign())), p.MinPitch, p.MaxPitch)
		}
	}
	pitchMoved = tr.pitch.stepToward(pitchTarget, axisMaxDeltaForDt(p.PitchStep, 1, p.PitchMaxDegPerSec, 8, dt), p.MinPitch, p.MaxPitch)
	scanSpeed := p.ScanDegPerSec
	if scanSpeed <= 0 {
		scanSpeed = defaultScanDegPerSec
	}
	if p.YawMaxDegPerSec > 0 && scanSpeed > p.YawMaxDegPerSec {
		scanSpeed = p.YawMaxDegPerSec
	}
	yawMoved = tr.yaw.stepToward(targetYaw, axisMaxDeltaForDt(2, 2, scanSpeed, 12, dt), p.MinYaw, p.MaxYaw)

	if math.Abs(tr.yaw.angleF-float64(targetYaw)) <= 1e-6 {
		switch tr.scanPhase {
		case scanToFirst:
			if p.ScanDwell > 0 {
				tr.scanPhase, tr.scanSince = scanDwellFirst, now
			} else if tr.scanDualTier && tr.scanTier == 1 {
				tr.scanPhase = scanToCenter
			} else if second != center {
				tr.scanPhase = scanToSecond
			} else {
				tr.scanPhase = scanToCenter
			}
		case scanToSecond:
			if p.ScanDwell > 0 {
				tr.scanPhase, tr.scanSince = scanDwellSecond, now
			} else if tr.scanDualTier && tr.scanTier == 0 {
				tr.scanTier = 1
				tr.scanPhase = scanToFirst
			} else {
				tr.scanPhase = scanToCenter
			}
		case scanToCenter:
			tr.resetScanState()
			tr.scanSince = now
		}
	}
	return true, pitchMoved, yawMoved
}

// commandFor 基于平滑目标框 b（原始观测框 rawB）与可选传感反馈 fb 按三种模式分别计算云台与底盘输出。
func (tr *Tracker) commandFor(now time.Time, rawB, b Box, idx int, locked bool, dt, seenDt float64, fb SensorFeedback) (Command, Decision) {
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

	// 1. 云台俯仰（所有模式通用，连续时间角速度 PD；手势暂停/受阻期间仍保持注视目标）
	pitchSign := tr.pitchSign()
	pitchStep := axisMaxDeltaForDt(p.PitchStep, 1, p.PitchMaxDegPerSec, 8, dt)
	pitch, pitchMoved := tr.pitch.trackErr(rawVErr, gVErr, dt, seenDt, p.PitchGain, p.PitchKd, pitchStep, pitchSign, p.MinPitch, p.MaxPitch)

	// 2. 云台水平（TrackGimbal / TrackCascade 启用快内环，连续时间角速度 PD）
	yaw := tr.yaw.angle
	yawMoved := false
	if p.YawEnabled {
		yawGain := p.YawGain
		if yawGain <= 0 {
			yawGain = 36
		}
		yawStep := axisMaxDeltaForDt(p.YawStep, 3, p.YawMaxDegPerSec, 12, dt)
		yaw, yawMoved = tr.yaw.trackErr(rawErr, gHErr, dt, seenDt, yawGain, p.YawKd, yawStep, tr.yawSign(), p.MinYaw, p.MaxYaw)
	}
	yawOffsetDeg := tr.currentYawOffsetDeg()
	// 记录目标相对车头的逻辑方位（右为正，左为负），供丢目标后重捕与主动扫描优先朝消失侧寻人。
	if lastBearingDeg := yawOffsetDeg + rawErr*approxHalfHFOVDeg; lastBearingDeg > 1.0 {
		tr.lastTargetSide = 1
	} else if lastBearingDeg < -1.0 {
		tr.lastTargetSide = -1
	}

	// 3. 单目物理估距（统一读取 Params.VFOVDeg：优先 5 点瞳距 / 17 点双肩宽；无关键点裁切/坐姿切躯干宽代理）
	hRatio := b.H / p.FrameH
	effHRatio := hRatio
	cy := b.Y + b.H/2
	dp, okP := pitchDistanceMMWithCenterY(p, pitch, cy)
	db, okB := boxDistanceMM(p, b.H)
	bottomClipped := (rawB.Y+rawB.H >= p.FrameH*0.96) || (b.Y+b.H >= p.FrameH*0.96)
	topClipped := (rawB.Y <= p.FrameH*0.04) || (b.Y <= p.FrameH*0.04)
	if kpDist, kpHRatio, kpOK := keypointDistanceMM(p, rawB); kpOK {
		if len(rawB.Keypoints) == 5 {
			// 5 点正面人脸瞳距直接替代易受帽檐/刘海/口罩影响的脸框高比
			db = kpDist
			okB = true
			effHRatio = kpHRatio
		} else {
			// 17 点人体双肩宽：半身裁切/坐姿直接采用双肩测距，未裁切取 min(肩宽距, 框高距) 防近距误加速
			if !okB || bottomClipped || topClipped || kpDist < db {
				db = kpDist
				okB = true
			}
			if kpHRatio > effHRatio {
				effHRatio = kpHRatio
			}
		}
	} else if p.TorsoWidthMM > 0 && (bottomClipped || topClipped || (b.H > 0 && b.W >= 0.55*b.H)) {
		if dw, okW := widthProxyDistanceMM(p, b.W); okW && (!okB || dw < db) {
			db = dw
			okB = true
		}
	}
	disagree := okP && okB && db > 0 && math.Abs(dp-db)/db > p.DisagreeRatio

	// 4. 树莓派侧遥测融合防撞（方案 C1：IR 立即禁前进 / 900mm 减速 / 500mm 软刹 / 660mm 滞回 / 500ms 丢回波防穿透）
	blockReason, sonarScale, fwdSonarMM, hasFwdSonar := tr.updateSensorSafety(now, fb)
	effDistMM := 0.0
	if okB {
		effDistMM = db
	}
	if hasFwdSonar && fwdSonarMM > 0 && (effDistMM <= 0 || fwdSonarMM < effDistMM) {
		effDistMM = fwdSonarMM
	}

	baseThrottle := func() int8 {
		if p.StopDistMM > 0 && p.CruiseDistMM > p.StopDistMM && okB {
			return throttleFromDistance(p, db)
		}
		return throttleFromHeight(p, effHRatio)
	}

	// AK 优先转向策略：默认按阿克曼参数；当遥测明确上报 AR（SteerAckermann==false）时自动回落温和差速阈值。
	isAK := !fb.Valid || !fb.HasSteerMode || fb.SteerAckermann
	turnOnlyYaw := p.ChassisTurnOnlyYawDeg
	if !isAK && turnOnlyYaw > 35 {
		turnOnlyYaw = 35
	}
	maxTurn := p.MaxTurn
	if !isAK && maxTurn > 55 {
		maxTurn = 55
	}
	clampSpotTurn := func(t int8) int8 {
		if p.MaxSpotTurn > 0 {
			return int8(clamp(float64(t), float64(-p.MaxSpotTurn), float64(p.MaxSpotTurn)))
		}
		return t
	}

	// 5. 底盘转向与油门（先检查手势暂停，再按工作模式分流并叠加传感安全门控）
	var turn int8
	var turnP, turnD float64
	var th int8
	var chassisYawErrDeg float64
	state := "TRACK"
	decBlockReason := ""

	if tr.updateGesturePause(rawB, seenDt) {
		// 暂停期间持续清零底盘斜率与转向微分/滞回记忆，防止恢复瞬间用暂停前的旧误差算出巨大微分冲击。
		tr.resetChassisMemory()
		turn = 0
		th = 0
		state = "PAUSED"
	} else {
		switch mode {
		case TrackGimbal:
			// 纯二维云台模式：底盘保持静止，仅双轴云台追踪居中。
			tr.thSlew.resetToZero()
			turn = 0
			th = 0

		case TrackCascade:
			// 串级双环模式：底盘外环追云台相对车头偏角 yawOffsetDeg，而非直接追图像误差 horizErr。
			turn, chassisYawErrDeg = tr.cascadeChassisTurn(yawOffsetDeg, seenDt, maxTurn)
			thRaw := baseThrottle()
			// 大偏角安全策略：AK 模式下 8°..55° 保持 MinMoveThrottle 维持前轮真实打舵，>=55° 切零油门原地转正。
			thRaw = scaleThrottleForYaw(p, thRaw, yawOffsetDeg, turnOnlyYaw, isAK)
			if chassisYawErrDeg == 0 && gVErr == 0 && gHErr == 0 && !pitchMoved && !yawMoved && math.Abs(yawOffsetDeg) < 10.0 &&
				!bottomClipped && !topClipped && disagree {
				thRaw = 0
				state = "VETO"
			}
			if blockReason != "" {
				thRaw = 0
				state = "BLOCKED"
				decBlockReason = blockReason
			} else if sonarScale < 1.0 && thRaw > 0 {
				thRaw = int8(clamp(math.Round(float64(thRaw)*sonarScale), 0, float64(p.MaxThrottle)))
			}
			th = tr.thSlew.apply(thRaw, dt, p.ThrottleMaxAccelPerSec, p.ThrottleMaxDecelPerSec, p.MaxThrottle)
			if th == 0 {
				turn = clampSpotTurn(turn)
			}

		default: // TrackChassis（经典单轴俯仰 + 底盘直接追 horizErr）
			turn, turnP, turnD = tr.directChassisTurn(rawErr, err, seenDt, maxTurn)
			thRaw := baseThrottle()
			if err == 0 && gVErr == 0 && !pitchMoved && !bottomClipped && !topClipped && disagree {
				thRaw = 0
				state = "VETO"
			}
			if blockReason != "" {
				thRaw = 0
				state = "BLOCKED"
				decBlockReason = blockReason
			} else if sonarScale < 1.0 && thRaw > 0 {
				thRaw = int8(clamp(math.Round(float64(thRaw)*sonarScale), 0, float64(p.MaxThrottle)))
			}
			th = tr.thSlew.apply(thRaw, dt, p.ThrottleMaxAccelPerSec, p.ThrottleMaxDecelPerSec, p.MaxThrottle)
			if th == 0 {
				turn = clampSpotTurn(turn)
			}
		}
	}

	var blockedDur time.Duration
	if state == "BLOCKED" {
		if tr.blockedSince.IsZero() || now.Before(tr.blockedSince) {
			tr.blockedSince = now
		}
		blockedDur = now.Sub(tr.blockedSince)
	} else {
		tr.blockedSince = time.Time{}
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
		HeightRatio:      effHRatio,
		BoxDistMM:        db,
		PitchDistMM:      dp,
		EffectiveDistMM:  effDistMM,
		DistDisagree:     disagree,
		BottomClipped:    bottomClipped,
		TopClipped:       topClipped,
		PitchMoved:       pitchMoved,
		YawMoved:         yawMoved,
		YawOffsetDeg:     yawOffsetDeg,
		ChassisYawErrDeg: chassisYawErrDeg,
		TurnP:            turnP,
		TurnD:            turnD,
		BlockReason:      decBlockReason,
		BlockedDuration:  blockedDur,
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
func (tr *Tracker) directChassisTurn(rawErr, err, seenDt float64, maxTurn int8) (int8, float64, float64) {
	p := tr.p
	dFilt := tr.turnDeriv.update(rawErr, seenDt, 0.10, p.TurnKd > 0)
	if err == 0 {
		return 0, 0, 0
	}
	pTerm := err * p.TurnGain
	dTerm := 0.0
	if p.TurnKd > 0 {
		dTerm = dFilt * p.TurnKd
	}
	turnRaw := pTerm + dTerm
	return int8(clamp(math.Round(turnRaw), float64(-maxTurn), float64(maxTurn))), pTerm, dTerm
}

// cascadeChassisTurn 计算串级外环（TrackCascade）底盘转向：
// 以云台相对车头的偏角 yawOffsetDeg（右为正）为误差，经施密特滞回死区与连续时间 PD 输出转向。
func (tr *Tracker) cascadeChassisTurn(yawOffsetDeg, seenDt float64, maxTurn int8) (turn int8, activeDeg float64) {
	p := tr.p
	activeDeg = tr.chassisYawHyst.apply(yawOffsetDeg, p.ChassisYawDeadzoneDeg, p.DeadzoneHysteresis)
	dFilt := tr.chassisYawDeriv.update(yawOffsetDeg, seenDt, 0.12, p.ChassisYawKd > 0)
	if activeDeg == 0 {
		return 0, 0
	}
	dTerm := 0.0
	if p.ChassisYawKd > 0 {
		dTerm = dFilt * p.ChassisYawKd
	}
	gain := p.ChassisYawGain
	if gain <= 0 {
		gain = 2.8
	}
	turnRaw := activeDeg*gain + dTerm
	return int8(clamp(math.Round(turnRaw), float64(-maxTurn), float64(maxTurn))), activeDeg
}

// scaleThrottleForYaw 在串级模式下按云台偏角对前进油门做安全衰减：
//   - turnOnlyYaw > 0 且 |yawOffsetDeg| >= turnOnlyYaw：油门置 0 先原地转正；
//   - 中等偏角按 cos(yawOffsetDeg) 衰减；AK 模式下保底 MinMoveThrottle，防止跌到 0 触发固件自动切 AR 原地差速。
func scaleThrottleForYaw(p Params, th int8, yawOffsetDeg, turnOnlyYaw float64, isAK bool) int8 {
	if th <= 0 {
		return 0
	}
	absYaw := math.Abs(yawOffsetDeg)
	if turnOnlyYaw > 0 && absYaw >= turnOnlyYaw {
		return 0
	}
	if absYaw <= p.ChassisYawDeadzoneDeg {
		return th
	}
	cosScale := math.Cos(absYaw * math.Pi / 180)
	if cosScale <= 0 {
		return 0
	}
	scaled := math.Round(float64(th) * cosScale)
	if isAK && p.MinMoveThrottle > 0 {
		floor := float64(p.MinMoveThrottle)
		if floor > float64(th) {
			floor = float64(th)
		}
		if scaled < floor {
			scaled = floor
		}
	} else if turnOnlyYaw <= 0 && scaled < 1 {
		scaled = 1
	}
	return int8(clamp(scaled, 0, float64(p.MaxThrottle)))
}

// ---- 云台水平（Yaw）/俯仰（Pitch）基准与偏角辅助 ----

func (tr *Tracker) pitchSign() float64 {
	if tr.p.PitchSign == 0 {
		return 1
	}
	return tr.p.PitchSign
}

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
	return (tr.yaw.angleF - float64(tr.forwardYaw())) * tr.yawSign()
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
