package follow

import (
	"math"
	"time"

	"github.com/zombie-k/tinygo/vision/detect"
)

const (
	gestureHoldSec       = 0.50
	gestureReleaseSec    = 0.20
	approxHalfHFOVDeg    = 22.0
	reacquirePitchUpDeg  = 20.0
	reacquireYawProbeDeg = 25.0
	reacquireTurnMaxDur  = 1200 * time.Millisecond
	reacquireTurnSpeed   = 32
)

// gimbalAxis 封装单轴云台（Pitch / Yaw）的浮点积分角、整数下发角与连续时间微分状态。
type gimbalAxis struct {
	angle  int
	angleF float64
	deriv  derivFilter
}

func servoBounds(minV, maxV int) (lo, hi float64) {
	lo, hi = float64(minV), float64(maxV)
	if hi <= 0 {
		hi = 180
	}
	lo = max(0, lo)
	hi = min(180, hi)
	if lo > hi {
		return 0, 180
	}
	return lo, hi
}

func clampDeg(deg, minV, maxV int) int {
	lo, hi := servoBounds(minV, maxV)
	return int(math.Round(clamp(float64(deg), lo, hi)))
}

func axisMaxDeltaForDt(stepCfg int, defaultBase, maxDegPerSec, maxCapFloor, dt float64) float64 {
	base := max(float64(stepCfg), defaultBase)
	if maxDegPerSec <= 0 || dt < 0.005 || dt > 0.5 {
		return base
	}
	return min(maxDegPerSec*dt, max(base, maxCapFloor))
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
	if step <= 0 {
		step = 1
	}
	_, moved := a.applyDelta(clamp(float64(target)-a.angleF, -step, step), minV, maxV)
	return moved
}

func (a *gimbalAxis) trackErr(rawErr, err, dt, seenDt, kp, kd, maxStep, sign float64, minV, maxV int) (int, bool) {
	dFilt := a.deriv.update(rawErr, seenDt, 0.08, true)
	if err == 0 {
		return a.applyDelta(0, minV, maxV)
	}
	omega := err * kp
	if kd > 0 {
		omega += dFilt * kd
	}
	if (err > 0 && omega < 0) || (err < 0 && omega > 0) {
		omega = 0
	}
	dtEff := dt
	if dtEff < 0.005 || dtEff > 0.5 {
		dtEff = 0.1
	}
	return a.applyDelta(clamp(omega*dtEff*sign, -maxStep, maxStep), minV, maxV)
}

// Tracker 编排目标关联、三层防抖、单轴单滞回死区、二维云台快内环、底盘串级慢外环、C1 传感融合与表驱动扫描。
type Tracker struct {
	p          Params
	last       Command
	lastBox    Box
	velCX      float64
	velCY      float64
	velW       float64
	velH       float64
	hasVel     bool
	hasBox     bool
	lastSeen   time.Time
	lastUpdate time.Time
	seen       bool

	pitch gimbalAxis
	yaw   gimbalAxis

	// 单轴单滞回死区（控制律与 HUD 共用同一 horizHyst / vertHyst，杜绝口径分裂）
	horizHyst       deadzoneHysteresis
	vertHyst        deadzoneHysteresis
	chassisYawHyst  deadzoneHysteresis
	turnDeriv       derivFilter
	chassisYawDeriv derivFilter
	boxFilter       boxOneEuro
	thSlew          throttleSlewLimiter

	// 17 点手势暂停状态（默认关闭）
	gesturePaused   bool
	gestureHeldSec  float64
	gestureClearSec float64
	gestureLatched  bool

	// 主动扫描与丢目标重捕
	scan                 scanState
	lastTargetSide       int
	lastTopClipped       bool
	lastHorizErr         float64
	lastExitVelCX        float64
	lastExitVelCY        float64
	reacquireInit        bool
	reacquireTargetPitch int
	reacquireTargetYaw   int
	reacquireScanDone    bool

	safety sensorSafety
}

// NewTracker 按参数 p 创建跟踪器，云台初始化至 ForwardPitch (75°) / ForwardYaw (90°)。
func NewTracker(p Params) *Tracker {
	tr := &Tracker{p: p}
	tr.pitch.set(p.ForwardPitch, p.MinPitch, p.MaxPitch)
	tr.yaw.set(tr.forwardYaw(), p.MinYaw, p.MaxYaw)
	return tr
}

func (tr *Tracker) SetPitch(deg int) { tr.pitch.set(deg, tr.p.MinPitch, tr.p.MaxPitch) }
func (tr *Tracker) SetYaw(deg int)   { tr.yaw.set(deg, tr.p.MinYaw, tr.p.MaxYaw) }
func (tr *Tracker) Paused() bool     { return tr.gesturePaused }

func (tr *Tracker) SetPaused(paused bool) {
	tr.gesturePaused = paused
	tr.resetGestureTimers()
	tr.scan.reset()
	if paused {
		tr.resetChassisMemory()
	}
}

func (tr *Tracker) UpdateParams(p Params) {
	modeChanged := tr.p.YawEnabled != p.YawEnabled || tr.p.ChassisFollowEnabled != p.ChassisFollowEnabled
	tr.p = p
	tr.pitch.clampTo(p.MinPitch, p.MaxPitch)
	tr.yaw.clampTo(p.MinYaw, p.MaxYaw)
	if modeChanged {
		tr.resetControlMemory()
		if !p.ChassisFollowEnabled {
			tr.last.Throttle = 0
			tr.last.Turn = 0
			tr.thSlew.resetToZero()
		}
		tr.last.YawSet = p.YawEnabled
		tr.last.Yaw = tr.yaw.angle
	}
	if !p.YawEnabled || p.ScanInterval <= 0 {
		tr.scan.reset()
	}
}

func (tr *Tracker) Update(now time.Time, boxes []Box) Command {
	cmd, _ := tr.UpdateWithSensors(now, boxes, SensorFeedback{})
	return cmd
}

func (tr *Tracker) UpdateDebug(now time.Time, boxes []Box) (Command, Decision) {
	return tr.UpdateWithSensors(now, boxes, SensorFeedback{})
}

func (tr *Tracker) UpdateWithSensors(now time.Time, boxes []Box, fb SensorFeedback) (Command, Decision) {
	p := tr.p
	dec := Decision{State: "IDLE", Mode: p.TrackMode(), SelectedIndex: -1}
	if !(p.FrameW > 0 && p.FrameH > 0) || math.IsInf(p.FrameW, 0) || math.IsInf(p.FrameH, 0) {
		return Command{}, dec
	}
	var dt float64
	if !tr.lastUpdate.IsZero() {
		if !now.Before(tr.lastUpdate) {
			dt = now.Sub(tr.lastUpdate).Seconds()
			tr.lastUpdate = now
		}
	} else {
		tr.lastUpdate = now
	}

	usePrev := tr.hasBox && tr.seen && now.Sub(tr.lastSeen) < p.LostAfter
	predBox := tr.lastBox
	hasPred := false
	if usePrev && tr.hasVel {
		if predDt := now.Sub(tr.lastSeen).Seconds(); predDt > 0 && predDt <= 0.5 {
			predBox = predictBox(tr.lastBox, tr.velCX, tr.velCY, tr.velW, tr.velH, predDt, p.FrameW, p.FrameH)
			hasPred = true
		}
	}
	idx, b, locked, ok := pickIndex(p, boxes, tr.lastBox, predBox, usePrev)
	if !ok {
		return tr.lost(now, dt, fb)
	}

	tr.scan.reset()
	tr.reacquireInit = false
	tr.reacquireScanDone = false
	seenDt := 0.0
	if tr.seen {
		seenDt = now.Sub(tr.lastSeen).Seconds()
	}
	if locked && seenDt >= 0.005 && seenDt <= 0.5 {
		tr.updateBoxVelocity(b, seenDt)
	} else {
		tr.velCX, tr.velCY, tr.velW, tr.velH, tr.hasVel = 0, 0, 0, 0, false
		qualified := 0
		for _, cand := range boxes {
			if detect.IsFiniteBox(cand) && cand.Score >= p.MinScore && cand.W > 0 && cand.H > 0 && cand.H/p.FrameH >= p.MinHeight {
				qualified++
				if qualified > 1 {
					break
				}
			}
		}
		timedOut := tr.seen && (now.Sub(tr.lastSeen) >= p.LostAfter || now.Before(tr.lastSeen))
		jumped := false
		if !locked && tr.hasBox && tr.seen {
			oldCX, oldCY := tr.lastBox.X+tr.lastBox.W/2, tr.lastBox.Y+tr.lastBox.H/2
			newCX, newCY := b.X+b.W/2, b.Y+b.H/2
			jumped = math.Hypot((newCX-oldCX)/p.FrameW, (newCY-oldCY)/p.FrameH) > 0.35
		}
		if (!locked && (qualified > 1 || jumped)) || timedOut {
			tr.resetControlMemory()
			tr.resetGestureTimers()
			if timedOut {
				tr.thSlew.resetToZero()
			}
		}
	}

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
	aimX, _ := aimPoint(b, filteredBox)
	tr.lastHorizErr = horizontalRawErrAt(p, aimX)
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

func (tr *Tracker) lost(now time.Time, dt float64, fb SensorFeedback) (Command, Decision) {
	p := tr.p
	sf := tr.safety.evaluate(p, now, fb)
	tr.safety.trackBlockedDuration(now, false)

	dec := Decision{
		State:         "IDLE",
		Mode:          p.TrackMode(),
		SelectedIndex: -1,
		YawOffsetDeg:  tr.currentYawOffsetDeg(),
	}
	if sf.hasFwdSonar {
		dec.EffectiveDistMM = sf.fwdSonarMM
	}
	gimbalCmd := func() Command {
		return Command{PitchSet: true, Pitch: tr.pitch.angle, YawSet: p.YawEnabled, Yaw: tr.yaw.angle}
	}
	finish := func(cmd Command, state string) (Command, Decision) {
		dec.State = state
		if tr.gesturePaused {
			tr.scan.reset()
			cmd.Throttle, cmd.Turn, dec.State = 0, 0, "PAUSED"
		}
		return cmd, dec
	}
	tryScan := func() (Command, Decision, bool) {
		if tr.gesturePaused {
			tr.scan.reset()
			return Command{}, Decision{}, false
		}
		scanning, sPitch, sYaw := tr.scan.step(tr, now, dt)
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
	if since >= 0 && since < p.LostAfter {
		prev := tr.last
		prev.Seen = false
		isAK := isAckermannMode(fb)
		if sf.blockReason != "" && prev.Throttle > 0 {
			prev.Throttle = 0
			dec.BlockReason = sf.blockReason
			if p.MaxSpotTurn > 0 {
				prev.Turn = int8(clamp(float64(prev.Turn), float64(-p.MaxSpotTurn), float64(p.MaxSpotTurn)))
			}
		} else if sf.sonarScale < 1.0 && prev.Throttle > 0 {
			// 修复 HOLD 丢弃 sonarScale 减速：瞬时丢目标期间同样按正前超声距离线性减速并保护 AK 地板。
			prev.Throttle = scaleThrottleBySonar(p, prev.Throttle, sf.sonarScale, isAK)
		}
		return finish(prev, "HOLD")
	}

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
		tr.scan.reset()
		if !useReacquire {
			return finish(gimbalCmd(), "HOLD")
		}
		if !tr.reacquireInit {
			tr.reacquireInit = true
			tr.reacquireTargetPitch = tr.pitch.angle
			tr.reacquireTargetYaw = tr.yaw.angle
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

	if tr.scan.active {
		if cmd, d, ok := tryScan(); ok {
			return cmd, d
		}
	}
	if useReacquire && since >= 0 && !tr.reacquireScanDone && p.YawEnabled && p.ScanInterval > 0 {
		tr.reacquireScanDone = true
		dir := tr.lastTargetSide
		tr.lastTargetSide = 0
		tr.scan.start(true, dir)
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

func (tr *Tracker) commandFor(now time.Time, rawB, b Box, idx int, locked bool, dt, seenDt float64, fb SensorFeedback) (Command, Decision) {
	p := tr.p
	mode := p.TrackMode()
	hDZ, vDZ := p.EffectiveDeadzone()

	// 关键点/上躯干瞄准点 + 单轴唯一施密特迟滞死区（统一 HUD 与控制口径）
	aimX, aimY := aimPoint(rawB, b)
	rawErr := horizontalRawErrAt(p, aimX)
	rawVErr := verticalRawErrAt(p, aimY)
	err := tr.horizHyst.apply(rawErr, hDZ, p.DeadzoneHysteresis)
	verr := tr.vertHyst.apply(rawVErr, vDZ, p.DeadzoneHysteresis)

	// 1. 云台俯仰与水平快内环
	pitchStep := axisMaxDeltaForDt(p.PitchStep, 1, p.PitchMaxDegPerSec, 8, dt)
	pitch, pitchMoved := tr.pitch.trackErr(rawVErr, verr, dt, seenDt, p.PitchGain, p.PitchKd, pitchStep, tr.pitchSign(), p.MinPitch, p.MaxPitch)

	yaw := tr.yaw.angle
	yawMoved := false
	if p.YawEnabled {
		yawGain := p.YawGain
		if yawGain <= 0 {
			yawGain = 36
		}
		yawStep := axisMaxDeltaForDt(p.YawStep, 3, p.YawMaxDegPerSec, 12, dt)
		yaw, yawMoved = tr.yaw.trackErr(rawErr, err, dt, seenDt, yawGain, p.YawKd, yawStep, tr.yawSign(), p.MinYaw, p.MaxYaw)
	}
	yawOffsetDeg := tr.currentYawOffsetDeg()
	if bearing := yawOffsetDeg + rawErr*approxHalfHFOVDeg; bearing > 1.0 {
		tr.lastTargetSide = 1
	} else if bearing < -1.0 {
		tr.lastTargetSide = -1
	}

	// 2. 单目物理估距与双估距核对
	effHRatio := b.H / p.FrameH
	dp, okP := pitchDistanceMMWithCenterY(p, pitch, b.Y+b.H/2)
	db, okB := boxDistanceMM(p, b.H)
	bottomClipped := (rawB.Y+rawB.H >= p.FrameH*0.96) || (b.Y+b.H >= p.FrameH*0.96)
	topClipped := (rawB.Y <= p.FrameH*0.04) || (b.Y <= p.FrameH*0.04)
	if kpDist, kpHRatio, kpOK := keypointDistanceMM(p, rawB); kpOK {
		if len(rawB.Keypoints) == 5 {
			db, okB, effHRatio = kpDist, true, kpHRatio
		} else {
			if !okB || bottomClipped || topClipped || kpDist < db {
				db, okB = kpDist, true
			}
			effHRatio = max(effHRatio, kpHRatio)
		}
	} else if p.TorsoWidthMM > 0 && (bottomClipped || topClipped || (b.H > 0 && b.W >= 0.55*b.H)) {
		if dw, okW := widthProxyDistanceMM(p, b.W); okW && (!okB || dw < db) {
			db, okB = dw, true
		}
	}
	disagree := okP && okB && db > 0 && math.Abs(dp-db)/db > p.DisagreeRatio

	// 3. C1 传感融合与油门/转向分配
	sf := tr.safety.evaluate(p, now, fb)
	effDistMM := 0.0
	if okB {
		effDistMM = db
	}
	if sf.hasFwdSonar && sf.fwdSonarMM > 0 && (effDistMM <= 0 || sf.fwdSonarMM < effDistMM) {
		effDistMM = sf.fwdSonarMM
	}

	baseThrottle := func() int8 {
		if p.StopDistMM > 0 && p.CruiseDistMM > p.StopDistMM && okB {
			return throttleFromDistance(p, db)
		}
		return throttleFromHeight(p, effHRatio)
	}

	isAK := isAckermannMode(fb)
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

	var turn, th int8
	var turnP, turnD, chassisYawErrDeg float64
	state, decBlockReason := "TRACK", ""

	if tr.updateGesturePause(rawB, seenDt) {
		tr.resetChassisMemory()
		state = "PAUSED"
	} else {
		switch mode {
		case TrackGimbal:
			tr.thSlew.resetToZero()

		case TrackCascade:
			turn, chassisYawErrDeg = tr.cascadeChassisTurn(yawOffsetDeg, seenDt, maxTurn)
			thRaw := scaleThrottleForYaw(p, baseThrottle(), yawOffsetDeg, turnOnlyYaw, isAK)
			if chassisYawErrDeg == 0 && verr == 0 && err == 0 && !pitchMoved && !yawMoved &&
				math.Abs(yawOffsetDeg) < 10.0 && !bottomClipped && !topClipped && disagree {
				thRaw, state = 0, "VETO"
			}
			if sf.blockReason != "" {
				thRaw, state, decBlockReason = 0, "BLOCKED", sf.blockReason
			} else if sf.sonarScale < 1.0 && thRaw > 0 {
				thRaw = scaleThrottleBySonar(p, thRaw, sf.sonarScale, isAK)
			}
			th = tr.thSlew.apply(thRaw, dt, p.ThrottleMaxAccelPerSec, p.ThrottleMaxDecelPerSec, p.MaxThrottle)
			if th == 0 {
				turn = clampSpotTurn(turn)
			}

		default: // TrackChassis
			turn, turnP, turnD = tr.directChassisTurn(rawErr, err, seenDt, maxTurn)
			thRaw := baseThrottle()
			if err == 0 && verr == 0 && !pitchMoved && !bottomClipped && !topClipped && disagree {
				thRaw, state = 0, "VETO"
			}
			if sf.blockReason != "" {
				thRaw, state, decBlockReason = 0, "BLOCKED", sf.blockReason
			} else if sf.sonarScale < 1.0 && thRaw > 0 {
				thRaw = scaleThrottleBySonar(p, thRaw, sf.sonarScale, isAK)
			}
			th = tr.thSlew.apply(thRaw, dt, p.ThrottleMaxAccelPerSec, p.ThrottleMaxDecelPerSec, p.MaxThrottle)
			if th == 0 {
				turn = clampSpotTurn(turn)
			}
		}
	}

	blockedDur := tr.safety.trackBlockedDuration(now, state == "BLOCKED")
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
	return int8(clamp(math.Round(pTerm+dTerm), float64(-maxTurn), float64(maxTurn))), pTerm, dTerm
}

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
	return int8(clamp(math.Round(activeDeg*gain+dTerm), float64(-maxTurn), float64(maxTurn))), activeDeg
}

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

func (tr *Tracker) currentYawOffsetDeg() float64 {
	if !tr.p.YawEnabled {
		return 0
	}
	return (tr.yaw.angleF - float64(tr.forwardYaw())) * tr.yawSign()
}

func (tr *Tracker) updateBoxVelocity(b Box, dt float64) {
	newCX, newCY := b.X+b.W/2, b.Y+b.H/2
	oldCX, oldCY := tr.lastBox.X+tr.lastBox.W/2, tr.lastBox.Y+tr.lastBox.H/2
	instVCX := clamp((newCX-oldCX)/dt, -tr.p.FrameW, tr.p.FrameW)
	instVCY := clamp((newCY-oldCY)/dt, -tr.p.FrameH, tr.p.FrameH)
	instVW := clamp((b.W-tr.lastBox.W)/dt, -0.5*tr.p.FrameW, 0.5*tr.p.FrameW)
	instVH := clamp((b.H-tr.lastBox.H)/dt, -0.5*tr.p.FrameH, 0.5*tr.p.FrameH)
	if !tr.hasVel {
		tr.velCX, tr.velCY, tr.velW, tr.velH, tr.hasVel = instVCX, instVCY, instVW, instVH, true
		return
	}
	const beta = 0.45
	tr.velCX = (1-beta)*tr.velCX + beta*instVCX
	tr.velCY = (1-beta)*tr.velCY + beta*instVCY
	tr.velW = (1-beta)*tr.velW + beta*instVW
	tr.velH = (1-beta)*tr.velH + beta*instVH
}
