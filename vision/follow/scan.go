package follow

import (
	"math"
	"time"
)

const (
	defaultScanHalfRangeDeg = 60
	defaultScanDegPerSec    = 30.0
	scanHighPitchUpDeg      = 10.0 // 双层扫描第一轮高仰角（相对 ForwardPitch 抬头 10°：75->65°）
	scanMidPitchDownDeg     = 5.0  // 双层扫描第二轮中仰角（相对 ForwardPitch 低头 5°：75->80°）
)

type scanStepKind uint8

const (
	scanTargetFirst scanStepKind = iota
	scanTargetSecond
	scanTargetCenter
)

type scanStep struct {
	target scanStepKind
	tier   int // 0=高仰角/默认，1=中仰角
	dwell  bool
}

// 单层定时扫描序列：首侧(停顿) -> 对侧(停顿) -> 回中。
var singleTierScanPlan = []scanStep{
	{target: scanTargetFirst, tier: 0, dwell: true},
	{target: scanTargetSecond, tier: 0, dwell: true},
	{target: scanTargetCenter, tier: 0, dwell: false},
}

// 丢目标双层主动扫描序列：高仰角首侧 -> 高仰角对侧 -> 中仰角首侧 -> 回中。
var dualTierScanPlan = []scanStep{
	{target: scanTargetFirst, tier: 0, dwell: true},
	{target: scanTargetSecond, tier: 0, dwell: true},
	{target: scanTargetFirst, tier: 1, dwell: true},
	{target: scanTargetCenter, tier: 1, dwell: false},
}

// scanState 实现表驱动的主动扫描与定时待机扫描状态机。
type scanState struct {
	active   bool
	dualTier bool
	stepIdx  int
	dwelling bool
	firstDir int       // -1=左，+1=右
	anchorAt time.Time // 待机起点或端点停顿起点
}

func (s *scanState) reset() {
	*s = scanState{}
}

func (s *scanState) start(dualTier bool, preferredDir int) {
	dir := preferredDir
	if dir == 0 {
		dir = -1
	}
	s.active = true
	s.dualTier = dualTier
	s.stepIdx = 0
	s.dwelling = false
	s.firstDir = dir
	s.anchorAt = time.Time{}
}

func (s *scanState) plan() []scanStep {
	if s.dualTier {
		return dualTierScanPlan
	}
	return singleTierScanPlan
}

// step 推进表驱动扫描；在 paused 或未启用水平云台/扫描时强制复位且不输出运动。
func (s *scanState) step(tr *Tracker, now time.Time, dt float64) (scanning, pitchMoved, yawMoved bool) {
	p := tr.p
	if !p.YawEnabled || p.ScanInterval <= 0 || tr.gesturePaused {
		s.reset()
		return false, false, false
	}
	if !s.active {
		if s.anchorAt.IsZero() || now.Before(s.anchorAt) {
			s.anchorAt = now
			return false, false, false
		}
		if now.Sub(s.anchorAt) < p.ScanInterval {
			return false, false, false
		}
		dir := tr.lastTargetSide
		tr.lastTargetSide = 0
		s.start(false, dir)
	}

	center := clampDeg(tr.forwardYaw(), p.MinYaw, p.MaxYaw)
	halfRange := p.ScanHalfRangeDeg
	if halfRange <= 0 {
		halfRange = defaultScanHalfRangeDeg
	}
	offset := int(math.Round(float64(s.firstDir) * tr.yawSign() * float64(halfRange)))
	first := clampDeg(center+offset, p.MinYaw, p.MaxYaw)
	second := clampDeg(center-offset, p.MinYaw, p.MaxYaw)
	if first == center && second == center {
		s.reset()
		s.anchorAt = now
		return false, false, false
	}

	plan := s.plan()
	resolveYaw := func(kind scanStepKind) int {
		switch kind {
		case scanTargetFirst:
			return first
		case scanTargetSecond:
			return second
		default:
			return center
		}
	}

	// 跳过机械限位折叠到 center 的退化非中心步骤
	for s.stepIdx < len(plan) && plan[s.stepIdx].target != scanTargetCenter && resolveYaw(plan[s.stepIdx].target) == center {
		s.stepIdx++
		s.dwelling = false
	}
	if s.stepIdx >= len(plan) {
		s.reset()
		s.anchorAt = now
		return false, false, false
	}

	cur := plan[s.stepIdx]
	if s.dwelling {
		if s.anchorAt.IsZero() || now.Before(s.anchorAt) {
			s.anchorAt = now
		}
		if p.ScanDwell > 0 && now.Sub(s.anchorAt) < p.ScanDwell {
			return true, false, false
		}
		s.dwelling = false
		s.stepIdx++
		for s.stepIdx < len(plan) && plan[s.stepIdx].target != scanTargetCenter && resolveYaw(plan[s.stepIdx].target) == center {
			s.stepIdx++
		}
		if s.stepIdx >= len(plan) {
			s.reset()
			s.anchorAt = now
			return true, false, false
		}
		cur = plan[s.stepIdx]
	}

	targetYaw := resolveYaw(cur.target)
	pitchTarget := clampDeg(p.ForwardPitch, p.MinPitch, p.MaxPitch)
	if s.dualTier {
		if cur.tier == 0 {
			pitchTarget = clampDeg(p.ForwardPitch-int(math.Round(scanHighPitchUpDeg*tr.pitchSign())), p.MinPitch, p.MaxPitch)
		} else {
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
		if cur.dwell && p.ScanDwell > 0 {
			s.dwelling = true
			s.anchorAt = now
		} else {
			s.stepIdx++
			if s.stepIdx >= len(plan) {
				s.reset()
				s.anchorAt = now
			}
		}
	}
	return true, pitchMoved, yawMoved
}
