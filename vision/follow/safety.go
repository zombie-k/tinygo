package follow

import (
	"math"
	"time"
)

// sensorSafety 封装 C1 树莓派侧遥测融合防撞状态（IR 防抖、正前超声减速/软刹/滞回/丢回波保持与受阻计时）。
type sensorSafety struct {
	irLastHitAt    time.Time
	irActive       bool
	sonarBlocked   bool
	lastFwdSonarMM float64
	lastFwdSonarAt time.Time
	hasFwdSonar    bool
	blockedSince   time.Time
}

// safetyResult 是单拍传感融合安全评估结果。
type safetyResult struct {
	blockReason string
	sonarScale  float64
	fwdSonarMM  float64
	hasFwdSonar bool
}

// evaluate 融合前向 IR、正前窗口超声与固件 FLAG_OBSTACLE 状态，返回阻断原因与减速比例 [0, 1]。
func (s *sensorSafety) evaluate(p Params, now time.Time, fb SensorFeedback) safetyResult {
	res := safetyResult{sonarScale: 1.0}
	if !fb.Valid {
		return res
	}

	// 1. 前向 IR 立即禁前进 + 释放防抖
	if fb.IRLeft || fb.IRRight {
		s.irLastHitAt = now
		s.irActive = true
	} else if s.irActive {
		if now.Before(s.irLastHitAt) {
			s.irLastHitAt = now
		} else if now.Sub(s.irLastHitAt) >= p.IRReleaseDebounce {
			s.irActive = false
		}
	}

	// 2. 正前窗口校验（默认 [80°, 100°] 或声呐舵机角无效）
	halfDeg := p.SonarForwardHalfDeg
	if halfDeg <= 0 {
		halfDeg = 10
	}
	sonarForward := !fb.SonarDegValid || (int(fb.SonarDeg) >= 90-halfDeg && int(fb.SonarDeg) <= 90+halfDeg)
	sonarDropHold := false
	if sonarForward {
		if fb.SonarValid {
			d := float64(fb.SonarMM)
			s.lastFwdSonarMM = d
			s.lastFwdSonarAt = now
			s.hasFwdSonar = true
			res.fwdSonarMM = d
			res.hasFwdSonar = true
			if p.SonarStopDistMM > 0 && d <= p.SonarStopDistMM {
				s.sonarBlocked = true
			} else if d >= p.SonarReleaseDistMM {
				s.sonarBlocked = false
			}
			if !s.sonarBlocked && p.SonarSlowDistMM > p.SonarStopDistMM && d < p.SonarSlowDistMM {
				res.sonarScale = clamp((d-p.SonarStopDistMM)/(p.SonarSlowDistMM-p.SonarStopDistMM), 0, 1)
			}
		} else {
			dropThresh := p.SonarReleaseDistMM
			if dropThresh <= 0 {
				dropThresh = p.SonarStopDistMM + 160
			}
			if s.hasFwdSonar && s.lastFwdSonarMM < dropThresh && !now.Before(s.lastFwdSonarAt) && now.Sub(s.lastFwdSonarAt) < p.SonarDropHold {
				sonarDropHold = true
			} else {
				s.sonarBlocked = false
			}
		}
	}

	switch {
	case s.irActive:
		res.blockReason = "ir"
		res.sonarScale = 0
	case sonarForward && (s.sonarBlocked || sonarDropHold):
		res.blockReason = "sonar"
		res.sonarScale = 0
	case fb.FWObstacle:
		res.blockReason = "fw_gate"
		res.sonarScale = 0
	}
	return res
}

// trackBlockedDuration 维护持续 BLOCKED 时长（非 BLOCKED 立即清零）。
func (s *sensorSafety) trackBlockedDuration(now time.Time, blocked bool) time.Duration {
	if !blocked {
		s.blockedSince = time.Time{}
		return 0
	}
	if s.blockedSince.IsZero() || now.Before(s.blockedSince) {
		s.blockedSince = now
	}
	return now.Sub(s.blockedSince)
}

func isAckermannMode(fb SensorFeedback) bool {
	return !fb.Valid || !fb.HasSteerMode || fb.SteerAckermann
}

// scaleThrottleBySonar 按超声减速因子 [0,1] 缩放前进油门；
// 当 sonarScale > 0 且处于 AK 模式时保底 MinMoveThrottle，防止超声减速击穿 AK 最低起步地板误切原地差速。
func scaleThrottleBySonar(p Params, th int8, sonarScale float64, isAK bool) int8 {
	if th <= 0 || sonarScale <= 0 {
		return 0
	}
	if sonarScale >= 1.0 {
		return th
	}
	scaled := math.Round(float64(th) * sonarScale)
	if isAK && p.MinMoveThrottle > 0 {
		floor := min(float64(p.MinMoveThrottle), float64(th))
		if scaled < floor {
			scaled = floor
		}
	}
	return int8(clamp(scaled, 0, float64(p.MaxThrottle)))
}

// scaleThrottleForYaw 在串级模式下按云台偏角对前进油门做安全衰减。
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
		floor := min(float64(p.MinMoveThrottle), float64(th))
		if scaled < floor {
			scaled = floor
		}
	} else if turnOnlyYaw <= 0 && scaled < 1 {
		scaled = 1
	}
	return int8(clamp(scaled, 0, float64(p.MaxThrottle)))
}
