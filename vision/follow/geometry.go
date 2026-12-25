package follow

import (
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

const (
	DefaultFaceIPDMM       = 63.0
	DefaultShoulderWidthMM = 400.0
	minKeypointConf        = 0.40
	minFaceEyeIPDPx        = 6.0
	minShoulderPx          = 12.0
)

// aimPoint 计算云台/转向瞄准点（原图像素坐标）：
//   - 5 点人脸：优先瞄准双眼与鼻尖中心（免疫帽檐/下巴框偏移），以相对偏移映射到滤波框中心保留平滑性；
//   - 17 点人体：优先瞄准上躯干（双肩中点，若双髋可见则取 70% 双肩 + 30% 双髋胸部中心），近距裁腿时不低头；
//   - 无关键点：回退滤波框几何中心。
func aimPoint(rawB, filteredB Box) (cx, cy float64) {
	fx := filteredB.X + filteredB.W/2
	fy := filteredB.Y + filteredB.H/2
	rawCX := rawB.X + rawB.W/2
	rawCY := rawB.Y + rawB.H/2

	var kpX, kpY float64
	hasAim := false

	switch len(rawB.Keypoints) {
	case 5:
		re, le, nose := rawB.Keypoints[0], rawB.Keypoints[1], rawB.Keypoints[2]
		reOK, leOK, noseOK := isValidKP(re, minKeypointConf), isValidKP(le, minKeypointConf), isValidKP(nose, minKeypointConf)
		switch {
		case reOK && leOK && noseOK:
			kpX = 0.35*re.X + 0.35*le.X + 0.30*nose.X
			kpY = 0.35*re.Y + 0.35*le.Y + 0.30*nose.Y
			hasAim = true
		case reOK && leOK:
			kpX = 0.5 * (re.X + le.X)
			kpY = 0.5 * (re.Y + le.Y)
			hasAim = true
		case noseOK:
			kpX, kpY = nose.X, nose.Y
			hasAim = true
		}
	case 17:
		ls, rs := rawB.Keypoints[5], rawB.Keypoints[6]
		if isValidKP(ls, minKeypointConf) && isValidKP(rs, minKeypointConf) {
			shX, shY := 0.5*(ls.X+rs.X), 0.5*(ls.Y+rs.Y)
			lh, rh := rawB.Keypoints[11], rawB.Keypoints[12]
			if isValidKP(lh, minKeypointConf) && isValidKP(rh, minKeypointConf) {
				hipX, hipY := 0.5*(lh.X+rh.X), 0.5*(lh.Y+rh.Y)
				kpX = 0.70*shX + 0.30*hipX
				kpY = 0.70*shY + 0.30*hipY
			} else {
				kpX, kpY = shX, shY
			}
			hasAim = true
		}
	}

	if !hasAim {
		return fx, fy
	}
	// 将关键点相对原始框中心的偏移叠加到平滑滤波框上并夹紧在滤波框内，兼顾精准瞄准与 One-Euro 防抖。
	ax := clamp(fx+(kpX-rawCX), filteredB.X, filteredB.X+filteredB.W)
	ay := clamp(fy+(kpY-rawCY), filteredB.Y, filteredB.Y+filteredB.H)
	return ax, ay
}

func horizontalRawErrAt(p Params, cx float64) float64 {
	return clamp((cx-p.FrameW/2)/(p.FrameW/2), -1, 1)
}

func verticalRawErrAt(p Params, cy float64) float64 {
	return clamp((cy-p.FrameH/2)/(p.FrameH/2), -1, 1)
}

func horizontalRawErr(p Params, b Box) float64 {
	return horizontalRawErrAt(p, b.X+b.W/2)
}

func verticalRawErr(p Params, b Box) float64 {
	return verticalRawErrAt(p, b.Y+b.H/2)
}

func throttleFromHeight(p Params, h float64) int8 {
	var throttle float64
	switch {
	case h >= p.NearHeight:
		throttle = 0
	case h <= p.FarHeight:
		throttle = float64(p.MaxThrottle)
	default:
		span := p.NearHeight - p.FarHeight
		if span == 0 {
			return 0
		}
		minMove := clamp(float64(p.MinMoveThrottle), 0, float64(p.MaxThrottle))
		frac := (p.NearHeight - h) / span
		throttle = minMove + frac*(float64(p.MaxThrottle)-minMove)
	}
	return int8(clamp(math.Round(throttle), 0, float64(p.MaxThrottle)))
}

func throttleFromDistance(p Params, distMM float64) int8 {
	if distMM <= 0 || math.IsNaN(distMM) || math.IsInf(distMM, 0) || p.MaxThrottle <= 0 {
		return 0
	}
	if distMM <= p.StopDistMM {
		return 0
	}
	if distMM >= p.CruiseDistMM {
		return p.MaxThrottle
	}
	span := p.CruiseDistMM - p.StopDistMM
	if span <= 0 {
		return 0
	}
	minMove := clamp(float64(p.MinMoveThrottle), 0, float64(p.MaxThrottle))
	frac := (distMM - p.StopDistMM) / span
	th := minMove + frac*(float64(p.MaxThrottle)-minMove)
	return int8(clamp(math.Round(th), 0, float64(p.MaxThrottle)))
}

func widthProxyDistanceMM(p Params, boxW float64) (float64, bool) {
	if boxW <= 1 || p.TorsoWidthMM <= 0 {
		return 0, false
	}
	focal, ok := focalLengthPx(p)
	if !ok {
		return 0, false
	}
	d := p.TorsoWidthMM * focal / boxW
	if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) {
		return 0, false
	}
	return d, true
}

func predictBox(prev Box, vcx, vcy, vw, vh, dt, frameW, frameH float64) Box {
	cx := prev.X + prev.W/2 + vcx*dt
	cy := prev.Y + prev.H/2 + vcy*dt
	w := prev.W + vw*dt
	h := prev.H + vh*dt
	if w < 1 {
		w = prev.W
	}
	if h < 1 {
		h = prev.H
	}
	return detect.ClipBox(Box{X: cx - w/2, Y: cy - h/2, W: w, H: h, Score: prev.Score}, frameW, frameH)
}

func focalLengthPx(p Params) (float64, bool) {
	if p.FrameH <= 1 || p.VFOVDeg <= 1 || p.VFOVDeg >= 179 {
		return 0, false
	}
	focal := (p.FrameH / 2) / math.Tan(p.VFOVDeg*math.Pi/180/2)
	if focal <= 0 || math.IsNaN(focal) || math.IsInf(focal, 0) {
		return 0, false
	}
	return focal, true
}

func pitchDistanceMMWithCenterY(p Params, pitch int, boxCenterY float64) (float64, bool) {
	sign := p.PitchSign
	if sign == 0 {
		sign = 1
	}
	depRad := (float64(pitch) - float64(p.LevelPitch)) * sign * math.Pi / 180
	if focal, ok := focalLengthPx(p); ok {
		depRad += math.Atan2(boxCenterY-p.FrameH/2, focal)
	}
	if math.Abs(depRad)*180/math.Pi < p.MinPitchDeg {
		return 0, false
	}
	d := (p.CamHeightMM - p.TorsoCenterMM) / math.Tan(depRad)
	if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) {
		return 0, false
	}
	return d, true
}

func boxDistanceMM(p Params, boxH float64) (float64, bool) {
	if boxH <= 1 || p.PersonHeightMM <= 0 {
		return 0, false
	}
	focal, ok := focalLengthPx(p)
	if !ok {
		return 0, false
	}
	d := p.PersonHeightMM * focal / boxH
	if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) {
		return 0, false
	}
	return d, true
}

func keypointDistanceMM(p Params, b Box) (distMM, equivHRatio float64, ok bool) {
	focal, fok := focalLengthPx(p)
	if !fok || p.PersonHeightMM <= 0 {
		return 0, 0, false
	}
	switch len(b.Keypoints) {
	case 5:
		re, le, nose := b.Keypoints[0], b.Keypoints[1], b.Keypoints[2]
		if !isValidKP(re, minKeypointConf) || !isValidKP(le, minKeypointConf) {
			return 0, 0, false
		}
		ipdPx := math.Hypot(le.X-re.X, le.Y-re.Y)
		if ipdPx < minFaceEyeIPDPx || (b.W > 0 && (ipdPx < 0.25*b.W || ipdPx > 0.85*b.W)) {
			return 0, 0, false
		}
		if isValidKP(nose, minKeypointConf) && math.Abs(nose.X-(re.X+le.X)/2) > 0.35*ipdPx {
			return 0, 0, false
		}
		d := DefaultFaceIPDMM * focal / ipdPx
		equiv := (ipdPx * (p.PersonHeightMM / DefaultFaceIPDMM)) / p.FrameH
		if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) || equiv <= 0 || math.IsNaN(equiv) || math.IsInf(equiv, 0) {
			return 0, 0, false
		}
		return d, equiv, true

	case 17:
		ls, rs := b.Keypoints[5], b.Keypoints[6]
		if !isValidKP(ls, minKeypointConf) || !isValidKP(rs, minKeypointConf) {
			return 0, 0, false
		}
		shPx := math.Hypot(ls.X-rs.X, ls.Y-rs.Y)
		if shPx < minShoulderPx || (b.H > 0 && shPx < 0.14*b.H) || (b.W > 0 && shPx > 1.15*b.W) {
			return 0, 0, false
		}
		d := DefaultShoulderWidthMM * focal / shPx
		equiv := (shPx * (p.PersonHeightMM / DefaultShoulderWidthMM)) / p.FrameH
		if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) || equiv <= 0 || math.IsNaN(equiv) || math.IsInf(equiv, 0) {
			return 0, 0, false
		}
		return d, equiv, true
	default:
		return 0, 0, false
	}
}

func isHandRaised(b Box) bool {
	if len(b.Keypoints) != 17 {
		return false
	}
	headY := math.Inf(1)
	hasHead := false
	for _, idx := range [3]int{0, 1, 2} {
		if kp := b.Keypoints[idx]; isValidKP(kp, minKeypointConf) {
			headY = min(headY, kp.Y)
			hasHead = true
		}
	}
	if !hasHead {
		return false
	}
	ls, rs := b.Keypoints[5], b.Keypoints[6]
	lsOK, rsOK := isValidKP(ls, minKeypointConf), isValidKP(rs, minKeypointConf)
	if !lsOK && !rsOK {
		return false
	}
	var shoulderY float64
	switch {
	case lsOK && rsOK:
		shoulderY = (ls.Y + rs.Y) / 2
	case lsOK:
		shoulderY = ls.Y
	default:
		shoulderY = rs.Y
	}
	if shoulderY <= headY+4 {
		return false
	}
	armRaised := func(wristIdx, elbowIdx int) bool {
		w := b.Keypoints[wristIdx]
		if !isValidKP(w, minKeypointConf) || w.Y >= headY {
			return false
		}
		if e := b.Keypoints[elbowIdx]; isValidKP(e, minKeypointConf) && w.Y >= e.Y {
			return false
		}
		return true
	}
	return armRaised(9, 7) || armRaised(10, 8)
}

func isValidKP(kp detect.Keypoint, minConf float64) bool {
	return !math.IsNaN(kp.X) && !math.IsInf(kp.X, 0) &&
		!math.IsNaN(kp.Y) && !math.IsInf(kp.Y, 0) &&
		!math.IsNaN(kp.Conf) && !math.IsInf(kp.Conf, 0) &&
		kp.Conf >= minConf
}

func pickIndex(p Params, boxes []Box, prev, pred Box, hasPrev bool) (idx int, chosen Box, locked bool, ok bool) {
	bestIdx, trackIdx := -1, -1
	var best, bestTrack Box
	bestIoU := 0.0
	const minTrackIoU = 0.20

	for i, b := range boxes {
		if !detect.IsFiniteBox(b) || b.Score < p.MinScore || !(p.FrameH > 0) || b.W <= 0 || b.H <= 0 || b.H/p.FrameH < p.MinHeight {
			continue
		}
		if hasPrev {
			ov := max(detect.IoU(b, prev), detect.IoU(b, pred))
			if ov >= minTrackIoU && (ov > bestIoU || (ov == bestIoU && better(p, b, bestTrack))) {
				bestIoU, bestTrack, trackIdx = ov, b, i
			}
		}
		if bestIdx < 0 || better(p, b, best) {
			best, bestIdx = b, i
		}
	}
	if trackIdx >= 0 {
		return trackIdx, bestTrack, true, true
	}
	if bestIdx >= 0 {
		return bestIdx, best, false, true
	}
	return -1, Box{}, false, false
}

func better(p Params, a, b Box) bool {
	scoreOf := func(x Box) float64 {
		horizPenalty := 0.0
		if p.FrameW > 0 {
			horizPenalty = math.Abs((x.X+x.W/2)-p.FrameW/2) / (p.FrameW / 2)
		}
		return (x.W * x.H) * (x.Score * x.Score) * (1.0 - 0.25*clamp(horizPenalty, 0, 1))
	}
	ra, rb := scoreOf(a), scoreOf(b)
	if ra != rb {
		return ra > rb
	}
	return a.Score > b.Score
}

func clamp(v, lo, hi float64) float64 {
	if math.IsNaN(v) {
		return lo
	}
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}
