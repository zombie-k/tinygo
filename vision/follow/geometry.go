package follow

import (
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

// ============================================================================
// 几何误差、单目双估距、关键点尺度估距与姿态手势判定（纯无状态数学函数）
// ============================================================================

const (
	// DefaultFaceIPDMM 是成年人双眼瞳距标称值（mm），供 YuNet / SCRFD 5 点人脸估距，
	// 免疫帽檐、刘海、口罩导致的脸框高度畸变。
	DefaultFaceIPDMM = 63.0

	// DefaultShoulderWidthMM 是成年人 COCO 双肩关节点间距标称值（mm），供 YOLO26n-pose 17 点估距，
	// 在近距半身裁切（BottomClipped）或坐姿场景下仍可稳定测距与近距刹车。
	DefaultShoulderWidthMM = 400.0

	minKeypointConf = 0.40 // 关键点参与估距与手势判定的最低置信度
	minFaceEyeIPDPx = 6.0  // 过小瞳距像素量化误差过大，回退框高估距
	minShoulderPx   = 12.0 // 过小肩宽像素量化误差过大，回退框高估距
)

func horizontalRawErr(p Params, b Box) float64 {
	cx := b.X + b.W/2
	err := (cx - p.FrameW/2) / (p.FrameW / 2)
	return clamp(err, -1, 1)
}

// verticalRawErr 计算未经过死区的归一化垂直误差 [-1, 1]（人在画面中线下方为正）。
func verticalRawErr(p Params, b Box) float64 {
	cy := b.Y + b.H/2
	verr := (cy - p.FrameH/2) / (p.FrameH / 2)
	return clamp(verr, -1, 1)
}

// throttleFromHeight 把框高比线性映射到 [0, MaxThrottle]（仅作 StopDistMM<=0 时的兼容回退）。
// 框越高人越近：>= NearHeight 停，<= FarHeight 封顶，跟随不发倒车。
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
		minMove := float64(p.MinMoveThrottle)
		if minMove < 0 {
			minMove = 0
		}
		if minMove > float64(p.MaxThrottle) {
			minMove = float64(p.MaxThrottle)
		}
		frac := (p.NearHeight - h) / span
		throttle = minMove + frac*(float64(p.MaxThrottle)-minMove)
	}
	return int8(clamp(math.Round(throttle), 0, float64(p.MaxThrottle)))
}

// throttleFromDistance 把物理估距（mm）线性映射到 [0, MaxThrottle]：
//   - <= StopDistMM 停稳（0）；>= CruiseDistMM 封顶 MaxThrottle；
//   - 中间区间从 MinMoveThrottle 起步线性增长，与镜头 VFOVDeg 解耦，彻底解决窄视角下 5.2m 停死。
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
	minMove := float64(p.MinMoveThrottle)
	if minMove < 0 {
		minMove = 0
	}
	if minMove > float64(p.MaxThrottle) {
		minMove = float64(p.MaxThrottle)
	}
	frac := (distMM - p.StopDistMM) / span
	th := minMove + frac*(float64(p.MaxThrottle)-minMove)
	return int8(clamp(math.Round(th), 0, float64(p.MaxThrottle)))
}

// widthProxyDistanceMM 利用无关键点行人框宽度与标称躯干宽（TorsoWidthMM）做针孔估距，
// 用于近距半身上下裁切或坐姿（框高失真）场景。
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

// predictBox 根据上一目标框和 Alpha-Beta 速度估计外推 dt 秒后的预测框，用于低帧率横向运动 IoU 锁存。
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

// focalLengthPx 根据画面高度与垂直视场角计算针孔等效焦距（像素）。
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

// pitchDistanceMMWithCenterY 在舵机俯仰角基础上叠加框中心像素纵向残差角，
// 消除 VertDeadzone（±2.3°）导致的远距三角估距误差。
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

// keypointDistanceMM 利用 5 点人脸瞳距（YuNet/SCRFD）或 17 点人体双肩宽（YOLO26n-pose）做针孔估距，
// 同时返回换算到与 PersonHeightMM 同量纲的等效框高占比 equivHRatio，供油门线性映射复用。
// 当关键点缺失、置信度不足、严重侧脸/侧身透视缩短时返回 ok=false，由调用方平滑回退框高估距。
func keypointDistanceMM(p Params, b Box) (distMM, equivHRatio float64, ok bool) {
	focal, fok := focalLengthPx(p)
	if !fok || p.PersonHeightMM <= 0 {
		return 0, 0, false
	}

	switch len(b.Keypoints) {
	case 5:
		// 5 点人脸约定：[0]=右眼(画面左), [1]=左眼(画面右), [2]=鼻尖, [3]=右嘴角, [4]=左嘴角
		re, le, nose := b.Keypoints[0], b.Keypoints[1], b.Keypoints[2]
		if !isValidKP(re, minKeypointConf) || !isValidKP(le, minKeypointConf) {
			return 0, 0, false
		}
		ipdPx := math.Hypot(le.X-re.X, le.Y-re.Y)
		if ipdPx < minFaceEyeIPDPx {
			return 0, 0, false
		}
		// 过滤极端侧脸透视缩短或异常漂移点（正常正/微侧脸瞳距约占脸宽 25%~85%）
		if b.W > 0 && (ipdPx < 0.25*b.W || ipdPx > 0.85*b.W) {
			return 0, 0, false
		}
		if isValidKP(nose, minKeypointConf) {
			eyeMidX := (re.X + le.X) / 2
			// 收紧侧脸拒绝阈值（约 >20-25° 偏转）：避免中等侧脸瞳距缩短导致估距偏远而过度逼近。
			if math.Abs(nose.X-eyeMidX) > 0.35*ipdPx {
				return 0, 0, false
			}
		}
		d := DefaultFaceIPDMM * focal / ipdPx
		equiv := (ipdPx * (p.PersonHeightMM / DefaultFaceIPDMM)) / p.FrameH
		if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) || equiv <= 0 || math.IsNaN(equiv) || math.IsInf(equiv, 0) {
			return 0, 0, false
		}
		return d, equiv, true

	case 17:
		// COCO-17 人体约定：[5]=左肩, [6]=右肩
		ls, rs := b.Keypoints[5], b.Keypoints[6]
		if !isValidKP(ls, minKeypointConf) || !isValidKP(rs, minKeypointConf) {
			return 0, 0, false
		}
		shPx := math.Hypot(ls.X-rs.X, ls.Y-rs.Y)
		if shPx < minShoulderPx {
			return 0, 0, false
		}
		// 过滤侧身站立导致的肩宽透视缩短（正常全身肩宽/身高约 0.235，45° 侧转约 0.166；半身裁切时该比值更大不受影响）
		if b.H > 0 && shPx < 0.14*b.H {
			return 0, 0, false
		}
		if b.W > 0 && shPx > 1.15*b.W {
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

// isHandRaised 判断 COCO-17 姿态目标是否做出“单手或双手举过头顶”暂停/恢复手势：
//   - 头部垂直基准取鼻尖(0)/左眼(1)/右眼(2)中最高有效点（图像坐标系越靠上 Y 越小）；
//   - 要求有效肩部低于头部至少 4px（确保人直立，防异常骨架误触）；
//   - 左腕(9)或右腕(10)有效、严格高于头部基准，且若同侧肘部(7/8)有效则腕高于肘。
func isHandRaised(b Box) bool {
	if len(b.Keypoints) != 17 {
		return false
	}
	headY := math.Inf(1)
	hasHead := false
	for _, idx := range [3]int{0, 1, 2} {
		if kp := b.Keypoints[idx]; isValidKP(kp, minKeypointConf) {
			if kp.Y < headY {
				headY = kp.Y
			}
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

// pickIndex 选择本拍跟随目标：先过滤低分/过矮框；若存在正在跟踪的上一目标框且有候选框
// 与其原始位置或恒速预测位置 IoU >= 0.20，则优先锁定 IoU 最高的连续目标；否则按面积→水平居中→分数回退。
func pickIndex(p Params, boxes []Box, prev, pred Box, hasPrev bool) (idx int, chosen Box, locked bool, ok bool) {
	bestIdx := -1
	var best Box
	trackIdx := -1
	var bestTrack Box
	bestIoU := 0.0
	const minTrackIoU = 0.20

	for i, b := range boxes {
		if !isFiniteBox(b) || b.Score < p.MinScore || !(p.FrameH > 0) || b.W <= 0 || b.H <= 0 || b.H/p.FrameH < p.MinHeight {
			continue
		}
		if hasPrev {
			ov := detect.IoU(b, prev)
			if ovPred := detect.IoU(b, pred); ovPred > ov {
				ov = ovPred
			}
			if ov >= minTrackIoU && (ov > bestIoU || (ov == bestIoU && better(p, b, bestTrack))) {
				bestIoU = ov
				bestTrack = b
				trackIdx = i
			}
		}
		if bestIdx < 0 || better(p, b, best) {
			best = b
			bestIdx = i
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

// better 判断候选框 a 是否比 b 更值得跟踪：
// 综合面积、置信度平方与水平居中度打分，避免低分巨大背景/家具误检框碾压高分真人。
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

func isFiniteBox(b Box) bool {
	return !math.IsNaN(b.X) && !math.IsInf(b.X, 0) &&
		!math.IsNaN(b.Y) && !math.IsInf(b.Y, 0) &&
		!math.IsNaN(b.W) && !math.IsInf(b.W, 0) &&
		!math.IsNaN(b.H) && !math.IsInf(b.H, 0) &&
		!math.IsNaN(b.Score) && !math.IsInf(b.Score, 0)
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
