package follow

import (
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

// ============================================================================
// 几何误差、单目双估距与目标关联预测（纯无状态数学函数）
// ============================================================================

func horizontalRawErr(p Params, b Box) float64 {
	cx := b.X + b.W/2
	err := (cx - p.FrameW/2) / (p.FrameW / 2)
	return clamp(err, -1, 1)
}

// horizontalErr 返回经单阈值死区裁切后的归一化水平误差 [-1, 1]（右为正）。
func horizontalErr(p Params, b Box) float64 {
	err := horizontalRawErr(p, b)
	if math.Abs(err) < p.Deadzone {
		return 0
	}
	return err
}

// verticalRawErr 计算未经过死区的归一化垂直误差 [-1, 1]（人在画面中线下方为正）。
func verticalRawErr(p Params, b Box) float64 {
	cy := b.Y + b.H/2
	verr := (cy - p.FrameH/2) / (p.FrameH / 2)
	return clamp(verr, -1, 1)
}

// verticalErr 返回经单阈值死区裁切后的归一化垂直误差（主流程使用施密特滞回）。
func verticalErr(p Params, b Box) float64 {
	verr := verticalRawErr(p, b)
	if math.Abs(verr) < p.VertDeadzone {
		return 0
	}
	return verr
}

// throttleFromHeight 把框高比线性映射到 [0, MaxThrottle]。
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
		throttle = float64(p.MaxThrottle) * (p.NearHeight - h) / span
	}
	return int8(clamp(math.Round(throttle), 0, float64(p.MaxThrottle)))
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

// distancesDisagree 比较俯仰三角估距与针孔框高估距；相对差超 DisagreeRatio 返回真。
func distancesDisagree(p Params, pitch int, boxH float64) bool {
	dp, okP := pitchDistanceMM(p, pitch)
	db, okB := boxDistanceMM(p, boxH)
	if !okP || !okB || db <= 0 {
		return false
	}
	return math.Abs(dp-db)/db > p.DisagreeRatio
}

func pitchDistanceMM(p Params, pitch int) (float64, bool) {
	return pitchDistanceMMWithCenterY(p, pitch, p.FrameH/2)
}

// pitchDistanceMMWithCenterY 在舵机俯仰角基础上叠加框中心像素纵向残差角，
// 消除 VertDeadzone（±2.3°）导致的远距三角估距误差。
func pitchDistanceMMWithCenterY(p Params, pitch int, boxCenterY float64) (float64, bool) {
	sign := p.PitchSign
	if sign == 0 {
		sign = 1
	}
	depRad := (float64(pitch) - float64(p.LevelPitch)) * sign * math.Pi / 180
	if p.FrameH > 1 && p.VFOVDeg > 1 {
		focal := (p.FrameH / 2) / math.Tan(p.VFOVDeg*math.Pi/180/2)
		if focal > 0 {
			depRad += math.Atan2(boxCenterY-p.FrameH/2, focal)
		}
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
	if boxH <= 1 || p.FrameH <= 1 || p.VFOVDeg <= 1 || p.PersonHeightMM <= 0 {
		return 0, false
	}
	focal := (p.FrameH / 2) / math.Tan(p.VFOVDeg*math.Pi/180/2)
	d := p.PersonHeightMM * focal / boxH
	if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) {
		return 0, false
	}
	return d, true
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

// better 判断候选框 a 是否比 b 更值得跟踪：面积 > 水平居中度 > 置信度。
func better(p Params, a, b Box) bool {
	aa := a.W * a.H
	ba := b.W * b.H
	if aa != ba {
		return aa > ba
	}
	ac := math.Abs(a.X + a.W/2 - p.FrameW/2)
	bc := math.Abs(b.X + b.W/2 - p.FrameW/2)
	if ac != bc {
		return ac < bc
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
