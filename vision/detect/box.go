package detect

import (
	"math"
	"sort"
)

// DefaultMaxNMSCandidates 是 NMS 前默认保留的最高分候选框上限，防止暗场/噪点帧引发 O(N^2) 尾延迟尖刺。
const DefaultMaxNMSCandidates = 200

func isFinite(v float64) bool {
	return !math.IsNaN(v) && !math.IsInf(v, 0)
}

// IsFiniteBox 返回检测框坐标、尺寸与置信度是否均为有限实数。
func IsFiniteBox(b Box) bool {
	return isFinite(b.X) && isFinite(b.Y) && isFinite(b.W) && isFinite(b.H) && isFinite(b.Score)
}

// IoU 计算两个矩形框的交并比（Intersection over Union），范围 [0, 1]。
func IoU(a, b Box) float64 {
	if !IsFiniteBox(a) || !IsFiniteBox(b) || a.W <= 0 || a.H <= 0 || b.W <= 0 || b.H <= 0 {
		return 0
	}
	x1 := max(a.X, b.X)
	y1 := max(a.Y, b.Y)
	x2 := min(a.X+a.W, b.X+b.W)
	y2 := min(a.Y+a.H, b.Y+b.H)
	iw := x2 - x1
	ih := y2 - y1
	if iw <= 0 || ih <= 0 {
		return 0
	}
	inter := iw * ih
	union := a.W*a.H + b.W*b.H - inter
	if union <= 0 {
		return 0
	}
	return inter / union
}

// NMS 按分数降序执行带候选数上限的贪心非极大值抑制，丢弃与已保留框 IoU > iouThresh 的候选框。
// maxCandidates <= 0 时使用 DefaultMaxNMSCandidates；不修改输入切片。
func NMS(boxes []Box, iouThresh float64, maxCandidates int) []Box {
	if len(boxes) == 0 {
		return nil
	}
	if maxCandidates <= 0 {
		maxCandidates = DefaultMaxNMSCandidates
	}
	order := make([]int, 0, len(boxes))
	for i, b := range boxes {
		if IsFiniteBox(b) && b.W > 0 && b.H > 0 {
			order = append(order, i)
		}
	}
	if len(order) == 0 {
		return nil
	}
	sort.Slice(order, func(i, j int) bool {
		return boxes[order[i]].Score > boxes[order[j]].Score
	})
	if len(order) > maxCandidates {
		order = order[:maxCandidates]
	}

	suppressed := make([]bool, len(order))
	out := make([]Box, 0, min(len(order), 32))
	for p1 := 0; p1 < len(order); p1++ {
		if suppressed[p1] {
			continue
		}
		bi := boxes[order[p1]]
		out = append(out, bi)
		for p2 := p1 + 1; p2 < len(order); p2++ {
			if suppressed[p2] {
				continue
			}
			if IoU(bi, boxes[order[p2]]) > iouThresh {
				suppressed[p2] = true
			}
		}
	}
	return out
}

// ClipBox 将检测框裁切到 [0, frameW] × [0, frameH] 画幅内，防止贴边负坐标或越界污染下游测距。
func ClipBox(b Box, frameW, frameH float64) Box {
	if !IsFiniteBox(b) {
		return Box{}
	}
	if !(frameW > 0 && frameH > 0) || !isFinite(frameW) || !isFinite(frameH) {
		return b
	}
	x1 := ClampCoord(b.X, frameW)
	y1 := ClampCoord(b.Y, frameH)
	x2 := ClampCoord(b.X+b.W, frameW)
	y2 := ClampCoord(b.Y+b.H, frameH)
	b.X = x1
	b.Y = y1
	b.W = max(0, x2-x1)
	b.H = max(0, y2-y1)
	return b
}

// SanitizeBox 将 Box 及可选 Keypoints 中的 NaN/Inf 清洗为 0，保障 JSON 编码永不因非有限浮点失败。
func SanitizeBox(b Box) Box {
	clean := func(v float64) float64 {
		if isFinite(v) {
			return v
		}
		return 0
	}
	out := Box{
		X:     clean(b.X),
		Y:     clean(b.Y),
		W:     clean(b.W),
		H:     clean(b.H),
		Score: clean(b.Score),
	}
	if len(b.Keypoints) > 0 {
		out.Keypoints = make([]Keypoint, len(b.Keypoints))
		for i, kp := range b.Keypoints {
			if isFinite(kp.X) && isFinite(kp.Y) && isFinite(kp.Conf) {
				out.Keypoints[i] = Keypoint{
					X:    math.Round(kp.X*10) / 10,
					Y:    math.Round(kp.Y*10) / 10,
					Conf: math.Round(kp.Conf*1000) / 1000,
				}
			}
		}
	}
	return out
}
