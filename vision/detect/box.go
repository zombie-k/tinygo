package detect

import (
	"math"
	"sort"
)

func isFinite(v float64) bool {
	return !math.IsNaN(v) && !math.IsInf(v, 0)
}

func isFiniteBox(b Box) bool {
	return isFinite(b.X) && isFinite(b.Y) && isFinite(b.W) && isFinite(b.H) && isFinite(b.Score)
}

// ============================================================================
// 所有检测模型共享的纯 Go 几何框运算（IoU / NMS / ClipBox）
// ============================================================================

// IoU 计算两个矩形框的交并比（Intersection over Union），范围 [0, 1]。
func IoU(a, b Box) float64 {
	if !isFiniteBox(a) || !isFiniteBox(b) || a.W <= 0 || a.H <= 0 || b.W <= 0 || b.H <= 0 {
		return 0
	}
	x1 := a.X
	if b.X > x1 {
		x1 = b.X
	}
	y1 := a.Y
	if b.Y > y1 {
		y1 = b.Y
	}
	x2 := a.X + a.W
	if r := b.X + b.W; r < x2 {
		x2 = r
	}
	y2 := a.Y + a.H
	if r := b.Y + b.H; r < y2 {
		y2 = r
	}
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

// NMS 按分数从高到低执行贪心非极大值抑制，丢弃与已保留高分框 IoU 严格大于 iouThresh 的候选框。
// 不修改输入切片，返回新切片（按分数降序排列）。
func NMS(boxes []Box, iouThresh float64) []Box {
	if len(boxes) == 0 {
		return nil
	}
	order := make([]int, 0, len(boxes))
	for i, b := range boxes {
		if isFiniteBox(b) && b.W > 0 && b.H > 0 {
			order = append(order, i)
		}
	}
	if len(order) == 0 {
		return nil
	}
	sort.Slice(order, func(i, j int) bool {
		return boxes[order[i]].Score > boxes[order[j]].Score
	})
	kept := make([]bool, len(boxes))
	for i := range kept {
		kept[i] = true
	}
	var out []Box
	for p1, i := range order {
		if !kept[i] {
			continue
		}
		out = append(out, boxes[i])
		for p2 := p1 + 1; p2 < len(order); p2++ {
			j := order[p2]
			if !kept[j] {
				continue
			}
			if IoU(boxes[i], boxes[j]) > iouThresh {
				kept[j] = false
			}
		}
	}
	return out
}

// ClipBox 将检测框裁切到 [0, frameW] × [0, frameH] 画幅范围内，
// 防止贴边负坐标或越界扭曲面积比较与下游单目估距。
func ClipBox(b Box, frameW, frameH float64) Box {
	if !isFiniteBox(b) {
		return Box{}
	}
	if !(frameW > 0 && frameH > 0) || !isFinite(frameW) || !isFinite(frameH) {
		return b
	}
	x1 := b.X
	y1 := b.Y
	x2 := b.X + b.W
	y2 := b.Y + b.H
	if x1 < 0 {
		x1 = 0
	} else if x1 > frameW {
		x1 = frameW
	}
	if y1 < 0 {
		y1 = 0
	} else if y1 > frameH {
		y1 = frameH
	}
	if x2 < 0 {
		x2 = 0
	} else if x2 > frameW {
		x2 = frameW
	}
	if y2 < 0 {
		y2 = 0
	} else if y2 > frameH {
		y2 = frameH
	}
	b.X = x1
	b.Y = y1
	if x2 > x1 {
		b.W = x2 - x1
	} else {
		b.W = 0
	}
	if y2 > y1 {
		b.H = y2 - y1
	} else {
		b.H = 0
	}
	return b
}
