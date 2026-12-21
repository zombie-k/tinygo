//go:build ort

package main

import (
	"fmt"
	"image"
	"image/color"
	"math"

	"github.com/zombie-k/tinygo/vision/follow"
	"gocv.io/x/gocv"
)

var (
	colCandidate = color.RGBA{R: 130, G: 190, B: 230, A: 255} // 普通候选框：浅青
	colFiltered  = color.RGBA{R: 110, G: 110, B: 120, A: 255} // 未过阈值/过矮：深灰
	colSelected  = color.RGBA{R: 40, G: 235, B: 110, A: 255}  // 选中目标：亮绿
	colLocked    = color.RGBA{R: 255, G: 195, B: 30, A: 255}  // IoU 连续锁定：金色
	colVeto      = color.RGBA{R: 245, G: 65, B: 65, A: 255}   // 距离否决：亮红
	colCenter    = color.RGBA{R: 230, G: 245, B: 255, A: 255} // 图像中心十字：白青
	colDeadzone  = color.RGBA{R: 220, G: 210, B: 90, A: 255}  // 水平/垂直死区框：淡黄
	colVector    = color.RGBA{R: 255, G: 110, B: 210, A: 255} // 中心→目标误差向量：品红
	colHudBg     = color.RGBA{R: 18, G: 22, B: 28, A: 255}
	colText      = color.RGBA{R: 235, G: 240, B: 245, A: 255}
	colAccent    = color.RGBA{R: 80, G: 205, B: 255, A: 255}

	// 人脸 5 点配色：右眼/左眼/鼻尖/右嘴角/左嘴角
	faceKPColors = [5]color.RGBA{
		{R: 60, G: 240, B: 255, A: 255},
		{R: 60, G: 240, B: 255, A: 255},
		{R: 255, G: 230, B: 60, A: 255},
		{R: 255, G: 130, B: 90, A: 255},
		{R: 255, G: 130, B: 90, A: 255},
	}

	// COCO-17 人体骨架连线对
	coco17Edges = [][2]int{
		{0, 1}, {0, 2}, {1, 3}, {2, 4}, // 头部五官
		{5, 6}, {5, 7}, {7, 9}, {6, 8}, {8, 10}, // 双肩与双臂
		{5, 11}, {6, 12}, {11, 12}, // 躯干
		{11, 13}, {13, 15}, {12, 14}, {14, 16}, // 双腿
	}
)

// drawDecisionOverlay 在视频帧上完整渲染决策过程：
//  1. 图像中心十字线 + 水平/垂直死区框；
//  2. 所有候选框（区分过滤/合格）与高亮的最终选中框 + 5点/17点关键点骨架；
//  3. 目标中心点 + 从画面中心指向目标中心的误差连线；
//  4. 顶部状态栏 + 底部油门/转向/俯仰实时仪表条与几何估距诊断。
func drawDecisionOverlay(
	img *gocv.Mat,
	detName string,
	p follow.Params,
	boxes []follow.Box,
	cmd follow.Command,
	dec follow.Decision,
	fps, inferMs float64,
) {
	if img == nil || img.Empty() {
		return
	}
	w, h := img.Cols(), img.Rows()
	if w <= 0 || h <= 0 {
		return
	}
	cxImg, cyImg := w/2, h/2

	// 1. 绘制水平/垂直死区矩形与图像中心十字线
	hDZ, vDZ := p.EffectiveDeadzone()
	dzW := int(math.Round(hDZ * float64(w) / 2.0))
	dzH := int(math.Round(vDZ * float64(h) / 2.0))
	gocv.Rectangle(img, image.Rect(cxImg-dzW, cyImg-dzH, cxImg+dzW, cyImg+dzH), colDeadzone, 1)
	gocv.Line(img, image.Pt(cxImg-14, cyImg), image.Pt(cxImg+14, cyImg), colCenter, 1)
	gocv.Line(img, image.Pt(cxImg, cyImg-14), image.Pt(cxImg, cyImg+14), colCenter, 1)
	gocv.Circle(img, image.Pt(cxImg, cyImg), 3, colCenter, -1)

	// 2. 绘制所有检测到的候选框
	for i, b := range boxes {
		if dec.HasSelected && i == dec.SelectedIndex {
			continue // 选中框最后绘制以置顶高亮
		}
		rect := boxToRect(b, w, h)
		col := colCandidate
		if b.Score < p.MinScore || b.H/float64(h) < p.MinHeight {
			col = colFiltered
		}
		gocv.Rectangle(img, rect, col, 1)
		drawKeypoints(img, b, w, h, false)
		lbl := fmt.Sprintf("#%d %.2f h=%.0f%%", i, b.Score, b.H/float64(h)*100)
		gocv.PutText(img, lbl, image.Pt(rect.Min.X, max(16, rect.Min.Y-4)),
			gocv.FontHersheySimplex, 0.42, col, 1)
	}

	// 3. 高亮绘制最终选中的目标框（浅细框为原始未滤波框，亮粗框为 One-Euro 滤波后的控制框）
	if dec.HasSelected {
		if dec.RawSelected.W > 0 && dec.RawSelected.H > 0 {
			rawRect := boxToRect(dec.RawSelected, w, h)
			gocv.Rectangle(img, rawRect, colCandidate, 1)
		}
		sel := dec.Selected
		rect := boxToRect(sel, w, h)
		col := colSelected
		tag := "TARGET"
		if dec.State == "VETO" {
			col = colVeto
			tag = "VETO"
		} else if dec.State == "PAUSED" {
			col = colAccent
			tag = "PAUSED"
		} else if dec.TrackLocked {
			col = colLocked
			tag = "LOCKED"
		}
		gocv.Rectangle(img, rect, col, 3)

		// 从原始选中框取关键点（One-Euro 仅平滑矩形框，不丢弃关键点）
		kpSrc := dec.RawSelected
		if dec.SelectedIndex >= 0 && dec.SelectedIndex < len(boxes) {
			kpSrc = boxes[dec.SelectedIndex]
		}
		drawKeypoints(img, kpSrc, w, h, true)

		tx := int(math.Round(sel.X + sel.W/2))
		ty := int(math.Round(sel.Y + sel.H/2))
		gocv.Line(img, image.Pt(cxImg, cyImg), image.Pt(tx, ty), colVector, 2)
		gocv.Circle(img, image.Pt(tx, ty), 5, col, -1)
		gocv.Circle(img, image.Pt(tx, ty), 8, colCenter, 1)

		lbl := fmt.Sprintf("[%s] %.2f h=%.0f%% dx=%+.2f dy=%+.2f",
			tag, sel.Score, dec.HeightRatio*100, dec.HorizErr, dec.VertErr)
		gocv.PutText(img, lbl, image.Pt(rect.Min.X, max(20, rect.Min.Y-8)),
			gocv.FontHersheySimplex, 0.50, col, 2)
	}

	// 4. 顶部控制参数与几何诊断 HUD
	gocv.Rectangle(img, image.Rect(0, 0, w, 62), colHudBg, -1)
	stateCol := colSelected
	switch dec.State {
	case "VETO":
		stateCol = colVeto
	case "PAUSED", "SCAN":
		stateCol = colAccent
	case "HOLD", "RETURN":
		stateCol = colLocked
	case "IDLE":
		stateCol = colCandidate
	}
	line1 := fmt.Sprintf("STATE:%-6s [%s] | THR:%+3d%%  TRN:%+4d  PIT:%3d  YAW:%3d | FPS:%4.1f  INF:%4.1fms",
		dec.State, dec.Mode, cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Yaw, fps, inferMs)
	gocv.PutText(img, line1, image.Pt(10, 22), gocv.FontHersheySimplex, 0.46, stateCol, 1)

	dBox := "--"
	if dec.BoxDistMM > 0 {
		dBox = fmt.Sprintf("%.2fm", dec.BoxDistMM/1000.0)
	}
	dPit := "--"
	if dec.PitchDistMM > 0 {
		dPit = fmt.Sprintf("%.2fm", dec.PitchDistMM/1000.0)
	}
	line2 := fmt.Sprintf("DET:%s  BOXES:%d  d_box:%s  d_pit:%s  clip:%v  dis:%v  [Q]Quit [P]Pause [R]Reset [S]Snap",
		detName, len(boxes), dBox, dPit, dec.BottomClipped, dec.DistDisagree)
	gocv.PutText(img, line2, image.Pt(10, 48), gocv.FontHersheySimplex, 0.44, colText, 1)

	// 5. 底部油门与转向可视化进度条
	barY := h - 26
	gocv.Rectangle(img, image.Rect(0, barY-8, w, h), colHudBg, -1)

	// 油门条（左半区）
	thrX0, thrW := 60, 140
	gocv.PutText(img, "THR", image.Pt(10, barY+8), gocv.FontHersheySimplex, 0.45, colAccent, 1)
	gocv.Rectangle(img, image.Rect(thrX0, barY-2, thrX0+thrW, barY+10), colFiltered, 1)
	if p.MaxThrottle > 0 && cmd.Throttle > 0 {
		fill := int(float64(cmd.Throttle) / float64(p.MaxThrottle) * float64(thrW))
		if fill > thrW {
			fill = thrW
		}
		gocv.Rectangle(img, image.Rect(thrX0, barY-2, thrX0+fill, barY+10), colSelected, -1)
	}

	// 转向双向条（右半区）
	trnMid, trnHalf := 320, 90
	gocv.PutText(img, "TURN", image.Pt(220, barY+8), gocv.FontHersheySimplex, 0.45, colAccent, 1)
	gocv.Rectangle(img, image.Rect(trnMid-trnHalf, barY-2, trnMid+trnHalf, barY+10), colFiltered, 1)
	gocv.Line(img, image.Pt(trnMid, barY-4), image.Pt(trnMid, barY+12), colCenter, 1)
	if p.MaxTurn > 0 && cmd.Turn != 0 {
		dx := int(float64(cmd.Turn) / float64(p.MaxTurn) * float64(trnHalf))
		if dx > 0 {
			gocv.Rectangle(img, image.Rect(trnMid, barY-2, trnMid+dx, barY+10), colLocked, -1)
		} else {
			gocv.Rectangle(img, image.Rect(trnMid+dx, barY-2, trnMid, barY+10), colLocked, -1)
		}
	}

	// 俯仰与水平角标尺（最右）
	pitTxt := fmt.Sprintf("P:%d Y:%d(%+.0f)", cmd.Pitch, cmd.Yaw, dec.YawOffsetDeg)
	gocv.PutText(img, pitTxt, image.Pt(435, barY+8), gocv.FontHersheySimplex, 0.46, colText, 1)
}

func isFiniteKP(kp follow.Keypoint, minConf float64, w, h int) bool {
	return !math.IsNaN(kp.X) && !math.IsInf(kp.X, 0) &&
		!math.IsNaN(kp.Y) && !math.IsInf(kp.Y, 0) &&
		!math.IsNaN(kp.Conf) && !math.IsInf(kp.Conf, 0) &&
		kp.X >= 0 && kp.X <= float64(w) &&
		kp.Y >= 0 && kp.Y <= float64(h) &&
		kp.Conf >= minConf
}

func drawKeypoints(img *gocv.Mat, b follow.Box, w, h int, selected bool) {
	kps := b.Keypoints
	switch len(kps) {
	case 5:
		rad := 2
		if selected {
			rad = 3
		}
		for i, kp := range kps {
			if !isFiniteKP(kp, 1e-6, w, h) {
				continue
			}
			gocv.Circle(img, kpToPt(kp.X, kp.Y, w, h), rad, faceKPColors[i], -1)
		}
	case 17:
		const minKPConf = 0.30
		lineW, rad := 1, 2
		if selected {
			lineW, rad = 2, 3
		}
		for _, e := range coco17Edges {
			a, c := kps[e[0]], kps[e[1]]
			if !isFiniteKP(a, minKPConf, w, h) || !isFiniteKP(c, minKPConf, w, h) {
				continue
			}
			gocv.Line(img, kpToPt(a.X, a.Y, w, h), kpToPt(c.X, c.Y, w, h), colAccent, lineW)
		}
		for _, kp := range kps {
			if !isFiniteKP(kp, minKPConf, w, h) {
				continue
			}
			gocv.Circle(img, kpToPt(kp.X, kp.Y, w, h), rad, colLocked, -1)
		}
	}
}

func kpToPt(x, y float64, w, h int) image.Point {
	px := max(0, min(w-1, int(math.Round(x))))
	py := max(0, min(h-1, int(math.Round(y))))
	return image.Pt(px, py)
}

func boxToRect(b follow.Box, w, h int) image.Rectangle {
	x0 := max(0, int(math.Floor(b.X)))
	y0 := max(0, int(math.Floor(b.Y)))
	x1 := min(w-1, int(math.Ceil(b.X+b.W)))
	y1 := min(h-1, int(math.Ceil(b.Y+b.H)))
	return image.Rect(x0, y0, x1, y1)
}
