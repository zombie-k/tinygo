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
	colCandidate = color.RGBA{R: 130, G: 190, B: 230, A: 255}
	colFiltered  = color.RGBA{R: 110, G: 110, B: 120, A: 255}
	colSelected  = color.RGBA{R: 40, G: 235, B: 110, A: 255}
	colLocked    = color.RGBA{R: 255, G: 195, B: 30, A: 255}
	colVeto      = color.RGBA{R: 245, G: 65, B: 65, A: 255}
	colCenter    = color.RGBA{R: 230, G: 245, B: 255, A: 255}
	colDeadzone  = color.RGBA{R: 220, G: 210, B: 90, A: 255}
	colVector    = color.RGBA{R: 255, G: 110, B: 210, A: 255}
	colHudBg     = color.RGBA{R: 18, G: 22, B: 28, A: 255}
	colText      = color.RGBA{R: 235, G: 240, B: 245, A: 255}
	colAccent    = color.RGBA{R: 80, G: 205, B: 255, A: 255}

	faceKPColors = [5]color.RGBA{
		{R: 60, G: 240, B: 255, A: 255},
		{R: 60, G: 240, B: 255, A: 255},
		{R: 255, G: 230, B: 60, A: 255},
		{R: 255, G: 130, B: 90, A: 255},
		{R: 255, G: 130, B: 90, A: 255},
	}

	coco17Edges = [][2]int{
		{0, 1}, {0, 2}, {1, 3}, {2, 4},
		{5, 6}, {5, 7}, {7, 9}, {6, 8}, {8, 10},
		{5, 11}, {6, 12}, {11, 12},
		{11, 13}, {13, 15}, {12, 14}, {14, 16},
	}
)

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

	hDZ, vDZ := p.EffectiveDeadzone()
	dzW := int(math.Round(hDZ * float64(w) / 2.0))
	dzH := int(math.Round(vDZ * float64(h) / 2.0))
	gocv.Rectangle(img, image.Rect(cxImg-dzW, cyImg-dzH, cxImg+dzW, cyImg+dzH), colDeadzone, 1)
	gocv.Line(img, image.Pt(cxImg-14, cyImg), image.Pt(cxImg+14, cyImg), colCenter, 1)
	gocv.Line(img, image.Pt(cxImg, cyImg-14), image.Pt(cxImg, cyImg+14), colCenter, 1)
	gocv.Circle(img, image.Pt(cxImg, cyImg), 3, colCenter, -1)

	for i, b := range boxes {
		if dec.HasSelected && i == dec.SelectedIndex {
			continue
		}
		rect := boxToRect(b, w, h)
		col := colCandidate
		if b.Score < p.MinScore || b.H/float64(h) < p.MinHeight {
			col = colFiltered
		}
		gocv.Rectangle(img, rect, col, 1)
		drawKeypoints(img, b, w, h, false)
	}

	if dec.HasSelected {
		if dec.RawSelected.W > 0 && dec.RawSelected.H > 0 {
			gocv.Rectangle(img, boxToRect(dec.RawSelected, w, h), colCandidate, 1)
		}
		sel := dec.Selected
		rect := boxToRect(sel, w, h)
		col, tag := colSelected, "TARGET"
		switch {
		case dec.State == "VETO":
			col, tag = colVeto, "VETO"
		case dec.State == "PAUSED":
			col, tag = colAccent, "PAUSED"
		case dec.TrackLocked:
			col, tag = colLocked, "LOCKED"
		}
		gocv.Rectangle(img, rect, col, 3)

		kpSrc := dec.RawSelected
		if dec.SelectedIndex >= 0 && dec.SelectedIndex < len(boxes) {
			kpSrc = boxes[dec.SelectedIndex]
		}
		drawKeypoints(img, kpSrc, w, h, true)

		tx, ty := int(math.Round(sel.X+sel.W/2)), int(math.Round(sel.Y+sel.H/2))
		gocv.Line(img, image.Pt(cxImg, cyImg), image.Pt(tx, ty), colVector, 2)
		gocv.Circle(img, image.Pt(tx, ty), 5, col, -1)
		lbl := fmt.Sprintf("[%s] %.2f h=%.0f%% dx=%+.2f dy=%+.2f",
			tag, sel.Score, dec.HeightRatio*100, dec.HorizErr, dec.VertErr)
		gocv.PutText(img, lbl, image.Pt(rect.Min.X, max(20, rect.Min.Y-8)), gocv.FontHersheySimplex, 0.50, col, 2)
	}

	gocv.Rectangle(img, image.Rect(0, 0, w, 58), colHudBg, -1)
	line1 := fmt.Sprintf("STATE:%-6s [%s] | THR:%+3d%%  TRN:%+4d  PIT:%3d  YAW:%3d | FPS:%4.1f  INF:%4.1fms",
		dec.State, dec.Mode, cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Yaw, fps, inferMs)
	gocv.PutText(img, line1, image.Pt(10, 22), gocv.FontHersheySimplex, 0.46, colSelected, 1)
	line2 := fmt.Sprintf("DET:%s  BOXES:%d  d_box=%.0fmm  d_pit=%.0fmm  [Q]Quit [P]Pause [R]Reset [S]Snap",
		detName, len(boxes), dec.BoxDistMM, dec.PitchDistMM)
	gocv.PutText(img, line2, image.Pt(10, 46), gocv.FontHersheySimplex, 0.44, colText, 1)
}

func isFiniteKP(kp follow.Keypoint, minConf float64, w, h int) bool {
	return !math.IsNaN(kp.X) && !math.IsInf(kp.X, 0) &&
		!math.IsNaN(kp.Y) && !math.IsInf(kp.Y, 0) &&
		!math.IsNaN(kp.Conf) && !math.IsInf(kp.Conf, 0) &&
		kp.X >= 0 && kp.X <= float64(w) && kp.Y >= 0 && kp.Y <= float64(h) && kp.Conf >= minConf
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
			if isFiniteKP(kp, 1e-6, w, h) {
				gocv.Circle(img, kpToPt(kp.X, kp.Y, w, h), rad, faceKPColors[i], -1)
			}
		}
	case 17:
		lineW, rad := 1, 2
		if selected {
			lineW, rad = 2, 3
		}
		for _, e := range coco17Edges {
			a, c := kps[e[0]], kps[e[1]]
			if isFiniteKP(a, 0.30, w, h) && isFiniteKP(c, 0.30, w, h) {
				gocv.Line(img, kpToPt(a.X, a.Y, w, h), kpToPt(c.X, c.Y, w, h), colAccent, lineW)
			}
		}
		for _, kp := range kps {
			if isFiniteKP(kp, 0.30, w, h) {
				gocv.Circle(img, kpToPt(kp.X, kp.Y, w, h), rad, colLocked, -1)
			}
		}
	}
}

func kpToPt(x, y float64, w, h int) image.Point {
	return image.Pt(max(0, min(w-1, int(math.Round(x)))), max(0, min(h-1, int(math.Round(y)))))
}

func boxToRect(b follow.Box, w, h int) image.Rectangle {
	return image.Rect(
		max(0, int(math.Floor(b.X))),
		max(0, int(math.Floor(b.Y))),
		min(w-1, int(math.Ceil(b.X+b.W))),
		min(h-1, int(math.Ceil(b.Y+b.H))),
	)
}
