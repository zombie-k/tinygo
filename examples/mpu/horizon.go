package main

import "github.com/zombie-k/tinygo/pkg/oleddma"

// 水平仪布局（128×64）
//
//	左：气泡水平仪 + 简易地平线（俯仰/横滚）
//	右：偏航刻度带
//	底：数字读数

const (
	hzCX, hzCY int16 = 30, 26
	hzR        int16 = 22
	yawX0      int16 = 68
	yawW       int16 = 58
)

func drawLine(o *oleddma.Device, x0, y0, x1, y1 int16) {
	dx := abs16(x1 - x0)
	dy := -abs16(y1 - y0)
	sx, sy := int16(1), int16(1)
	if x0 > x1 {
		sx = -1
	}
	if y0 > y1 {
		sy = -1
	}
	err := dx + dy
	for {
		o.SetPixel(x0, y0, true)
		if x0 == x1 && y0 == y1 {
			break
		}
		e2 := 2 * err
		if e2 >= dy {
			err += dy
			x0 += sx
		}
		if e2 <= dx {
			err += dx
			y0 += sy
		}
	}
}

func drawCircle(o *oleddma.Device, cx, cy, r int16) {
	x, y := r, int16(0)
	err := int16(1 - r) // midpoint
	for x >= y {
		o.SetPixel(cx+x, cy+y, true)
		o.SetPixel(cx+y, cy+x, true)
		o.SetPixel(cx-y, cy+x, true)
		o.SetPixel(cx-x, cy+y, true)
		o.SetPixel(cx-x, cy-y, true)
		o.SetPixel(cx-y, cy-x, true)
		o.SetPixel(cx+y, cy-x, true)
		o.SetPixel(cx+x, cy-y, true)
		y++
		if err < 0 {
			err += 2*y + 1
		} else {
			x--
			err += 2*(y-x) + 1
		}
	}
}

func fillBubble(o *oleddma.Device, cx, cy, r int16) {
	for dy := -r; dy <= r; dy++ {
		for dx := -r; dx <= r; dx++ {
			if dx*dx+dy*dy <= r*r {
				o.SetPixel(cx+dx, cy+dy, true)
			}
		}
	}
}

// drawAttitude
//
//	pitchCenti / rollCenti：0.01°，相对「车平放」
//	yawDeg：相对偏航（度）
func drawAttitude(o *oleddma.Device, pitchCenti, rollCenti, yawDeg int32, axisName string) {
	o.Clear()

	// —— 左：水平仪 ——
	drawCircle(o, hzCX, hzCY, hzR)
	// 准星
	drawLine(o, hzCX-3, hzCY, hzCX+3, hzCY)
	drawLine(o, hzCX, hzCY-3, hzCX, hzCY+3)

	// 地平线：俯仰上下平移，横滚让两端错位（小角度近似，无浮点）
	oy := clamp16(int16(pitchCenti*int32(hzR)/4500), -hzR+4, hzR-4)
	ex := clamp16(int16(rollCenti*int32(hzR)/4500), -hzR+4, hzR-4)
	drawLine(o, hzCX-hzR+3, hzCY+oy+ex, hzCX+hzR-3, hzCY+oy-ex)

	// 气泡：落在倾斜方向（水平时在中心）
	bx := clamp16(hzCX+int16(rollCenti*int32(hzR-6)/4500), hzCX-hzR+6, hzCX+hzR-6)
	by := clamp16(hzCY+int16(pitchCenti*int32(hzR-6)/4500), hzCY-hzR+6, hzCY+hzR-6)
	fillBubble(o, bx, by, 2)

	o.DrawText(2, 50, "P"+itoa(int(pitchCenti/100)))
	o.DrawText(2, 57, "R"+itoa(int(rollCenti/100)))

	// —— 右：偏航带 ——
	// 外框
	drawLine(o, yawX0, 2, yawX0+yawW, 2)
	drawLine(o, yawX0, 46, yawX0+yawW, 46)
	drawLine(o, yawX0, 2, yawX0, 46)
	drawLine(o, yawX0+yawW, 2, yawX0+yawW, 46)
	// 中心准线
	mid := yawX0 + yawW/2
	drawLine(o, mid, 4, mid, 44)

	// 刻度随 yaw 滚动（每 10° 一根）
	yaw := yawDeg % 360
	if yaw < 0 {
		yaw += 360
	}
	// 中心对准当前 yaw；左右各约 ±60°
	for d := int32(-60); d <= 60; d += 10 {
		ang := yaw + d
		for ang < 0 {
			ang += 360
		}
		for ang >= 360 {
			ang -= 360
		}
		x := mid + int16(d) // 1° ≈ 1px
		if x < yawX0+2 || x > yawX0+yawW-2 {
			continue
		}
		h := int16(4)
		if ang%30 == 0 {
			h = 8
		}
		drawLine(o, x, 24-h, x, 24+h)
		if ang%90 == 0 {
			label := "N"
			switch ang {
			case 90:
				label = "E"
			case 180:
				label = "S"
			case 270:
				label = "W"
			case 0:
				label = "N"
			}
			o.DrawText(x-2, 6, label)
		}
	}

	o.DrawText(yawX0+2, 50, "Y"+itoa(int(yawDeg)))
	o.DrawText(yawX0+2, 57, "up"+axisName)
}

func abs16(v int16) int16 {
	if v < 0 {
		return -v
	}
	return v
}

func clamp16(v, lo, hi int16) int16 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}
