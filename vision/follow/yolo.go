package follow

import (
	"image"
	"math"
)

// 这一文件把一张图变成 YOLOv8 能吃的张量，再把输出变回原图上的人框。
// 全程纯 Go：go test 不链接 ONNX Runtime，也不链接 OpenCV。
//
// 原理：YOLOv8n 固定吃 1×3×320×320。原图先按短边比例缩放，多出来的边用
// 114/255 的灰边补上（letterbox），这样人和车不被拉变形。张量按 NCHW 排，
// R 在前、B 在后，数值是 0..1。模型输出是每个锚点的 cx,cy,w,h 加 80 个类别
// 分数；人是 COCO 类 0，落在第 5 个通道（下标 4）。只认这一类，不做身份识别。
// 框先留在 320 空间，MapBox 再用 letterbox 的 scale 和灰边把坐标映回原图。

// LetterboxParams 把 src 装进 dst×dst，保持比例。scale 是原图到目标图的缩放，
// padX、padY 是左、上的填充像素。短边决定 scale，长边方向才有灰边。
func LetterboxParams(srcW, srcH, dst int) (scale, padX, padY float64) {
	if srcW <= 0 || srcH <= 0 || dst <= 0 {
		return 0, 0, 0
	}
	sx := float64(dst) / float64(srcW)
	sy := float64(dst) / float64(srcH)
	scale = sx
	if sy < sx {
		scale = sy
	}
	newW := float64(srcW) * scale
	newH := float64(srcH) * scale
	padX = (float64(dst) - newW) / 2
	padY = (float64(dst) - newH) / 2
	return scale, padX, padY
}

// FillInput 把 img letterbox 进 NCHW 的 dst（长度 3*dstSize*dstSize），像素除以 255。
// 填充值是 114/255。返回与 LetterboxParams 相同的 scale、padX、padY。
func FillInput(img image.Image, dst []float32, dstSize int) (scale, padX, padY float64) {
	if dstSize <= 0 {
		return 0, 0, 0
	}
	n := dstSize * dstSize
	if len(dst) < 3*n {
		return 0, 0, 0
	}
	pad := float32(114) / 255
	for i := 0; i < 3*n; i++ {
		dst[i] = pad
	}
	if img == nil {
		return 0, 0, 0
	}
	b := img.Bounds()
	srcW := b.Dx()
	srcH := b.Dy()
	scale, padX, padY = LetterboxParams(srcW, srcH, dstSize)
	if scale == 0 {
		return scale, padX, padY
	}
	for y := 0; y < dstSize; y++ {
		sy := (float64(y) + 0.5 - padY) / scale
		if sy < 0 {
			continue
		}
		iy := int(sy)
		if iy >= srcH {
			continue
		}
		for x := 0; x < dstSize; x++ {
			sx := (float64(x) + 0.5 - padX) / scale
			if sx < 0 {
				continue
			}
			ix := int(sx)
			if ix >= srcW {
				continue
			}
			r, g, bv, _ := img.At(b.Min.X+ix, b.Min.Y+iy).RGBA()
			base := y*dstSize + x
			dst[0*n+base] = float32(r) / 65535
			dst[1*n+base] = float32(g) / 65535
			dst[2*n+base] = float32(bv) / 65535
		}
	}
	return scale, padX, padY
}

// DecodeYOLOv8 读取通道优先的 YOLOv8 输出（前 4 通道 cx,cy,w,h，通道 4 是 person）。
// 返回的框在模型输入坐标系，左上角加宽高。只保留分数不低于 minScore 且几何有效的 person。
func DecodeYOLOv8(data []float32, anchors int, minScore float64) []Box {
	if anchors <= 0 || len(data) < 5*anchors {
		return nil
	}
	var boxes []Box
	for i := 0; i < anchors; i++ {
		score := float64(data[4*anchors+i])
		if math.IsNaN(score) || math.IsInf(score, 0) || score < minScore {
			continue
		}
		cx := float64(data[0*anchors+i])
		cy := float64(data[1*anchors+i])
		w := float64(data[2*anchors+i])
		h := float64(data[3*anchors+i])
		if w <= 0 || h <= 0 || math.IsNaN(cx) || math.IsNaN(cy) || math.IsNaN(w) || math.IsNaN(h) ||
			math.IsInf(cx, 0) || math.IsInf(cy, 0) || math.IsInf(w, 0) || math.IsInf(h, 0) {
			continue
		}
		boxes = append(boxes, Box{
			X: cx - w/2, Y: cy - h/2, W: w, H: h, Score: score,
		})
	}
	return boxes
}

// NMS 按分数从高到低贪心保留。IoU 大于 iouThresh 的较低分框被丢掉。
func NMS(boxes []Box, iouThresh float64) []Box {
	order := make([]int, len(boxes))
	for i := range order {
		order[i] = i
	}
	for i := 0; i < len(order); i++ {
		best := i
		for j := i + 1; j < len(order); j++ {
			if boxes[order[j]].Score > boxes[order[best]].Score {
				best = j
			}
		}
		order[i], order[best] = order[best], order[i]
	}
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
			if iou(boxes[i], boxes[j]) > iouThresh {
				kept[j] = false
			}
		}
	}
	return out
}

func iou(a, b Box) float64 {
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

// ToChannelsFirst 把锚点优先的输出 [anchor, channel] 转成通道优先
// [channel, anchor]。Ultralytics 有时把 84 放在最后一维；DecodeYOLOv8
// 只吃通道优先，测试也只喂通道优先的切片。
func ToChannelsFirst(src []float32, channels, anchors int) []float32 {
	if channels <= 0 || anchors <= 0 {
		return nil
	}
	total := channels * anchors
	dst := make([]float32, total)
	if len(src) < total {
		return dst
	}
	for i := 0; i < anchors; i++ {
		for c := 0; c < channels; c++ {
			dst[c*anchors+i] = src[i*channels+c]
		}
	}
	return dst
}

// RawFrame 是连续内存的原始 BGR/BGRA 帧（通常直接来自 OpenCV Mat），
// 供 FillInputBGR 零分配、无接口派发地完成双线性 letterbox 预处理。
type RawFrame struct {
	W, H   int
	Stride int
	Ch     int // 3 (BGR) 或 4 (BGRA)
	Pix    []byte
}

// FillInputBGR 将原始 BGR/BGRA 帧按双线性插值 letterbox 进 NCHW 的 dst（RGB，0..1），
// 灰边填充 114/255。直接索引字节切片，避免 image.Image.At().RGBA() 接口装箱开销。
func FillInputBGR(frame RawFrame, dst []float32, dstSize int) (scale, padX, padY float64) {
	if dstSize <= 0 {
		return 0, 0, 0
	}
	n := dstSize * dstSize
	if len(dst) < 3*n {
		return 0, 0, 0
	}
	pad := float32(114) / 255
	for i := 0; i < 3*n; i++ {
		dst[i] = pad
	}
	if frame.W <= 0 || frame.H <= 0 || frame.Ch < 3 || frame.Stride < frame.W*frame.Ch || len(frame.Pix) < frame.H*frame.Stride {
		return 0, 0, 0
	}
	scale, padX, padY = LetterboxParams(frame.W, frame.H, dstSize)
	if scale == 0 {
		return scale, padX, padY
	}
	invScale := 1.0 / scale
	const inv255 = float32(1.0 / 255.0)
	pix := frame.Pix
	ch := frame.Ch
	stride := frame.Stride
	maxX := frame.W - 1
	maxY := frame.H - 1

	for y := 0; y < dstSize; y++ {
		sy := (float64(y)+0.5-padY)*invScale - 0.5
		if sy < -0.5 || sy > float64(frame.H)-0.5 {
			continue
		}
		if sy < 0 {
			sy = 0
		} else if sy > float64(maxY) {
			sy = float64(maxY)
		}
		y0 := int(sy)
		y1 := y0 + 1
		if y1 > maxY {
			y1 = maxY
		}
		wy := float32(sy - float64(y0))
		wy0 := 1 - wy
		row0 := y0 * stride
		row1 := y1 * stride
		rowBase := y * dstSize

		for x := 0; x < dstSize; x++ {
			sx := (float64(x)+0.5-padX)*invScale - 0.5
			if sx < -0.5 || sx > float64(frame.W)-0.5 {
				continue
			}
			if sx < 0 {
				sx = 0
			} else if sx > float64(maxX) {
				sx = float64(maxX)
			}
			x0 := int(sx)
			x1 := x0 + 1
			if x1 > maxX {
				x1 = maxX
			}
			wx := float32(sx - float64(x0))
			wx0 := 1 - wx

			w00 := wy0 * wx0
			w01 := wy0 * wx
			w10 := wy * wx0
			w11 := wy * wx

			i00 := row0 + x0*ch
			i01 := row0 + x1*ch
			i10 := row1 + x0*ch
			i11 := row1 + x1*ch

			// OpenCV 通道序为 B(0), G(1), R(2)；模型输入为 NCHW 的 R(0), G(1), B(2)。
			r := (w00*float32(pix[i00+2]) + w01*float32(pix[i01+2]) + w10*float32(pix[i10+2]) + w11*float32(pix[i11+2])) * inv255
			g := (w00*float32(pix[i00+1]) + w01*float32(pix[i01+1]) + w10*float32(pix[i10+1]) + w11*float32(pix[i11+1])) * inv255
			b := (w00*float32(pix[i00+0]) + w01*float32(pix[i01+0]) + w10*float32(pix[i10+0]) + w11*float32(pix[i11+0])) * inv255

			base := rowBase + x
			dst[base] = r
			dst[n+base] = g
			dst[2*n+base] = b
		}
	}
	return scale, padX, padY
}

// MapBox 把模型输入坐标系的框映回原图：先去掉灰边，再除以缩放。
func MapBox(b Box, scale, padX, padY float64) Box {
	if scale == 0 {
		return b
	}
	b.X = (b.X - padX) / scale
	b.Y = (b.Y - padY) / scale
	b.W = b.W / scale
	b.H = b.H / scale
	return b
}

// ClipBox 把映回原图的框裁剪到 [0, frameW] × [0, frameH]，避免贴边负坐标或越界
// 扭曲面积比较与框高油门。
func ClipBox(b Box, frameW, frameH float64) Box {
	if frameW <= 0 || frameH <= 0 {
		return b
	}
	x1 := b.X
	y1 := b.Y
	x2 := b.X + b.W
	y2 := b.Y + b.H
	if x1 < 0 {
		x1 = 0
	}
	if y1 < 0 {
		y1 = 0
	}
	if x2 > frameW {
		x2 = frameW
	}
	if y2 > frameH {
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
