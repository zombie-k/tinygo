package follow

import "image"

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
	n := dstSize * dstSize
	pad := float32(114) / 255
	for i := range dst {
		dst[i] = pad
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
		iy := int(sy)
		if iy < 0 || iy >= srcH {
			continue
		}
		for x := 0; x < dstSize; x++ {
			sx := (float64(x) + 0.5 - padX) / scale
			ix := int(sx)
			if ix < 0 || ix >= srcW {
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
// 返回的框在模型输入坐标系，左上角加宽高。只保留分数不低于 minScore 的 person。
func DecodeYOLOv8(data []float32, anchors int, minScore float64) []Box {
	if anchors <= 0 || len(data) < 5*anchors {
		return nil
	}
	var boxes []Box
	for i := 0; i < anchors; i++ {
		score := float64(data[4*anchors+i])
		if score < minScore {
			continue
		}
		cx := float64(data[0*anchors+i])
		cy := float64(data[1*anchors+i])
		w := float64(data[2*anchors+i])
		h := float64(data[3*anchors+i])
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
	for _, i := range order {
		if !kept[i] {
			continue
		}
		out = append(out, boxes[i])
		for _, j := range order {
			if i == j || !kept[j] {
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
	dst := make([]float32, channels*anchors)
	if len(src) < channels*anchors || channels <= 0 || anchors <= 0 {
		return dst
	}
	for i := 0; i < anchors; i++ {
		for c := 0; c < channels; c++ {
			dst[c*anchors+i] = src[i*channels+c]
		}
	}
	return dst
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
