package detect

import (
	"image"
	"math"
)

// Letterbox 描述原图到网络输入张量的等比缩放与填充几何参数，供多模型插件复用。
type Letterbox struct {
	DstW, DstH int     // 网络输入宽高
	NewW, NewH int     // 等比缩放后的有效图像宽高
	PadX, PadY int     // 有效图像左上角偏移（top-left 对齐为 0；centered 对齐为 (Dst-New)/2）
	ScaleX     float64 // 实际水平缩放比 NewW / SrcW
	ScaleY     float64 // 实际垂直缩放比 NewH / SrcH
}

// ComputeLetterbox 计算从 (srcW, srcH) 到 (dstW, dstH) 的等比缩放参数。
// centered=true 居中填充（YOLO 系列），centered=false 左上角对齐填充（YuNet / SCRFD）。
func ComputeLetterbox(srcW, srcH, dstW, dstH int, centered bool) (Letterbox, bool) {
	if srcW <= 0 || srcH <= 0 || dstW <= 0 || dstH <= 0 {
		return Letterbox{}, false
	}
	scale := min(float64(dstW)/float64(srcW), float64(dstH)/float64(srcH))
	newW := max(1, min(dstW, int(math.Round(float64(srcW)*scale))))
	newH := max(1, min(dstH, int(math.Round(float64(srcH)*scale))))
	padX, padY := 0, 0
	if centered {
		padX = (dstW - newW) / 2
		padY = (dstH - newH) / 2
	}
	return Letterbox{
		DstW:   dstW,
		DstH:   dstH,
		NewW:   newW,
		NewH:   newH,
		PadX:   padX,
		PadY:   padY,
		ScaleX: float64(newW) / float64(srcW),
		ScaleY: float64(newH) / float64(srcH),
	}, true
}

// UnmapX 将网络输入 X 坐标逆映射回原图像素坐标。
func (lb Letterbox) UnmapX(x float64) float64 {
	if lb.ScaleX <= 0 {
		return 0
	}
	return (x - float64(lb.PadX)) / lb.ScaleX
}

// UnmapY 将网络输入 Y 坐标逆映射回原图像素坐标。
func (lb Letterbox) UnmapY(y float64) float64 {
	if lb.ScaleY <= 0 {
		return 0
	}
	return (y - float64(lb.PadY)) / lb.ScaleY
}

// ClampCoord 将单个坐标值夹到 [0, limit]，非有限值归零。
func ClampCoord(v, limit float64) float64 {
	if !isFinite(v) || v < 0 {
		return 0
	}
	if limit > 0 && v > limit {
		return limit
	}
	return v
}

// bilinearSpan 计算像素中心对齐的双线性采样下标与权重（可被编译器内联，零分配）。
func bilinearSpan(pos int, ratio float64, maxIdx int) (i0, i1 int, w0, w1 float32) {
	s := (float64(pos)+0.5)*ratio - 0.5
	if s <= 0 {
		return 0, 0, 1, 0
	}
	if s >= float64(maxIdx) {
		return maxIdx, maxIdx, 1, 0
	}
	i0 = int(s)
	i1 = i0 + 1
	if i1 > maxIdx {
		i1 = maxIdx
	}
	w1 = float32(s - float64(i0))
	return i0, i1, 1 - w1, w1
}

// FillLetterboxBGR 单趟融合“等比双线性缩放 + 可选 BGR→RGB + 归一化 + 填充 + HWC→NCHW”，
// 直接原地写入预分配的 ORT 输入切片 dst，热路径零堆分配。
//   - swapRB=true 输出 RGB（SCRFD / YOLO26-pose）；swapRB=false 保持 BGR（YuNet）
//   - 每个像素按 (val - mean) * invScale 归一化，填充区写入 padVal
func FillLetterboxBGR(frame RawFrame, dst []float32, dstW, dstH int, centered, swapRB bool, mean, invScale, padVal float32) (Letterbox, bool) {
	if frame.W <= 0 || frame.H <= 0 || dstW <= 0 || dstH <= 0 || (frame.Ch != 3 && frame.Ch != 4) {
		return Letterbox{}, false
	}
	stride := frame.Stride
	if stride <= 0 {
		stride = frame.W * frame.Ch
	}
	if stride < frame.W*frame.Ch || len(frame.Pix) < frame.H*stride {
		return Letterbox{}, false
	}
	planeSize := dstW * dstH
	if len(dst) < 3*planeSize {
		return Letterbox{}, false
	}
	lb, ok := ComputeLetterbox(frame.W, frame.H, dstW, dstH, centered)
	if !ok {
		return Letterbox{}, false
	}
	if lb.NewW < dstW || lb.NewH < dstH {
		for i := 0; i < 3*planeSize; i++ {
			dst[i] = padVal
		}
	}

	c0, c1, c2 := 0, 1, 2
	if swapRB {
		c0, c2 = 2, 0
	}
	pix := frame.Pix
	ch := frame.Ch
	maxX, maxY := frame.W-1, frame.H-1
	xRatio := float64(frame.W) / float64(lb.NewW)
	yRatio := float64(frame.H) / float64(lb.NewH)
	off1, off2 := planeSize, 2*planeSize

	for y := 0; y < lb.NewH; y++ {
		y0, y1, wy0, wy := bilinearSpan(y, yRatio, maxY)
		row0, row1 := y0*stride, y1*stride
		dstRow := (lb.PadY+y)*dstW + lb.PadX

		for x := 0; x < lb.NewW; x++ {
			x0, x1, wx0, wx := bilinearSpan(x, xRatio, maxX)
			w00, w01, w10, w11 := wy0*wx0, wy0*wx, wy*wx0, wy*wx

			i00, i01 := row0+x0*ch, row0+x1*ch
			i10, i11 := row1+x0*ch, row1+x1*ch

			v0 := w00*float32(pix[i00+c0]) + w01*float32(pix[i01+c0]) + w10*float32(pix[i10+c0]) + w11*float32(pix[i11+c0])
			v1 := w00*float32(pix[i00+c1]) + w01*float32(pix[i01+c1]) + w10*float32(pix[i10+c1]) + w11*float32(pix[i11+c1])
			v2 := w00*float32(pix[i00+c2]) + w01*float32(pix[i01+c2]) + w10*float32(pix[i10+c2]) + w11*float32(pix[i11+c2])

			idx := dstRow + x
			dst[idx] = (v0 - mean) * invScale
			dst[off1+idx] = (v1 - mean) * invScale
			dst[off2+idx] = (v2 - mean) * invScale
		}
	}
	return lb, true
}

// FillLetterboxImage 将标准库 image.Image 按相同规则双线性缩放并归一化写入 NCHW 张量。
func FillLetterboxImage(img image.Image, dst []float32, dstW, dstH int, centered, swapRB bool, mean, invScale, padVal float32) (Letterbox, bool) {
	if img == nil || dstW <= 0 || dstH <= 0 {
		return Letterbox{}, false
	}
	b := img.Bounds()
	srcW, srcH := b.Dx(), b.Dy()
	planeSize := dstW * dstH
	if srcW <= 0 || srcH <= 0 || len(dst) < 3*planeSize {
		return Letterbox{}, false
	}
	lb, ok := ComputeLetterbox(srcW, srcH, dstW, dstH, centered)
	if !ok {
		return Letterbox{}, false
	}
	if lb.NewW < dstW || lb.NewH < dstH {
		for i := 0; i < 3*planeSize; i++ {
			dst[i] = padVal
		}
	}

	maxX, maxY := srcW-1, srcH-1
	xRatio := float64(srcW) / float64(lb.NewW)
	yRatio := float64(srcH) / float64(lb.NewH)
	off1, off2 := planeSize, 2*planeSize

	sampleRGB := func(px, py int) (float32, float32, float32) {
		r, g, bl, _ := img.At(b.Min.X+px, b.Min.Y+py).RGBA()
		return float32(r >> 8), float32(g >> 8), float32(bl >> 8)
	}

	for y := 0; y < lb.NewH; y++ {
		y0, y1, wy0, wy := bilinearSpan(y, yRatio, maxY)
		dstRow := (lb.PadY+y)*dstW + lb.PadX

		for x := 0; x < lb.NewW; x++ {
			x0, x1, wx0, wx := bilinearSpan(x, xRatio, maxX)
			w00, w01, w10, w11 := wy0*wx0, wy0*wx, wy*wx0, wy*wx

			r00, g00, b00 := sampleRGB(x0, y0)
			r01, g01, b01 := sampleRGB(x1, y0)
			r10, g10, b10 := sampleRGB(x0, y1)
			r11, g11, b11 := sampleRGB(x1, y1)

			rr := w00*r00 + w01*r01 + w10*r10 + w11*r11
			gg := w00*g00 + w01*g01 + w10*g10 + w11*g11
			bb := w00*b00 + w01*b01 + w10*b10 + w11*b11

			idx := dstRow + x
			if !swapRB {
				rr, bb = bb, rr
			}
			dst[idx] = (rr - mean) * invScale
			dst[off1+idx] = (gg - mean) * invScale
			dst[off2+idx] = (bb - mean) * invScale
		}
	}
	return lb, true
}
