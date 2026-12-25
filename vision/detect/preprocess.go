package detect

import (
	"image"
	"math"
)

// ResizeMode 指定预处理几何缩放模式。
type ResizeMode uint8

const (
	// ResizeLetterboxTopLeft 等比缩放并左上角对齐填充（YuNet / SCRFD）。
	ResizeLetterboxTopLeft ResizeMode = iota
	// ResizeLetterboxCentered 等比缩放并居中填充（YOLOv8 / YOLO11 / YOLO26-pose）。
	ResizeLetterboxCentered
	// ResizeStretch 直接双线性拉伸至目标宽高，无填充边（UltraFace）。
	ResizeStretch
)

// PreprocessSpec 描述单趟融合双线性缩放 + 通道重排 + 归一化的全部参数。
type PreprocessSpec struct {
	Mode     ResizeMode
	SwapRB   bool    // true: 输入 BGR 转 RGB 输出；false: 保持 BGR 输出
	Mean     float32 // 归一化均值（按 (val - Mean) * InvScale）
	InvScale float32 // 归一化缩放倒数（如 1/255 或 1/128）
	PadVal   float32 // Letterbox 填充区写入值
}

// Letterbox 描述原图到网络输入张量的缩放与填充几何参数（Stretch 时 PadX=PadY=0, NewW=DstW, NewH=DstH）。
type Letterbox struct {
	DstW, DstH int
	NewW, NewH int
	PadX, PadY int
	ScaleX     float64
	ScaleY     float64
}

// ComputeLetterbox 计算等比缩放与填充参数；centered=true 为居中填充，false 为左上角对齐填充。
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

// ComputeStretch 计算直接拉伸的几何映射参数，复用与 Letterbox 一致的 UnmapX/UnmapY 接口。
func ComputeStretch(srcW, srcH, dstW, dstH int) (Letterbox, bool) {
	if srcW <= 0 || srcH <= 0 || dstW <= 0 || dstH <= 0 {
		return Letterbox{}, false
	}
	return Letterbox{
		DstW:   dstW,
		DstH:   dstH,
		NewW:   dstW,
		NewH:   dstH,
		ScaleX: float64(dstW) / float64(srcW),
		ScaleY: float64(dstH) / float64(srcH),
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

// ClampCoord 将单个坐标值夹紧至 [0, limit]，非有限值归零。
func ClampCoord(v, limit float64) float64 {
	if !isFinite(v) || v < 0 {
		return 0
	}
	if limit > 0 && v > limit {
		return limit
	}
	return v
}

// bilinearSpan 计算像素中心对齐的双线性采样下标与权重（与 OpenCV INTER_LINEAR 一致，零分配）。
func bilinearSpan(pos int, ratio float64, maxIdx int) (i0, i1 int, w0, w1 float32) {
	s := (float64(pos)+0.5)*ratio - 0.5
	if s <= 0 {
		return 0, 0, 1, 0
	}
	if s >= float64(maxIdx) {
		return maxIdx, maxIdx, 1, 0
	}
	i0 = int(s)
	i1 = min(i0+1, maxIdx)
	w1 = float32(s - float64(i0))
	return i0, i1, 1 - w1, w1
}

func computeGeometry(mode ResizeMode, srcW, srcH, dstW, dstH int) (Letterbox, bool) {
	switch mode {
	case ResizeStretch:
		return ComputeStretch(srcW, srcH, dstW, dstH)
	case ResizeLetterboxCentered:
		return ComputeLetterbox(srcW, srcH, dstW, dstH, true)
	default:
		return ComputeLetterbox(srcW, srcH, dstW, dstH, false)
	}
}

// FillTensorBGR 单趟融合“双线性缩放（Letterbox 或 Stretch）+ 可选 BGR->RGB + 归一化 + HWC->NCHW”，
// 直接写入预分配的 ORT 输入缓冲 dst，热路径零堆分配。
func FillTensorBGR(frame RawFrame, dst []float32, dstW, dstH int, spec PreprocessSpec) (Letterbox, bool) {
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
	lb, ok := computeGeometry(spec.Mode, frame.W, frame.H, dstW, dstH)
	if !ok {
		return Letterbox{}, false
	}
	if lb.NewW < dstW || lb.NewH < dstH {
		for i := 0; i < 3*planeSize; i++ {
			dst[i] = spec.PadVal
		}
	}

	c0, c1, c2 := 0, 1, 2
	if spec.SwapRB {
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
			dst[idx] = (v0 - spec.Mean) * spec.InvScale
			dst[off1+idx] = (v1 - spec.Mean) * spec.InvScale
			dst[off2+idx] = (v2 - spec.Mean) * spec.InvScale
		}
	}
	return lb, true
}

// FillTensorImage 将标准库 image.Image 按与 FillTensorBGR 严格一致的双线性插值写入 NCHW 张量，
// 彻底根治静态测试与实景视频间的近邻/双线性预处理漂移。
func FillTensorImage(img image.Image, dst []float32, dstW, dstH int, spec PreprocessSpec) (Letterbox, bool) {
	if img == nil || dstW <= 0 || dstH <= 0 {
		return Letterbox{}, false
	}
	b := img.Bounds()
	srcW, srcH := b.Dx(), b.Dy()
	planeSize := dstW * dstH
	if srcW <= 0 || srcH <= 0 || len(dst) < 3*planeSize {
		return Letterbox{}, false
	}
	lb, ok := computeGeometry(spec.Mode, srcW, srcH, dstW, dstH)
	if !ok {
		return Letterbox{}, false
	}
	if lb.NewW < dstW || lb.NewH < dstH {
		for i := 0; i < 3*planeSize; i++ {
			dst[i] = spec.PadVal
		}
	}

	maxX, maxY := srcW-1, srcH-1
	xRatio := float64(srcW) / float64(lb.NewW)
	yRatio := float64(srcH) / float64(lb.NewH)
	off1, off2 := planeSize, 2*planeSize
	const u16ToU8 = float32(1.0 / 257.0)

	sampleRGB := func(px, py int) (float32, float32, float32) {
		r, g, bl, _ := img.At(b.Min.X+px, b.Min.Y+py).RGBA()
		return float32(r) * u16ToU8, float32(g) * u16ToU8, float32(bl) * u16ToU8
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

			if !spec.SwapRB {
				rr, bb = bb, rr
			}
			idx := dstRow + x
			dst[idx] = (rr - spec.Mean) * spec.InvScale
			dst[off1+idx] = (gg - spec.Mean) * spec.InvScale
			dst[off2+idx] = (bb - spec.Mean) * spec.InvScale
		}
	}
	return lb, true
}

// FillLetterboxBGR 是 Letterbox 模式的便捷封装。
func FillLetterboxBGR(frame RawFrame, dst []float32, dstW, dstH int, centered, swapRB bool, mean, invScale, padVal float32) (Letterbox, bool) {
	mode := ResizeLetterboxTopLeft
	if centered {
		mode = ResizeLetterboxCentered
	}
	return FillTensorBGR(frame, dst, dstW, dstH, PreprocessSpec{
		Mode: mode, SwapRB: swapRB, Mean: mean, InvScale: invScale, PadVal: padVal,
	})
}

// FillLetterboxImage 是 image.Image 的 Letterbox 模式便捷封装。
func FillLetterboxImage(img image.Image, dst []float32, dstW, dstH int, centered, swapRB bool, mean, invScale, padVal float32) (Letterbox, bool) {
	mode := ResizeLetterboxTopLeft
	if centered {
		mode = ResizeLetterboxCentered
	}
	return FillTensorImage(img, dst, dstW, dstH, PreprocessSpec{
		Mode: mode, SwapRB: swapRB, Mean: mean, InvScale: invScale, PadVal: padVal,
	})
}

// FillStretchBGR 是直接双线性拉伸模式的便捷封装（UltraFace）。
func FillStretchBGR(frame RawFrame, dst []float32, dstW, dstH int, swapRB bool, mean, invScale float32) bool {
	_, ok := FillTensorBGR(frame, dst, dstW, dstH, PreprocessSpec{
		Mode: ResizeStretch, SwapRB: swapRB, Mean: mean, InvScale: invScale,
	})
	return ok
}

// FillStretchImage 是 image.Image 直接双线性拉伸模式的便捷封装（UltraFace）。
func FillStretchImage(img image.Image, dst []float32, dstW, dstH int, swapRB bool, mean, invScale float32) bool {
	_, ok := FillTensorImage(img, dst, dstW, dstH, PreprocessSpec{
		Mode: ResizeStretch, SwapRB: swapRB, Mean: mean, InvScale: invScale,
	})
	return ok
}
