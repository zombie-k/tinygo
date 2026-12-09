// Package yolo 实现 Ultralytics YOLOv8n / YOLO11n 行人检测插件。
//
// 引入方式（blank import 自动向 vision/detect 注册）：
//
//	import _ "github.com/zombie-k/tinygo/vision/detect/yolo"
//
// 算法主线（纯 Go，零 CGo / OpenCV / ORT 依赖）：
//  1. Letterbox 双线性缩放：保持原图长宽比放进 S×S（S 为 32 的倍数，如 256/320/640），
//     多出的边填充 114/255 灰边，排成 NCHW、RGB、0..1；
//  2. 输出解析：YOLOv8/YOLO11 单输出 [1, C, N] 或 [1, N, C]（N = (S/8)^2+(S/16)^2+(S/32)^2），
//     前 4 通道为模型空间 cx,cy,w,h，第 5 通道（下标 4）为 COCO class 0 (person) 置信度；
//  3. 后处理：贪心 NMS（默认 IoU=0.45） -> MapBox 去灰边并除缩放 -> ClipBox 裁切回原图。
package yolo

import (
	"fmt"
	"image"
	"math"

	"github.com/zombie-k/tinygo/vision/detect"
)

// Kind 是 YOLO 插件在 detect 注册表中的规范标识。
const Kind detect.Kind = "yolo"

const (
	// DefaultDecodeMinScore 是解码预筛下限（默认 0.25，低于控制律阈值便于调试渲染灰框）。
	DefaultDecodeMinScore = 0.25
	// DefaultNMSIoU 是 YOLO 行人框的默认 NMS IoU 阈值。
	DefaultNMSIoU = 0.45
)

func init() {
	// 纯 Go 阶段即向 detect 注册布局匹配器与命令行别名，使无 ORT 环境也能测试自动识别。
	detect.RegisterMatcher(detect.MatcherSpec{
		Kind:    Kind,
		Aliases: []string{"yolov8", "yolov8n", "yolo11", "yolo11n"},
		Match: func(inputs, outputs []detect.TensorIO) error {
			_, err := ParseLayout(inputs, outputs)
			return err
		},
	})
}

// Layout 描述校验通过的 YOLO 模型输入/输出静态维度信息。
type Layout struct {
	InputSize    int  // 正方形输入边长 S（如 256 / 320 / 640）
	Channels     int  // 通道数 C（如 COCO 80 类对应 4+80=84）
	Anchors      int  // 三尺度检测头总锚点数 (S/8)^2 + (S/16)^2 + (S/32)^2
	ChannelMajor bool // true: [1, C, N]；false: [1, N, C]
}

// ParseLayout 校验 ONNX 输入/输出张量是否符合 YOLOv8 / YOLO11 导出规范。
func ParseLayout(inputs, outputs []detect.TensorIO) (Layout, error) {
	if len(inputs) != 1 || len(outputs) != 1 {
		return Layout{}, fmt.Errorf("got %d inputs and %d outputs, want 1 and 1", len(inputs), len(outputs))
	}
	inShape := inputs[0].Shape
	if len(inShape) != 4 || inShape[0] != 1 || inShape[1] != 3 ||
		inShape[2] <= 0 || inShape[2] != inShape[3] || inShape[2]%32 != 0 {
		return Layout{}, fmt.Errorf("input shape %v, want static [1,3,S,S] with S%%32==0", inShape)
	}
	imgSize := int(inShape[2])

	outShape := outputs[0].Shape
	if len(outShape) != 3 || outShape[0] != 1 {
		return Layout{}, fmt.Errorf("output shape %v, want [1,C,N] or [1,N,C]", outShape)
	}
	s8, s16, s32 := imgSize/8, imgSize/16, imgSize/32
	wantAnc := int64(s8*s8 + s16*s16 + s32*s32)

	switch {
	case outShape[2] == wantAnc && outShape[1] >= 5:
		return Layout{
			InputSize: imgSize, Channels: int(outShape[1]), Anchors: int(wantAnc), ChannelMajor: true,
		}, nil
	case outShape[1] == wantAnc && outShape[2] >= 5:
		return Layout{
			InputSize: imgSize, Channels: int(outShape[2]), Anchors: int(wantAnc), ChannelMajor: false,
		}, nil
	default:
		return Layout{}, fmt.Errorf("output shape %v incompatible with imgsz %d (want %d anchors and >=5 channels)", outShape, imgSize, wantAnc)
	}
}

// LetterboxParams 计算将 srcW×srcH 等比放进 dst×dst 的缩放系数与左右/上下灰边偏移。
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

// FillInput 将标准库 image.Image 按 letterbox 写入 NCHW 的 dst（RGB，0..1，灰边 114/255）。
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

// FillInputBGR 将连续内存 BGR/BGRA 帧按双线性插值 letterbox 写入 NCHW 的 dst（RGB，0..1），
// 灰边填充 114/255，全程零堆分配，直接面向实时视频主路径。
func FillInputBGR(frame detect.RawFrame, dst []float32, dstSize int) (scale, padX, padY float64) {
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

// Decode 读取通道优先的 YOLOv8/YOLO11 输出（前 4 通道 cx,cy,w,h，通道 4 为 COCO person），
// 返回模型输入坐标系下满足 minScore 且几何有效的候选框。
func Decode(data []float32, anchors int, minScore float64) []detect.Box {
	if anchors <= 0 || len(data) < 5*anchors {
		return nil
	}
	var boxes []detect.Box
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
		boxes = append(boxes, detect.Box{
			X: cx - w/2, Y: cy - h/2, W: w, H: h, Score: score,
		})
	}
	return boxes
}

// ToChannelsFirst 将锚点优先输出 [anchor, channel] 转置为通道优先 [channel, anchor]。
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

// MapBox 将模型输入坐标系下的框映回原始采集图像坐标系：先减灰边偏移，再除缩放因子。
func MapBox(b detect.Box, scale, padX, padY float64) detect.Box {
	if !(scale > 0) || math.IsInf(scale, 0) {
		return detect.Box{}
	}
	b.X = (b.X - padX) / scale
	b.Y = (b.Y - padY) / scale
	b.W = b.W / scale
	b.H = b.H / scale
	return b
}
