// Package ultraface 实现 Ultra-Light-Fast-Generic-Face-Detector-1MB 人脸检测插件
// （兼容 version-RFB-320.onnx、version-slim-320.onnx、version-RFB-640.onnx）。
//
// 引入方式（blank import 自动向 vision/detect 注册）：
//
//	import _ "github.com/zombie-k/tinygo/vision/detect/ultraface"
//
// 算法主线（纯 Go，零 CGo / OpenCV / ORT 依赖）：
//  1. 直接拉伸双线性 Resize（无 Letterbox 灰边）：缩放到 [1, 3, H, W]（320x240 或 640x480），
//     通道按 NCHW、RGB，标准化公式为 (v - 127.0) / 128.0；
//  2. 双张量解码：官方 ONNX 计算图已内嵌 SSD PriorBox 解码与 Softmax，
//     直接输出 scores [1, N, 2]（索引 1 为人脸概率）和 boxes [1, N, 4]（归一化 x1,y1,x2,y2）；
//  3. 坐标还原：归一化坐标直接乘以原图 frameW / frameH 即为精确逆变换，随后 ClipBox；
//  4. 后处理：候选数上限截断（防 O(N^2) 抖动）+ 硬 NMS（默认 IoU=0.30）+ 可选 TopK。
package ultraface

import (
	"fmt"
	"image"
	"math"
	"sort"

	"github.com/zombie-k/tinygo/vision/detect"
)

// Kind 是 UltraFace 插件在 detect 注册表中的规范标识。
const Kind detect.Kind = "ultraface"

const (
	// PixelMean 是 UltraFace 训练与推理统一的像素均值（RGB 三通道均为 127.0）。
	PixelMean float32 = 127.0
	// PixelStd 是 UltraFace 训练与推理统一的像素标准差（128.0）。
	PixelStd float32 = 128.0
	// PixelInvStd 是 1 / 128.0，内层循环用乘法替代除法降低 CPU 开销。
	PixelInvStd float32 = 1.0 / 128.0

	// DefaultDecodeMinScore 是解码预筛下限（略低于控制律人脸阈值 0.65，方便调试画面渲染灰框）。
	DefaultDecodeMinScore = 0.45
	// DefaultNMSIoU 是 UltraFace 官方推荐的硬 NMS IoU 阈值。
	DefaultNMSIoU = 0.30
	// DefaultCandidateSize 在 NMS 前仅保留得分最高的前 N 个候选框，限制噪点帧上的最坏耗时。
	DefaultCandidateSize = 200
)

func init() {
	// 纯 Go 阶段即向 detect 注册布局匹配器与命令行别名，满足开闭原则。
	detect.RegisterMatcher(detect.MatcherSpec{
		Kind:    Kind,
		Aliases: []string{"ultra", "face"},
		Match: func(inputs, outputs []detect.TensorIO) error {
			_, err := ParseLayout(inputs, outputs)
			return err
		},
	})
}

// Layout 描述校验通过的 UltraFace 输入/输出张量结构。
type Layout struct {
	InputW      int // 输入宽（如 320 / 640），对应 NCHW 的 shape[3]
	InputH      int // 输入高（如 240 / 480），对应 NCHW 的 shape[2]
	NumAnchors  int // 先验框总数（320x240 为 4420，640x480 为 17640）
	ScoresIndex int // outputs 中 scores [1, N, 2] 的下标（动态识别，不硬编码）
	BoxesIndex  int // outputs 中 boxes  [1, N, 4] 的下标（动态识别，不硬编码）
}

// ParseLayout 校验 ONNX 输入/输出张量是否符合 UltraFace 双输出导出规范。
func ParseLayout(inputs, outputs []detect.TensorIO) (Layout, error) {
	if len(inputs) != 1 || len(outputs) != 2 {
		return Layout{}, fmt.Errorf("got %d inputs and %d outputs, want 1 and 2", len(inputs), len(outputs))
	}
	inShape := inputs[0].Shape
	if len(inShape) != 4 || inShape[0] != 1 || inShape[1] != 3 || inShape[2] <= 0 || inShape[3] <= 0 {
		return Layout{}, fmt.Errorf("input shape %v, want static [1,3,H,W]", inShape)
	}

	scoresIdx, boxesIdx := -1, -1
	var scoresAnc, boxesAnc int64
	for i, o := range outputs {
		if len(o.Shape) != 3 || o.Shape[0] != 1 || o.Shape[1] <= 0 {
			return Layout{}, fmt.Errorf("output[%d] (%s) shape %v, want [1,N,2] or [1,N,4]", i, o.Name, o.Shape)
		}
		switch o.Shape[2] {
		case 2:
			if scoresIdx >= 0 {
				return Layout{}, fmt.Errorf("duplicate scores output shape %v", o.Shape)
			}
			scoresIdx = i
			scoresAnc = o.Shape[1]
		case 4:
			if boxesIdx >= 0 {
				return Layout{}, fmt.Errorf("duplicate boxes output shape %v", o.Shape)
			}
			boxesIdx = i
			boxesAnc = o.Shape[1]
		default:
			return Layout{}, fmt.Errorf("output[%d] (%s) shape %v has unexpected last dim %d (want 2 or 4)", i, o.Name, o.Shape, o.Shape[2])
		}
	}
	if scoresIdx < 0 || boxesIdx < 0 {
		return Layout{}, fmt.Errorf("missing scores [1,N,2] or boxes [1,N,4] output")
	}
	if scoresAnc != boxesAnc {
		return Layout{}, fmt.Errorf("scores anchors %d != boxes anchors %d", scoresAnc, boxesAnc)
	}

	return Layout{
		InputW:      int(inShape[3]),
		InputH:      int(inShape[2]),
		NumAnchors:  int(scoresAnc),
		ScoresIndex: scoresIdx,
		BoxesIndex:  boxesIdx,
	}, nil
}

// FillInput 将标准库 image.Image 双线性缩放到 dstW×dstH，
// 并按 NCHW、RGB、(v - 127.0) / 128.0 写入 dst（长度至少 3*dstW*dstH）。
func FillInput(img image.Image, dst []float32, dstW, dstH int) bool {
	if img == nil || dstW <= 0 || dstH <= 0 {
		return false
	}
	n := dstW * dstH
	if len(dst) < 3*n {
		return false
	}
	b := img.Bounds()
	srcW := b.Dx()
	srcH := b.Dy()
	if srcW <= 0 || srcH <= 0 {
		return false
	}

	// 像素中心对齐映射（与 OpenCV INTER_LINEAR 一致），避免半像素偏移。
	scaleX := float64(srcW) / float64(dstW)
	scaleY := float64(srcH) / float64(dstH)
	maxX := srcW - 1
	maxY := srcH - 1
	const u16ToU8 = float32(1.0 / 257.0)

	for y := 0; y < dstH; y++ {
		sy := (float64(y)+0.5)*scaleY - 0.5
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
		rowBase := y * dstW

		for x := 0; x < dstW; x++ {
			sx := (float64(x)+0.5)*scaleX - 0.5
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

			r00, g00, b00, _ := img.At(b.Min.X+x0, b.Min.Y+y0).RGBA()
			r01, g01, b01, _ := img.At(b.Min.X+x1, b.Min.Y+y0).RGBA()
			r10, g10, b10, _ := img.At(b.Min.X+x0, b.Min.Y+y1).RGBA()
			r11, g11, b11, _ := img.At(b.Min.X+x1, b.Min.Y+y1).RGBA()

			r := (w00*float32(r00) + w01*float32(r01) + w10*float32(r10) + w11*float32(r11)) * u16ToU8
			g := (w00*float32(g00) + w01*float32(g01) + w10*float32(g10) + w11*float32(g11)) * u16ToU8
			bv := (w00*float32(b00) + w01*float32(b01) + w10*float32(b10) + w11*float32(b11)) * u16ToU8

			base := rowBase + x
			dst[base] = (r - PixelMean) * PixelInvStd
			dst[n+base] = (g - PixelMean) * PixelInvStd
			dst[2*n+base] = (bv - PixelMean) * PixelInvStd
		}
	}
	return true
}

// FillInputBGR 将连续内存 BGR/BGRA 帧（detect.RawFrame）通过双线性插值直接拉伸写入
// NCHW 的 dst（RGB，(v - 127.0) / 128.0），单趟融合缩放/换通道/标准化，全程零堆分配。
func FillInputBGR(frame detect.RawFrame, dst []float32, dstW, dstH int) bool {
	if dstW <= 0 || dstH <= 0 {
		return false
	}
	n := dstW * dstH
	if len(dst) < 3*n {
		return false
	}
	if frame.W <= 0 || frame.H <= 0 || frame.Ch < 3 || frame.Stride < frame.W*frame.Ch || len(frame.Pix) < frame.H*frame.Stride {
		return false
	}

	scaleX := float64(frame.W) / float64(dstW)
	scaleY := float64(frame.H) / float64(dstH)
	maxX := frame.W - 1
	maxY := frame.H - 1
	pix := frame.Pix
	ch := frame.Ch
	stride := frame.Stride

	for y := 0; y < dstH; y++ {
		sy := (float64(y)+0.5)*scaleY - 0.5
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
		rowBase := y * dstW

		for x := 0; x < dstW; x++ {
			sx := (float64(x)+0.5)*scaleX - 0.5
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

			// OpenCV 布局为 B(0), G(1), R(2)；UltraFace 输入为 NCHW 的 R(0), G(1), B(2)。
			r := w00*float32(pix[i00+2]) + w01*float32(pix[i01+2]) + w10*float32(pix[i10+2]) + w11*float32(pix[i11+2])
			g := w00*float32(pix[i00+1]) + w01*float32(pix[i01+1]) + w10*float32(pix[i10+1]) + w11*float32(pix[i11+1])
			b := w00*float32(pix[i00+0]) + w01*float32(pix[i01+0]) + w10*float32(pix[i10+0]) + w11*float32(pix[i11+0])

			base := rowBase + x
			dst[base] = (r - PixelMean) * PixelInvStd
			dst[n+base] = (g - PixelMean) * PixelInvStd
			dst[2*n+base] = (b - PixelMean) * PixelInvStd
		}
	}
	return true
}

// Decode 解析 UltraFace 双张量输出，返回已反归一化并裁切在原图画幅内的候选人脸框。
//   - scoresData: [1, numAnchors, 2]（2*i 为背景，2*i+1 为人脸置信度）
//   - boxesData : [1, numAnchors, 4]（归一化 [x1, y1, x2, y2]）
func Decode(scoresData, boxesData []float32, numAnchors int, frameW, frameH, minScore float64) []detect.Box {
	if numAnchors <= 0 || frameW <= 0 || frameH <= 0 {
		return nil
	}
	if len(scoresData) < numAnchors*2 || len(boxesData) < numAnchors*4 {
		return nil
	}

	var boxes []detect.Box
	for i := 0; i < numAnchors; i++ {
		score := float64(scoresData[i*2+1])
		if math.IsNaN(score) || math.IsInf(score, 0) || score < minScore {
			continue
		}

		base := i * 4
		x1 := float64(boxesData[base+0])
		y1 := float64(boxesData[base+1])
		x2 := float64(boxesData[base+2])
		y2 := float64(boxesData[base+3])
		if math.IsNaN(x1) || math.IsNaN(y1) || math.IsNaN(x2) || math.IsNaN(y2) ||
			math.IsInf(x1, 0) || math.IsInf(y1, 0) || math.IsInf(x2, 0) || math.IsInf(y2, 0) {
			continue
		}
		if x2 <= x1 || y2 <= y1 {
			continue
		}

		b := detect.ClipBox(detect.Box{
			X:     x1 * frameW,
			Y:     y1 * frameH,
			W:     (x2 - x1) * frameW,
			H:     (y2 - y1) * frameH,
			Score: score,
		}, frameW, frameH)
		if b.W <= 0 || b.H <= 0 {
			continue
		}
		boxes = append(boxes, b)
	}
	return boxes
}

// NMS 对候选人脸框执行“候选上限截断 + 硬 NMS + 可选 TopK 保留”。
// topK <= 0 表示不截断保留数量（修复旧版 goface 在 TopK==0 时只保留 1 个框的 Bug）。
func NMS(boxes []detect.Box, iouThresh float64, candidateSize, topK int) []detect.Box {
	if len(boxes) == 0 {
		return nil
	}
	work := make([]detect.Box, len(boxes))
	copy(work, boxes)
	sort.Slice(work, func(i, j int) bool {
		return work[i].Score > work[j].Score
	})
	if candidateSize > 0 && len(work) > candidateSize {
		work = work[:candidateSize]
	}
	kept := detect.NMS(work, iouThresh)
	if topK > 0 && len(kept) > topK {
		kept = kept[:topK]
	}
	return kept
}
