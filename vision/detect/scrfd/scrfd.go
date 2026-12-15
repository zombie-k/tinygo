// Package scrfd 实现 InsightFace SCRFD（如 buffalo_sc/det_500m.onnx）人脸 + 5 关键点检测插件。
//
// 纯 Go 文件零 OpenCV / 零 ORT 依赖，通过 init() 向 vision/detect 注册布局匹配器。
// 关键特征：
//   - 输入：[1, 3, H, W]（动态时默认绑定 320×320），左上角对齐零填充 Letterbox，RGB，(v-127.5)/128
//   - 输出：9 个张量（stride 8/16/32 × score[1]/bbox[4]/kps[10]，同时兼容 2D [N,C] 与 3D [1,N,C]）
//   - 每格 2 个同中心锚点，输出人脸框 + 5 关键点（右眼/左眼/鼻尖/右嘴角/左嘴角）
package scrfd

import (
	"fmt"
	"image"
	"math"
	"sort"
	"strings"

	"github.com/zombie-k/tinygo/vision/detect"
)

// Kind 是 SCRFD 插件在 detect 注册表中的规范名称。
const Kind detect.Kind = "scrfd"

const (
	DefaultInputSize      = 320 // 动态输入默认 320×320（树莓派 4B 高帧率首选）
	DefaultNumAnchors     = 2
	DefaultDecodeMinScore = 0.50
	DefaultNMSIoU         = 0.40

	PixelMean   float32 = 127.5
	PixelInvStd float32 = 1.0 / 128.0
	PadValue    float32 = -127.5 / 128.0 // 对应 uint8 黑色补边 0 经 (0 - 127.5) / 128 归一化后的值
)

// Strides 是 SCRFD-500M 三个特征层步长。
var Strides = [3]int{8, 16, 32}

func init() {
	detect.RegisterMatcher(detect.MatcherSpec{
		Kind:    Kind,
		Aliases: []string{"scrfd500m", "scrfd-500m", "buffalo_sc"},
		Match: func(inputs, outputs []detect.TensorIO) error {
			_, err := ParseLayout(inputs, outputs)
			return err
		},
	})
}

// OutputBinding 记录单个输出张量在 ONNX 输出表中的索引与原始秩（2D 或 3D）。
type OutputBinding struct {
	Index int
	Name  string
	Rank  int // 2 ([N, C]) 或 3 ([1, N, C])
}

// Layout 描述校验通过的 SCRFD 输入规格、锚点数及按 stride 8/16/32 排列的 9 个输出绑定。
type Layout struct {
	InputName  string
	InputW     int
	InputH     int
	NumAnchors int
	Scores     [3]OutputBinding
	BBoxes     [3]OutputBinding
	Kps        [3]OutputBinding
}

// ParseLayout 校验 ONNX 输入/输出张量是否符合 SCRFD 9-output（3 stride × score/bbox/kps）签名。
func ParseLayout(inputs, outputs []detect.TensorIO) (Layout, error) {
	if len(inputs) != 1 {
		return Layout{}, fmt.Errorf("expected 1 input, got %d", len(inputs))
	}
	inShape := inputs[0].Shape
	if len(inShape) != 4 {
		return Layout{}, fmt.Errorf("expected 4D input [1,3,H,W], got %v", inShape)
	}
	if inShape[0] > 0 && inShape[0] != 1 {
		return Layout{}, fmt.Errorf("expected batch=1, got %d", inShape[0])
	}
	if inShape[1] > 0 && inShape[1] != 3 {
		return Layout{}, fmt.Errorf("expected channels=3, got %d", inShape[1])
	}
	if len(outputs) != 9 {
		return Layout{}, fmt.Errorf("expected 9 outputs (score/bbox/kps x 3 strides), got %d", len(outputs))
	}

	inH, inW := DefaultInputSize, DefaultInputSize
	if inShape[2] > 0 {
		if inShape[2]%32 != 0 {
			return Layout{}, fmt.Errorf("input H must be multiple of 32, got %d", inShape[2])
		}
		inH = int(inShape[2])
	}
	if inShape[3] > 0 {
		if inShape[3]%32 != 0 {
			return Layout{}, fmt.Errorf("input W must be multiple of 32, got %d", inShape[3])
		}
		inW = int(inShape[3])
	}
	staticIn := inShape[2] > 0 && inShape[3] > 0

	type cand struct {
		idx  int
		name string
		rank int
		n    int64
	}
	var scores, bboxes, kps []cand
	for i, out := range outputs {
		rank, n, c, ok := parseOutShape(out.Shape)
		if !ok {
			return Layout{}, fmt.Errorf("output %q unsupported shape %v", out.Name, out.Shape)
		}
		item := cand{idx: i, name: out.Name, rank: rank, n: n}
		switch c {
		case 1:
			scores = append(scores, item)
		case 4:
			bboxes = append(bboxes, item)
		case 10:
			kps = append(kps, item)
		default:
			return Layout{}, fmt.Errorf("output %q unexpected last dim %d (want 1/4/10)", out.Name, c)
		}
	}
	if len(scores) != 3 || len(bboxes) != 3 || len(kps) != 3 {
		return Layout{}, fmt.Errorf("expected 3 score + 3 bbox + 3 kps outputs, got %d/%d/%d",
			len(scores), len(bboxes), len(kps))
	}

	orderGroup := func(g []cand) ([3]OutputBinding, [3]int64) {
		// 1. 优先按静态行数降序排列（N_8 > N_16 > N_32）
		if g[0].n > 0 && g[1].n > 0 && g[2].n > 0 &&
			g[0].n != g[1].n && g[1].n != g[2].n && g[0].n != g[2].n {
			sort.Slice(g, func(i, j int) bool { return g[i].n > g[j].n })
		} else {
			// 2. 若带 _8/_16/_32 后缀则按后缀排序；否则保持 ONNX 原始输出顺序（InsightFace 默认 8→16→32）
			var byStride [3]*cand
			allTagged := true
			for i := range g {
				nm := strings.ToLower(g[i].name)
				switch {
				case strings.HasSuffix(nm, "_8"):
					byStride[0] = &g[i]
				case strings.HasSuffix(nm, "_16"):
					byStride[1] = &g[i]
				case strings.HasSuffix(nm, "_32"):
					byStride[2] = &g[i]
				default:
					allTagged = false
				}
			}
			if allTagged && byStride[0] != nil && byStride[1] != nil && byStride[2] != nil {
				g = []cand{*byStride[0], *byStride[1], *byStride[2]}
			}
		}
		var b [3]OutputBinding
		var ns [3]int64
		for i := 0; i < 3; i++ {
			b[i] = OutputBinding{Index: g[i].idx, Name: g[i].name, Rank: g[i].rank}
			ns[i] = g[i].n
		}
		return b, ns
	}

	lay := Layout{
		InputName:  inputs[0].Name,
		InputW:     inW,
		InputH:     inH,
		NumAnchors: DefaultNumAnchors,
	}
	if lay.InputName == "" {
		lay.InputName = "input.1"
	}
	var scoreN [3]int64
	lay.Scores, scoreN = orderGroup(scores)
	lay.BBoxes, _ = orderGroup(bboxes)
	lay.Kps, _ = orderGroup(kps)

	if staticIn && scoreN[0] > 0 {
		grid8 := int64((inH / 8) * (inW / 8))
		switch scoreN[0] {
		case grid8:
			lay.NumAnchors = 1
		case 2 * grid8:
			lay.NumAnchors = 2
		default:
			return Layout{}, fmt.Errorf("stride-8 anchor count %d does not match %dx%d grid (%d)",
				scoreN[0], inW, inH, grid8)
		}
	}
	return lay, nil
}

func parseOutShape(shape []int64) (rank int, n, c int64, ok bool) {
	switch len(shape) {
	case 2:
		return 2, shape[0], shape[1], true
	case 3:
		if shape[0] > 0 && shape[0] != 1 {
			return 0, 0, 0, false
		}
		return 3, shape[1], shape[2], true
	default:
		return 0, 0, 0, false
	}
}

// FillInputBGR 将 BGR/BGRA 帧做左上角对齐等比缩放、转 RGB 并按 (v-127.5)/128 写入 NCHW 张量。
func FillInputBGR(frame detect.RawFrame, dst []float32, inputW, inputH int) (detect.Letterbox, bool) {
	return detect.FillLetterboxBGR(frame, dst, inputW, inputH, false, true, PixelMean, PixelInvStd, PadValue)
}

// FillInput 将标准库 image.Image 按相同规则写入 RGB NCHW 张量。
func FillInput(img image.Image, dst []float32, inputW, inputH int) (detect.Letterbox, bool) {
	return detect.FillLetterboxImage(img, dst, inputW, inputH, false, true, PixelMean, PixelInvStd, PadValue)
}

// Decode 将 3 个特征层（stride 8/16/32）的 9 个扁平输出解码为原图像素坐标下的带 5 关键点人脸框。
func Decode(
	scores [3][]float32,
	bboxes [3][]float32,
	kps [3][]float32,
	numAnchors int,
	lb detect.Letterbox,
	frameW, frameH, minScore float64,
) []detect.Box {
	if frameW <= 0 || frameH <= 0 || lb.DstW <= 0 || lb.DstH <= 0 || lb.ScaleX <= 0 || lb.ScaleY <= 0 {
		return nil
	}
	if numAnchors <= 0 {
		numAnchors = DefaultNumAnchors
	}
	if minScore <= 0 {
		minScore = DefaultDecodeMinScore
	}

	var out []detect.Box
	for si, stride := range Strides {
		cols := lb.DstW / stride
		rows := lb.DstH / stride
		n := rows * cols * numAnchors
		if len(scores[si]) < n || len(bboxes[si]) < 4*n || len(kps[si]) < 10*n {
			continue
		}
		sf := float64(stride)
		sSlice, bSlice, kSlice := scores[si], bboxes[si], kps[si]

		for r := 0; r < rows; r++ {
			cy := float64(r) * sf
			rowBase := r * cols
			for c := 0; c < cols; c++ {
				cx := float64(c) * sf
				cellBase := (rowBase + c) * numAnchors
				for a := 0; a < numAnchors; a++ {
					idx := cellBase + a
					score := float64(sSlice[idx])
					if math.IsNaN(score) || math.IsInf(score, 0) || score < minScore {
						continue
					}
					bo := idx * 4
					x1 := lb.UnmapX(cx - float64(bSlice[bo+0])*sf)
					y1 := lb.UnmapY(cy - float64(bSlice[bo+1])*sf)
					x2 := lb.UnmapX(cx + float64(bSlice[bo+2])*sf)
					y2 := lb.UnmapY(cy + float64(bSlice[bo+3])*sf)

					ko := idx * 10
					landmarks := make([]detect.Keypoint, 5)
					for m := 0; m < 5; m++ {
						kx := lb.UnmapX(cx + float64(kSlice[ko+2*m+0])*sf)
						ky := lb.UnmapY(cy + float64(kSlice[ko+2*m+1])*sf)
						landmarks[m] = detect.Keypoint{
							X:    detect.ClampCoord(kx, frameW),
							Y:    detect.ClampCoord(ky, frameH),
							Conf: score,
						}
					}

					box := detect.ClipBox(detect.Box{
						X:         x1,
						Y:         y1,
						W:         x2 - x1,
						H:         y2 - y1,
						Score:     score,
						Keypoints: landmarks,
					}, frameW, frameH)
					if box.W > 0 && box.H > 0 {
						out = append(out, box)
					}
				}
			}
		}
	}
	return out
}
