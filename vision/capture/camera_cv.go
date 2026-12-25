//go:build ort

package capture

import (
	"context"
	"fmt"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/vision/detect"
	"gocv.io/x/gocv"
)

// RotateMat 按顺时针 deg（0/90/180/270）旋转 Mat 到预分配 dst；deg=0 零拷贝返回 src。
func RotateMat(src gocv.Mat, dst *gocv.Mat, deg int) (gocv.Mat, error) {
	norm, err := NormalizeRotateDeg(deg)
	if err != nil {
		return src, err
	}
	switch norm {
	case 0:
		return src, nil
	case 90:
		gocv.Rotate(src, dst, gocv.Rotate90Clockwise)
		return *dst, nil
	case 180:
		gocv.Rotate(src, dst, gocv.Rotate180Clockwise)
		return *dst, nil
	case 270:
		gocv.Rotate(src, dst, gocv.Rotate90CounterClockwise)
		return *dst, nil
	}
	return src, nil
}

// CopyMatIntoFrame 将 OpenCV Mat 的原始 BGR/BGRA 字节拷入复用的 detect.RawFrame。
func CopyMatIntoFrame(m gocv.Mat, dst *detect.RawFrame) bool {
	w, h, ch := m.Cols(), m.Rows(), m.Channels()
	mt := m.Type()
	if w <= 0 || h <= 0 || (mt != gocv.MatTypeCV8UC3 && mt != gocv.MatTypeCV8UC4) {
		return false
	}
	src := m
	if !m.IsContinuous() {
		src = m.Clone()
		defer src.Close()
	}
	data, err := src.DataPtrUint8()
	if err != nil {
		return false
	}
	srcStep := max(src.Step(), w*ch)
	rowBytes := w * ch
	need := h * rowBytes
	if cap(dst.Pix) < need {
		dst.Pix = make([]byte, need)
	}
	pix := dst.Pix[:need]
	if srcStep == rowBytes && len(data) >= need {
		copy(pix, data[:need])
	} else {
		if len(data) < (h-1)*srcStep+rowBytes {
			return false
		}
		for y := 0; y < h; y++ {
			copy(pix[y*rowBytes:(y+1)*rowBytes], data[y*srcStep:y*srcStep+rowBytes])
		}
	}
	dst.W, dst.H, dst.Stride, dst.Ch, dst.Pix = w, h, rowBytes, ch, pix
	return true
}

func rawFrameMatView(raw detect.RawFrame) (gocv.Mat, error) {
	if raw.W <= 0 || raw.H <= 0 || (raw.Ch != 3 && raw.Ch != 4) {
		return gocv.Mat{}, fmt.Errorf("capture: invalid frame geometry %dx%d ch=%d", raw.W, raw.H, raw.Ch)
	}
	rowBytes := raw.W * raw.Ch
	if raw.Stride > 0 && raw.Stride != rowBytes {
		return gocv.Mat{}, fmt.Errorf("capture: unsupported frame stride %d (want %d)", raw.Stride, rowBytes)
	}
	need := raw.H * rowBytes
	if len(raw.Pix) < need {
		return gocv.Mat{}, fmt.Errorf("capture: frame buffer too short (%d < %d)", len(raw.Pix), need)
	}
	matType := gocv.MatTypeCV8UC3
	if raw.Ch == 4 {
		matType = gocv.MatTypeCV8UC4
	}
	return gocv.NewMatFromBytes(raw.H, raw.W, matType, raw.Pix[:need])
}

// FrameToMat 将紧凑 BGR/BGRA detect.RawFrame 拷贝为拥有独立内存的 gocv.Mat（供 preview 绘制与显示）。
func FrameToMat(raw detect.RawFrame) (gocv.Mat, error) {
	view, err := rawFrameMatView(raw)
	if err != nil {
		return gocv.Mat{}, err
	}
	owned := view.Clone()
	_ = view.Close()
	return owned, nil
}

// EncodeRawFrameJPEG 直接借用 raw.Pix 视图进行 JPEG 压缩，彻底消除热路径 921KB Mat.Clone() 拷贝。
// 调用期间 raw.Pix 必须保持不变（edge/agent 已在双缓冲工作帧上独占 raw.Pix）。
func EncodeRawFrameJPEG(raw detect.RawFrame, quality int) ([]byte, error) {
	if quality <= 0 || quality > 100 {
		quality = 70
	}
	view, err := rawFrameMatView(raw)
	if err != nil {
		return nil, err
	}
	defer view.Close()
	buf, err := gocv.IMEncodeWithParams(gocv.JPEGFileExt, view, []int{gocv.IMWriteJpegQuality, quality})
	if err != nil {
		return nil, err
	}
	defer buf.Close()
	rawBytes := buf.GetBytes()
	out := make([]byte, len(rawBytes))
	copy(out, rawBytes)
	return out, nil
}

// CaptureLatestWithRotate 持续采图、按 0/90/180/270° 旋转并发布到三缓冲 FrameSlot。
func CaptureLatestWithRotate(ctx context.Context, camera string, rotateDeg int, dst *FrameSlot) error {
	normDeg, err := NormalizeRotateDeg(rotateDeg)
	if err != nil {
		return err
	}
	var src any = camera
	if n, err := strconv.Atoi(camera); err == nil {
		src = n
	}
	vc, err := gocv.OpenVideoCapture(src)
	if err != nil {
		return err
	}
	defer vc.Close()
	if _, isCamIdx := src.(int); isCamIdx {
		vc.Set(gocv.VideoCaptureFOURCC, vc.ToCodec("MJPG"))
		vc.Set(gocv.VideoCaptureFrameWidth, 640)
		vc.Set(gocv.VideoCaptureFrameHeight, 480)
		vc.Set(gocv.VideoCaptureFPS, 30)
	}
	vc.Set(gocv.VideoCaptureBufferSize, 1)

	frame := gocv.NewMat()
	defer frame.Close()
	rotated := gocv.NewMat()
	defer rotated.Close()

	const maxConsecFails = 50
	consecFails := 0
	for ctx.Err() == nil {
		if !vc.Read(&frame) || frame.Empty() {
			consecFails++
			if consecFails >= maxConsecFails {
				return fmt.Errorf("capture: camera %q read failed %d consecutive times", camera, consecFails)
			}
			select {
			case <-ctx.Done():
				return ctx.Err()
			case <-time.After(20 * time.Millisecond):
			}
			continue
		}
		consecFails = 0
		out, err := RotateMat(frame, &rotated, normDeg)
		if err != nil {
			return err
		}
		if CopyMatIntoFrame(out, dst.WriteBuffer()) {
			dst.Publish()
		}
	}
	return ctx.Err()
}
