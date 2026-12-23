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

// RotateMat 将 OpenCV Mat 按顺时针 deg（0/90/180/270）旋转到预分配的 dst 并返回结果 Mat。
// deg=0 时直接返回 src，不做拷贝；复用 dst 可避免热路径每帧分配 Mat。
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

// CopyMatIntoFrame 将 OpenCV Mat 的原始 BGR/BGRA 字节拷入复用的 detect.RawFrame，不分配新对象。
func CopyMatIntoFrame(m gocv.Mat, dst *detect.RawFrame) bool {
	w, h, ch := m.Cols(), m.Rows(), m.Channels()
	mt := m.Type()
	if w <= 0 || h <= 0 || (mt != gocv.MatTypeCV8UC3 && mt != gocv.MatTypeCV8UC4) {
		return false
	}
	src := m
	if !m.IsContinuous() {
		// 非连续/带行填充 ROI Mat 的 DataPtrUint8 仅返回紧凑元素数，先拷贝为连续 Mat 避免静默丢帧。
		src = m.Clone()
		defer src.Close()
	}
	data, err := src.DataPtrUint8()
	if err != nil {
		return false
	}
	srcStep := src.Step()
	rowBytes := w * ch
	if srcStep < rowBytes {
		srcStep = rowBytes
	}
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
	dst.W = w
	dst.H = h
	dst.Stride = rowBytes
	dst.Ch = ch
	dst.Pix = pix
	return true
}

// FrameToMat 将紧凑存储的 BGR/BGRA detect.RawFrame 拷贝为拥有独立底层内存的 gocv.Mat。
// 返回的 Mat 不借用 raw.Pix（可安全跨越 FrameSlot 缓冲复用生命周期），由调用方负责 Close。
func FrameToMat(raw detect.RawFrame) (gocv.Mat, error) {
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
	// NewMatFromBytes 仅零拷贝借用 raw.Pix，立即 Clone 并释放临时头，保证返回 Mat 独立持有 C++ 内存。
	view, err := gocv.NewMatFromBytes(raw.H, raw.W, matType, raw.Pix[:need])
	if err != nil {
		return gocv.Mat{}, err
	}
	owned := view.Clone()
	_ = view.Close()
	return owned, nil
}

// CaptureLatestWithRotate 不停读摄像头，按顺时针 0/90/180/270° 旋转画面后写入无撕裂三缓冲 FrameSlot，
// 用于摄像头正装（0°）、倒装（180°）或侧装场景，在进入推理前先将画面转正。
func CaptureLatestWithRotate(ctx context.Context, camera string, rotateDeg int, dst *FrameSlot) error {
	normDeg, err := NormalizeRotateDeg(rotateDeg)
	if err != nil {
		return err
	}
	var src interface{} = camera
	if n, err := strconv.Atoi(camera); err == nil {
		src = n
	}
	cap, err := gocv.OpenVideoCapture(src)
	if err != nil {
		return err
	}
	defer cap.Close()
	if _, isCamIdx := src.(int); isCamIdx {
		// 优先请求 MJPG 640x480@30fps 以降低 USB 带宽占用与室内暗光运动模糊；驱动不支持时静默回退默认。
		cap.Set(gocv.VideoCaptureFOURCC, cap.ToCodec("MJPG"))
		cap.Set(gocv.VideoCaptureFrameWidth, 640)
		cap.Set(gocv.VideoCaptureFrameHeight, 480)
		cap.Set(gocv.VideoCaptureFPS, 30)
	}
	// 尽量压缩 V4L2/驱动内部帧队列到 1 帧，配合三缓冲 FrameSlot 降低闭环视觉延迟。
	cap.Set(gocv.VideoCaptureBufferSize, 1)

	frame := gocv.NewMat()
	defer frame.Close()
	rotated := gocv.NewMat()
	defer rotated.Close()

	const maxConsecutiveReadFails = 50
	consecFails := 0
	for ctx.Err() == nil {
		if !cap.Read(&frame) || frame.Empty() {
			consecFails++
			if consecFails >= maxConsecutiveReadFails {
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
		wb := dst.WriteBuffer()
		if !CopyMatIntoFrame(out, wb) {
			continue
		}
		dst.Publish()
	}
	return ctx.Err()
}
