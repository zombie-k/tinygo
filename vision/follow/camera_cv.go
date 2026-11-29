//go:build ort

package follow

import (
	"context"
	"strconv"
	"time"

	"gocv.io/x/gocv"
)

// 采集只用树莓派上已经编好的 OpenCV：CSI 出来是 BGR。
// 使用双缓冲 ping-pong 字节池拷贝原始 BGR 数据到 Slot[RawFrame]，避免每帧分配
// 1.2MB image.RGBA 与在被丢弃帧上白做 BGR→RGBA 像素转换。

// DefaultCamera 默认用 V4L2 设备 0（libcamera-v4l2 常见）。OpenCV 带 GStreamer 时
// 可改 -camera 为下列管道字符串：
//
//	libcamerasrc ! video/x-raw,width=640,height=480,framerate=15/1 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1
const DefaultCamera = "0"

// CaptureLatest 不停读摄像头，把最新一帧原始 BGR 写入无撕裂三缓冲 FrameSlot。
// 内部直接复用 FrameSlot 的三块像素缓冲，只在分辨率变化时分配，避免生产者覆盖消费者正在推理的帧。
func CaptureLatest(ctx context.Context, camera string, dst *FrameSlot) error {
	var src interface{} = camera
	if n, err := strconv.Atoi(camera); err == nil {
		src = n
	}
	cap, err := gocv.OpenVideoCapture(src)
	if err != nil {
		return err
	}
	defer cap.Close()

	frame := gocv.NewMat()
	defer frame.Close()

	for ctx.Err() == nil {
		if !cap.Read(&frame) || frame.Empty() {
			time.Sleep(20 * time.Millisecond)
			continue
		}
		wb := dst.WriteBuffer()
		if !copyMatIntoFrame(frame, wb) {
			continue
		}
		dst.Publish()
	}
	return ctx.Err()
}

// copyMatIntoFrame 将 OpenCV Mat 的原始 BGR/BGRA 字节拷入复用的 RawFrame，不分配新对象。
func copyMatIntoFrame(m gocv.Mat, dst *RawFrame) bool {
	w, h, ch := m.Cols(), m.Rows(), m.Channels()
	if w <= 0 || h <= 0 || ch < 3 {
		return false
	}
	data, err := m.DataPtrUint8()
	if err != nil {
		return false
	}
	srcStep := m.Step()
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
