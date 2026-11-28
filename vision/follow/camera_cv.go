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

// CaptureLatest 不停读摄像头，把最新一帧原始 BGR 放进 dst。
// 内部复用 3 块字节缓冲（triple-buffer，防止采集快于消费时撕裂），只在分辨率变化时分配，降低树莓派 GC 压力。
func CaptureLatest(ctx context.Context, camera string, dst *Slot[RawFrame]) error {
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

	var pool [3][]byte
	bufIdx := 0

	for ctx.Err() == nil {
		if !cap.Read(&frame) || frame.Empty() {
			time.Sleep(20 * time.Millisecond)
			continue
		}
		raw, ok := copyMatToPool(frame, &pool[bufIdx])
		if !ok {
			continue
		}
		dst.Store(raw)
		bufIdx = (bufIdx + 1) % len(pool)
	}
	return ctx.Err()
}

// copyMatToPool 将 OpenCV Mat 的原始 BGR/BGRA 字节拷入复用切片，不分配新对象。
func copyMatToPool(m gocv.Mat, buf *[]byte) (RawFrame, bool) {
	w, h, ch := m.Cols(), m.Rows(), m.Channels()
	if w <= 0 || h <= 0 || ch < 3 {
		return RawFrame{}, false
	}
	data, err := m.DataPtrUint8()
	if err != nil {
		return RawFrame{}, false
	}
	srcStep := m.Step()
	rowBytes := w * ch
	if srcStep < rowBytes {
		srcStep = rowBytes
	}
	need := h * rowBytes
	if cap(*buf) < need {
		*buf = make([]byte, need)
	}
	pix := (*buf)[:need]
	if srcStep == rowBytes && len(data) >= need {
		copy(pix, data[:need])
	} else {
		for y := 0; y < h; y++ {
			copy(pix[y*rowBytes:(y+1)*rowBytes], data[y*srcStep:y*srcStep+rowBytes])
		}
	}
	return RawFrame{
		W:      w,
		H:      h,
		Stride: rowBytes,
		Ch:     ch,
		Pix:    pix,
	}, true
}
