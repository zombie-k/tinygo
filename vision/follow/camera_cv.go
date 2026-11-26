//go:build ort

package follow

import (
	"context"
	"image"
	"strconv"
	"time"

	"gocv.io/x/gocv"
)

// 采集只用树莓派上已经编好的 OpenCV：CSI 出来是 BGR，这里转成 image.RGBA
// 交给 letterbox。推理不进 OpenCV DNN。只保留最新一帧，检测慢的时候旧帧被盖掉。

// DefaultCamera 是树莓派 CSI 的一条 GStreamer 管道。OpenCV 若没编进 GStreamer，
// 进程用 -camera 0 打开 /dev/video0。drop 和 max-buffers 让管道本身也不堆帧。
const DefaultCamera = "libcamerasrc ! video/x-raw,width=640,height=480,framerate=15/1 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1"

// CaptureLatest 不停读摄像头，把最新一帧放进 dst。调用方用 Load 取走，不要在这里做检测。
func CaptureLatest(ctx context.Context, camera string, dst *Slot[image.Image]) error {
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
		dst.Store(matToRGBA(frame))
	}
	return ctx.Err()
}

// matToRGBA 把 OpenCV 的 BGR（或 BGRA）拷成 RGBA。必须拷贝：下一拍 Read 会覆写同一块 Mat。
func matToRGBA(m gocv.Mat) *image.RGBA {
	w, h := m.Cols(), m.Rows()
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	raw, err := m.DataPtrUint8()
	if err != nil || w <= 0 || h <= 0 {
		return img
	}
	ch := m.Channels()
	if ch < 3 {
		return img
	}
	step := m.Step()
	if step < w*ch {
		step = w * ch
	}
	for y := 0; y < h; y++ {
		row := raw[y*step : y*step+w*ch]
		out := img.Pix[y*img.Stride : y*img.Stride+w*4]
		for x := 0; x < w; x++ {
			b := row[x*ch]
			g := row[x*ch+1]
			r := row[x*ch+2]
			o := x * 4
			out[o] = r
			out[o+1] = g
			out[o+2] = b
			out[o+3] = 255
		}
	}
	return img
}
