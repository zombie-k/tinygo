//go:build ort

// 树莓派上的视觉跟随生产进程：组装检测插件（vision/detect）、三缓冲采图（vision/capture）、
// 跟随控制律（vision/follow）与 STM32 串口链路（vision/follow/vehicle）。
// 不依赖 PC 调试桥接（vision/follow/bridge）。
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"image"
	_ "image/jpeg"
	_ "image/png"
	"os"
	"os/signal"
	"runtime"
	"syscall"
	"time"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/detect"
	_ "github.com/zombie-k/tinygo/vision/detect/ultraface"
	_ "github.com/zombie-k/tinygo/vision/detect/yolo"
	"github.com/zombie-k/tinygo/vision/follow"
	"github.com/zombie-k/tinygo/vision/follow/vehicle"
)

func defaultORT() string {
	switch runtime.GOOS {
	case "windows":
		return "lib/onnxruntime/onnxruntime.dll"
	case "linux":
		switch runtime.GOARCH {
		case "amd64":
			return "lib/onnxruntime/libonnxruntime_x64.so.1.22.0"
		case "arm64":
			return "lib/onnxruntime/libonnxruntime_aarch64.so.1.22.0"
		}
	}
	return ""
}

func main() {
	imagePath := flag.String("image", "", "静态照片；设置后不打开串口")
	detectorKind := flag.String("detector", "auto", "检测器插件：auto（按 ONNX 形状自动识别）/ yolo / ultraface")
	modelPath := flag.String("model", "vision/models/yolo/yolov8n-320.onnx", "ONNX 模型路径（如 vision/models/yolo/yolov8n-320.onnx 或 vision/models/ultraface/version-RFB-320.onnx）")
	ortLib := flag.String("ort", defaultORT(), "libonnxruntime 的路径；默认用仓库 lib/onnxruntime 里对应架构的 1.22.0")
	trackModeFlag := flag.String("track-mode", "chassis", "跟踪模式：chassis（单轴俯仰+底盘直追）/ gimbal（纯二维云台，底盘静止）/ cascade（二维云台内环+底盘串级外环）")
	yawSign := flag.Float64("yaw-sign", 1, "水平云台舵机方向符号：+1（默认，角度变大向右转）或 -1（反向安装）")
	port := flag.String("port", "/dev/serial0", "串口；蓝牙占用 PL011 时改 /dev/ttyUSB0")
	baud := flag.Int("baud", 115200, "波特率")
	bench := flag.Bool("bench", false, "架空看轮子方向，不加载模型、不打开相机")
	camera := flag.String("camera", capture.DefaultCamera, "OpenCV 采集源：GStreamer 管道或设备号")
	rotateDeg := flag.Int("rotate", 0, "画面顺时针旋转角度：0 / 90 / 180 / 270（摄像头倒装填 180）")
	flag.Parse()

	rot, err := capture.NormalizeRotateDeg(*rotateDeg)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
	kind, err := detect.NormalizeKind(*detectorKind)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
	mode, err := follow.NormalizeTrackMode(*trackModeFlag)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
	if *yawSign != 1 && *yawSign != -1 {
		fmt.Fprintln(os.Stderr, "yaw-sign must be 1 or -1")
		os.Exit(2)
	}

	if *bench {
		if err := runBench(*port, *baud); err != nil {
			fmt.Fprintln(os.Stderr, err)
			os.Exit(1)
		}
		return
	}
	if *imagePath != "" {
		os.Exit(runImage(*imagePath, kind, mode, *yawSign, *modelPath, *ortLib, rot))
	}
	if err := runFollow(*port, *baud, kind, mode, *yawSign, *modelPath, *ortLib, *camera, rot); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func makeTrackerParams(target detect.TargetProfile, mode follow.TrackMode, yawSign, w, h float64) follow.Params {
	p := follow.DefaultParamsForTarget(target, w, h)
	p.ApplyTrackMode(mode)
	p.YawSign = yawSign
	return p
}

func runImage(path string, kind detect.Kind, mode follow.TrackMode, yawSign float64, model, ortLib string, rotateDeg int) int {
	f, err := os.Open(path)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		return 1
	}
	defer f.Close()
	img, _, err := image.Decode(f)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		return 1
	}
	img, err = capture.RotateImage(img, rotateDeg)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		return 1
	}
	det, err := detect.Open(kind, model, ortLib)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		return 1
	}
	defer det.Close()
	boxes, err := det.Detect(img)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		return 1
	}
	if len(boxes) == 0 {
		fmt.Printf("no %s\n", det.Target())
		return 2
	}
	b := img.Bounds()
	p := makeTrackerParams(det.Target(), mode, yawSign, float64(b.Dx()), float64(b.Dy()))
	cmd := follow.NewTracker(p).Update(time.Now(), boxes)
	for _, box := range boxes {
		fmt.Printf("%s x=%d y=%d w=%d h=%d score=%.3f\n",
			det.Target(), int(box.X), int(box.Y), int(box.W), int(box.H), box.Score)
	}
	pitch := 0
	if cmd.PitchSet {
		pitch = cmd.Pitch
	}
	if cmd.YawSet {
		fmt.Printf("cmd mode=%s throttle=%d turn=%d pitch=%d yaw=%d\n", mode, cmd.Throttle, cmd.Turn, pitch, cmd.Yaw)
	} else {
		fmt.Printf("cmd throttle=%d turn=%d pitch=%d\n", cmd.Throttle, cmd.Turn, pitch)
	}
	out := boxesPath(path)
	if err := saveBoxes(img, boxes, out); err != nil {
		fmt.Fprintln(os.Stderr, err)
		return 1
	}
	fmt.Println(out)
	return 0
}

func runBench(port string, baud int) error {
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	conn, err := link.Open(port, baud, 500*time.Millisecond)
	if err != nil {
		return err
	}
	defer conn.Close()
	err = vehicle.RunBench(ctx, conn)
	if errors.Is(err, context.Canceled) {
		return nil
	}
	return err
}

func runFollow(port string, baud int, kind detect.Kind, mode follow.TrackMode, yawSign float64, model, ortLib, camera string, rotateDeg int) error {
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	conn, err := link.Open(port, baud, 500*time.Millisecond)
	if err != nil {
		return err
	}
	defer conn.Close()

	var latest capture.Slot[follow.Command]
	linkErr := make(chan error, 1)
	go func() {
		err := vehicle.RunLink(ctx, conn, &latest)
		if errors.Is(err, context.Canceled) {
			err = nil
		}
		linkErr <- err
	}()

	det, err := detect.Open(kind, model, ortLib)
	if err != nil {
		stop()
		<-linkErr
		return err
	}
	defer det.Close()
	fmt.Printf("follow: loaded detector=%s target=%s mode=%s model=%s\n", det.Name(), det.Target(), mode, model)

	var frames capture.FrameSlot
	camErr := make(chan error, 1)
	go func() { camErr <- capture.CaptureLatestWithRotate(ctx, camera, rotateDeg, &frames) }()

	var tr *follow.Tracker
	var frameW, frameH int
	var printed follow.Command
	var lastSeq uint64
	var lastFrameAt time.Time
	var lastStaleUpdate time.Time

	for {
		select {
		case err := <-linkErr:
			stop()
			<-camErr
			return err
		default:
		}
		select {
		case err := <-camErr:
			stop()
			<-linkErr
			if errors.Is(err, context.Canceled) {
				return nil
			}
			return err
		default:
		}

		frame, seq, ok := frames.Acquire(lastSeq)
		if !ok {
			now := time.Now()
			if tr != nil && !lastFrameAt.IsZero() && now.Sub(lastFrameAt) >= 300*time.Millisecond &&
				(lastStaleUpdate.IsZero() || now.Sub(lastStaleUpdate) >= 100*time.Millisecond) {
				lastStaleUpdate = now
				cmd := tr.Update(now, nil)
				latest.Store(cmd)
				if cmdChanged(cmd, printed) {
					printCmd(cmd, " (camera stale)")
					printed = cmd
				}
			}
			time.Sleep(10 * time.Millisecond)
			continue
		}
		lastSeq = seq
		lastFrameAt = time.Now()
		lastStaleUpdate = time.Time{}

		boxes, err := det.DetectBGR(frame)
		if err != nil {
			stop()
			<-linkErr
			<-camErr
			return err
		}
		if tr == nil || frameW != frame.W || frameH != frame.H {
			frameW, frameH = frame.W, frame.H
			tr = follow.NewTracker(makeTrackerParams(det.Target(), mode, yawSign, float64(frameW), float64(frameH)))
		}
		cmd := tr.Update(lastFrameAt, boxes)
		latest.Store(cmd)
		if cmdChanged(cmd, printed) {
			printCmd(cmd, "")
			printed = cmd
		}
	}
}

func cmdChanged(a, b follow.Command) bool {
	return a.Throttle != b.Throttle || a.Turn != b.Turn ||
		a.Pitch != b.Pitch || a.Yaw != b.Yaw || a.Seen != b.Seen
}

func printCmd(cmd follow.Command, suffix string) {
	if cmd.YawSet {
		fmt.Printf("cmd throttle=%d turn=%d pitch=%d yaw=%d seen=%v%s\n",
			cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Yaw, cmd.Seen, suffix)
		return
	}
	fmt.Printf("cmd throttle=%d turn=%d pitch=%d seen=%v%s\n",
		cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Seen, suffix)
}
