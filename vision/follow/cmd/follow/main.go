//go:build ort

// 树莓派上的跟随进程。只负责把库接起来：串口、检测、摄像头。
// 控制律在 vision/follow，底盘固件在 firmware/app/follow。
// -image 只对一张照片打框，不打开串口。-bench 只发驾驶帧，不加载模型。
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
	"github.com/zombie-k/tinygo/vision/follow"
)

// defaultORT 按当前进程的系统选仓库里的 ONNX Runtime 1.22.0。
// 从仓库根运行时这三条相对路径都能找到。树莓派是 aarch64，笔记本是 x64。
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
	modelPath := flag.String("model", "vision/follow/models/yolov8n-320.onnx", "YOLOv8n ONNX，输入 320")
	ortLib := flag.String("ort", defaultORT(), "libonnxruntime 的路径；默认用仓库 lib/onnxruntime 里对应架构的 1.22.0")
	port := flag.String("port", "/dev/serial0", "串口；蓝牙占用 PL011 时改 /dev/ttyUSB0")
	baud := flag.Int("baud", 115200, "波特率")
	bench := flag.Bool("bench", false, "架空看轮子方向，不加载模型、不打开相机")
	camera := flag.String("camera", follow.DefaultCamera, "OpenCV 采集源：GStreamer 管道或设备号")
	flag.Parse()

	if *bench {
		if err := runBench(*port, *baud); err != nil {
			fmt.Fprintln(os.Stderr, err)
			os.Exit(1)
		}
		return
	}
	if *imagePath != "" {
		os.Exit(runImage(*imagePath, *modelPath, *ortLib))
	}
	if err := runFollow(*port, *baud, *modelPath, *ortLib, *camera); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func runImage(path, model, ortLib string) int {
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
	det, err := follow.NewDetector(model, ortLib)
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
		fmt.Println("no person")
		return 2
	}
	b := img.Bounds()
	cmd := follow.NewTracker(follow.DefaultParams(float64(b.Dx()), float64(b.Dy()))).Update(time.Now(), boxes)
	for _, box := range boxes {
		fmt.Printf("person x=%d y=%d w=%d h=%d score=%.3f\n",
			int(box.X), int(box.Y), int(box.W), int(box.H), box.Score)
	}
	pitch := 0
	if cmd.PitchSet {
		pitch = cmd.Pitch
	}
	fmt.Printf("cmd throttle=%d turn=%d pitch=%d\n", cmd.Throttle, cmd.Turn, pitch)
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
	err = follow.RunBench(ctx, conn)
	if errors.Is(err, context.Canceled) {
		return nil
	}
	return err
}

// runFollow 先打开串口并让 RunLink 开始发 DRIVE 0，再加载模型和摄像头。
// 模型或摄像头若花掉超过 500ms，驾驶帧已经在刷新 Link，车不会中途解除武装。
func runFollow(port string, baud int, model, ortLib, camera string) error {
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	conn, err := link.Open(port, baud, 500*time.Millisecond)
	if err != nil {
		return err
	}
	defer conn.Close()

	var latest follow.Slot[follow.Command]
	linkErr := make(chan error, 1)
	go func() {
		err := follow.RunLink(ctx, conn, &latest)
		if errors.Is(err, context.Canceled) {
			err = nil
		}
		linkErr <- err
	}()

	det, err := follow.NewDetector(model, ortLib)
	if err != nil {
		stop()
		<-linkErr
		return err
	}
	defer det.Close()

	var frames follow.Slot[image.Image]
	camErr := make(chan error, 1)
	go func() { camErr <- follow.CaptureLatest(ctx, camera, &frames) }()

	var tr *follow.Tracker
	var frameW, frameH int
	var printed follow.Command
	for {
		select {
		case err := <-linkErr:
			stop()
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
		img, ok := frames.Load()
		if !ok {
			time.Sleep(10 * time.Millisecond)
			continue
		}
		boxes, err := det.Detect(img)
		if err != nil {
			stop()
			<-linkErr
			return err
		}
		b := img.Bounds()
		// 控制律用采集分辨率，不用模型的 320。分辨率变了就新建跟踪器。
		if tr == nil || frameW != b.Dx() || frameH != b.Dy() {
			frameW, frameH = b.Dx(), b.Dy()
			tr = follow.NewTracker(follow.DefaultParams(float64(frameW), float64(frameH)))
		}
		cmd := tr.Update(time.Now(), boxes)
		latest.Store(cmd)
		if cmd.Throttle != printed.Throttle || cmd.Turn != printed.Turn || cmd.Pitch != printed.Pitch || cmd.Seen != printed.Seen {
			fmt.Printf("cmd throttle=%d turn=%d pitch=%d seen=%v\n", cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Seen)
			printed = cmd
		}
	}
}
