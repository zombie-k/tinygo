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
// 推理循环通过帧序号 seq 严格去重：摄像头卡死时不重复推理旧帧，超过 300ms
// 无新帧即喂空框让 Tracker 归零油门停车。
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

	var frames follow.FrameSlot
	camErr := make(chan error, 1)
	go func() { camErr <- follow.CaptureLatest(ctx, camera, &frames) }()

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
			// 摄像头卡死或帧率低于推理时，不重复推理同一旧帧；超过 300ms 无新帧按 100ms 节拍喂 nil
			// （既保证 300ms 立刻停车，又防止 10ms 轮询以 100Hz 狂打俯仰步进导致云台猛甩回中）。
			now := time.Now()
			if tr != nil && !lastFrameAt.IsZero() && now.Sub(lastFrameAt) >= 300*time.Millisecond &&
				(lastStaleUpdate.IsZero() || now.Sub(lastStaleUpdate) >= 100*time.Millisecond) {
				lastStaleUpdate = now
				cmd := tr.Update(now, nil)
				latest.Store(cmd)
				if cmd.Throttle != printed.Throttle || cmd.Turn != printed.Turn || cmd.Pitch != printed.Pitch || cmd.Seen != printed.Seen {
					fmt.Printf("cmd throttle=%d turn=%d pitch=%d seen=%v (camera stale)\n", cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Seen)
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
			return err
		}
		if tr == nil || frameW != frame.W || frameH != frame.H {
			frameW, frameH = frame.W, frame.H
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
