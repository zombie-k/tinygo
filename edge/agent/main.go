// Command car-agent 是树莓派上的唯一车端中枢进程（服务 akeman / arcade / tt / follow 全部固件）。
//
// 两种典型运行形态：
//   - 模式 C（树莓派直连 STM32 独立运行，无 PC）：
//     car-agent -port /dev/ttyUSB0 -listen "" -vision -camera 0 -rotate 180 -track-mode gimbal ...
//     （即使保持默认 -listen :9000，在无 PC 订阅时也自动保持零 JPEG 编码、零 UDP 发包）
//   - 模式 B（树莓派中枢 + PC 远程控制/视觉渲染）：
//     car-agent -port /dev/ttyUSB0 -listen :9000 [-vision ...]
//     PC 上位机（dashboard_qt.py / ioctl / gamepad / preview）直接连 udp://<树莓派IP>:9000。
package main

import (
	"context"
	"flag"
	"fmt"
	"os"
	"os/signal"
	"runtime"
	"syscall"
	"time"

	"github.com/zombie-k/tinygo/pkg/transport"
)

// visionConfig 统一承载视觉插件参数（ort 与 !ort 构建共享定义）。
type visionConfig struct {
	Enabled      bool
	Camera       string
	RotateDeg    int
	DetectorKind string
	ModelPath    string
	ORTLib       string
	TrackMode    string
	YawSign      float64
	PitchSign    float64
}

// visionRunner 将视觉插件的初始化与后台启动解耦，确保 Hub 完成挂载与 Owner 初始化后再启动推理协程。
type visionRunner interface {
	visionHooks
	Start(ctx context.Context, hub *Hub) <-chan error
	Close() error
}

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
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func run() error {
	port := flag.String("port", "/dev/ttyUSB0", "STM32 串口设备（如 /dev/ttyUSB0 或 /dev/serial0）")
	baud := flag.Int("baud", 115200, "STM32 串口波特率")
	listen := flag.String("listen", ":9000", "面向 PC 的 UDP 监听地址（留空 \"\" 即纯模式 C，不开网络端口）")

	vision := flag.Bool("vision", false, "挂载视觉跟随插件（需用 `-tags ort` 编译；关闭时为纯中继，服务 akeman/arcade/tt）")
	camera := flag.String("camera", "0", "摄像头设备号或 GStreamer 管道（-vision 时使用）")
	rotateDeg := flag.Int("rotate", 0, "画面顺时针旋转角度：0 / 90 / 180 / 270")
	detectorKind := flag.String("detector", "auto", "检测器：auto / yolo / ultraface")
	modelPath := flag.String("model", "vision/models/yolo/yolov8n-320.onnx", "ONNX 模型路径")
	ortLib := flag.String("ort", defaultORT(), "libonnxruntime 路径")
	trackMode := flag.String("track-mode", "gimbal", "视觉跟踪模式：chassis / gimbal / cascade")
	yawSign := flag.Float64("yaw-sign", 1, "水平云台方向符号：+1 或 -1")
	pitchSign := flag.Float64("pitch-sign", 1, "俯仰云台方向符号：+1 或 -1")
	flag.Parse()

	ep, err := transport.ParseEndpoint(*port)
	if err != nil {
		return fmt.Errorf("car-agent: invalid -port %q: %w", *port, err)
	}
	if ep.Kind != transport.EndpointSerial {
		return fmt.Errorf("car-agent: -port must be a local serial device, got %q", *port)
	}
	if *yawSign != 1 && *yawSign != -1 {
		return fmt.Errorf("car-agent: -yaw-sign must be +1 or -1, got %v", *yawSign)
	}
	if *pitchSign != 1 && *pitchSign != -1 {
		return fmt.Errorf("car-agent: -pitch-sign must be +1 or -1, got %v", *pitchSign)
	}

	conn, err := transport.Open(*port, *baud, 500*time.Millisecond)
	if err != nil {
		return fmt.Errorf("car-agent: open stm32 %s: %w", *port, err)
	}
	defer conn.Close()

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	vcfg := visionConfig{
		Enabled:      *vision,
		Camera:       *camera,
		RotateDeg:    *rotateDeg,
		DetectorKind: *detectorKind,
		ModelPath:    *modelPath,
		ORTLib:       *ortLib,
		TrackMode:    *trackMode,
		YawSign:      *yawSign,
		PitchSign:    *pitchSign,
	}
	vr, err := newVisionPlugin(vcfg)
	if err != nil {
		return err
	}

	hub, err := NewHub(conn, *listen, vr)
	if err != nil {
		if vr != nil {
			_ = vr.Close()
		}
		return err
	}

	var visErr <-chan error
	if vr != nil {
		visErr = vr.Start(ctx, hub)
	}

	if hub.LocalUDPAddr() != "" {
		fmt.Printf("car-agent: stm32=%s @ %d | udp=%s | vision=%v | owner=%s\n",
			*port, *baud, hub.LocalUDPAddr(), *vision, hub.Owner())
	} else {
		fmt.Printf("car-agent: Mode C standalone | stm32=%s @ %d | vision=%v | owner=%s\n",
			*port, *baud, *vision, hub.Owner())
	}

	var visDone chan struct{}
	if visErr != nil {
		visDone = make(chan struct{})
		go func() {
			defer close(visDone)
			if err := <-visErr; err != nil {
				fmt.Fprintf(os.Stderr, "car-agent: vision plugin stopped: %v\n", err)
				stop()
			}
		}()
	}

	runErr := hub.Run(ctx)
	if visDone != nil {
		<-visDone
	}
	return runErr
}
