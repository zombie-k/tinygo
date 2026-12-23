// Command car-agent 是树莓派上的唯一车端中枢进程（服务 akeman / arcade 全部固件）。
//
// 两种典型运行形态：
//   - 模式 C（树莓派直连 STM32 独立运行，无 PC）：
//     car-agent -port /dev/ttyUSB0 -listen "" -vision -camera 0 -rotate 180 -track-mode gimbal ...
//     （即使保持默认 -listen :9000，在无 PC 订阅时也自动保持零 JPEG 编码、零 UDP 发包）
//   - 模式 B（树莓派中枢 + PC 远程控制/视觉渲染）：
//     car-agent -port /dev/ttyUSB0 -listen :9000 [-vision ...]
//     PC 上位机（dashboard_qt.py / ioctl / gamepad）直接连 udp://<树莓派IP>:9000。
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"os"
	"os/signal"
	"strings"
	"syscall"
	"time"

	"github.com/zombie-k/tinygo/pkg/relay"
	"github.com/zombie-k/tinygo/pkg/transport"
	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/detect"
)

// visionConfig 统一承载视觉插件参数（ort 与 !ort 构建共享定义）。
type visionConfig struct {
	VisionMode    relay.VisionMode
	ModelExplicit bool
	Camera        string
	CameraBackend string
	RpicamWidth   int
	RpicamHeight  int
	RpicamFPS     float64
	RpicamArgs    string
	RotateDeg     int
	DetectorKind  string
	ModelPath     string
	ORTLib        string
	TrackMode     string
	YawSign       float64
	PitchSign     float64
	MaxThrottle   int
	MinScore      float64
	ForwardPitch  int
	GesturePause  bool
	ReacquireTurn bool
}

func buildRpicamOptions(cfg visionConfig) (capture.RpicamOptions, error) {
	camIdx, err := capture.ParseRpicamCameraIndex(cfg.Camera)
	if err != nil {
		return capture.RpicamOptions{}, err
	}
	extraArgs, err := capture.SplitArgs(cfg.RpicamArgs)
	if err != nil {
		return capture.RpicamOptions{}, err
	}
	opts := capture.RpicamOptions{
		CameraIndex: camIdx,
		Width:       cfg.RpicamWidth,
		Height:      cfg.RpicamHeight,
		FPS:         cfg.RpicamFPS,
		RotateDeg:   cfg.RotateDeg,
		ExtraArgs:   extraArgs,
	}
	if _, err := capture.BuildRpicamArgs(opts); err != nil {
		return capture.RpicamOptions{}, err
	}
	return opts, nil
}

func resolveVisionMode(legacyVision bool, rawMode string) (relay.VisionMode, error) {
	raw := strings.ToLower(strings.TrimSpace(rawMode))
	switch raw {
	case "":
		if legacyVision {
			return relay.VisionTrack, nil
		}
		return relay.VisionOff, nil
	case string(relay.VisionOff):
		if legacyVision {
			return "", errors.New("car-agent: -vision and -vision-mode off conflict")
		}
		return relay.VisionOff, nil
	case string(relay.VisionStream):
		return relay.VisionStream, nil
	case string(relay.VisionDetect):
		return relay.VisionDetect, nil
	case string(relay.VisionTrack):
		return relay.VisionTrack, nil
	default:
		return "", fmt.Errorf("car-agent: invalid -vision-mode %q (want off, stream, detect or track)", rawMode)
	}
}

// visionRunner 将视觉插件的初始化与后台启动解耦，确保 Hub 完成挂载与 Owner 初始化后再启动推理协程。
type visionRunner interface {
	visionHooks
	Start(ctx context.Context, hub *Hub) <-chan error
	Close() error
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

	visionMode := flag.String("vision-mode", "", "视觉形态：off / stream / detect / track（非 off 自动启用视觉插件，需 `-tags ort`）")
	vision := flag.Bool("vision", false, "兼容开关：等价于 -vision-mode track（需 `-tags ort`）")
	camera := flag.String("camera", "0", "摄像头设备号、GStreamer 管道或 rpicam CSI 索引（开启视觉时使用）")
	cameraBackend := flag.String("camera-backend", capture.BackendGoCV, "采图后端：gocv（默认，USB/V4L2/GStreamer）或 rpicam（树莓派原生 rpicam-vid/libcamera-vid YUV420）")
	rpicamWidth := flag.Int("rpicam-width", capture.DefaultRpicamWidth, "rpicam 输出宽度（正偶数，树莓派 4B ISP 建议 64 的倍数）")
	rpicamHeight := flag.Int("rpicam-height", capture.DefaultRpicamHeight, "rpicam 输出高度（正偶数）")
	rpicamFPS := flag.Float64("rpicam-fps", capture.DefaultRpicamFPS, "rpicam 采集帧率")
	rpicamArgs := flag.String("rpicam-args", "", "透传给 rpicam-vid 的额外硬件 ISP 参数（如 \"--ev 0.8 --metering spot\"）")
	rotateDeg := flag.Int("rotate", 0, "画面顺时针旋转角度：0 / 90 / 180 / 270")
	detectorKind := flag.String("detector", "auto", "检测器：auto / yolo / ultraface / yunet / scrfd / yolo26pose")
	modelPath := flag.String("model", "vision/models/yolo/yolov8n-320.onnx", "ONNX 模型路径（stream 模式可留空 \"\" 仅图传）")
	ortLib := flag.String("ort", detect.DefaultORTLib(), "libonnxruntime 路径")
	trackMode := flag.String("track-mode", "gimbal", "视觉跟踪模式：chassis / gimbal / cascade")
	yawSign := flag.Float64("yaw-sign", 1, "水平云台方向符号：+1 或 -1")
	pitchSign := flag.Float64("pitch-sign", 1, "俯仰云台方向符号：+1 或 -1")
	maxThrottle := flag.Int("max-throttle", -1, "覆盖跟随最大油门 [0,100]（<0 使用控制律默认 45）")
	minScore := flag.Float64("min-score", -1, "覆盖目标最低检测分数 (0,1]（<0 使用模型预设默认）")
	forwardPitch := flag.Int("forward-pitch", -1, "覆盖前视俯仰角 [0,180]（<0 使用默认 65°）")
	gesturePause := flag.Bool("gesture-pause", false, "启用 17 点举手过头顶 0.5s 切换 PAUSED（默认关闭）")
	reacquireTurn := flag.Bool("reacquire-turn", false, "丢目标 REACQUIRE 期间允许车体限幅原地转向（方案 D1；默认 false 为方案 D2 车体静止）")
	flag.Parse()

	initMode, err := resolveVisionMode(*vision, *visionMode)
	if err != nil {
		return err
	}
	camBackend, err := capture.NormalizeBackend(*cameraBackend)
	if err != nil {
		return err
	}
	modelExplicit := false
	flag.Visit(func(f *flag.Flag) {
		if f.Name == "model" {
			modelExplicit = true
		}
	})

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

	vcfg := visionConfig{
		VisionMode:    initMode,
		ModelExplicit: modelExplicit,
		Camera:        *camera,
		CameraBackend: camBackend,
		RpicamWidth:   *rpicamWidth,
		RpicamHeight:  *rpicamHeight,
		RpicamFPS:     *rpicamFPS,
		RpicamArgs:    *rpicamArgs,
		RotateDeg:     *rotateDeg,
		DetectorKind:  *detectorKind,
		ModelPath:     *modelPath,
		ORTLib:        *ortLib,
		TrackMode:     *trackMode,
		YawSign:       *yawSign,
		PitchSign:     *pitchSign,
		MaxThrottle:   *maxThrottle,
		MinScore:      *minScore,
		ForwardPitch:  *forwardPitch,
		GesturePause:  *gesturePause,
		ReacquireTurn: *reacquireTurn,
	}
	if err := validateVisionConfig(vcfg); err != nil {
		return err
	}

	conn, err := transport.Open(*port, *baud, 500*time.Millisecond)
	if err != nil {
		return fmt.Errorf("car-agent: open stm32 %s: %w", *port, err)
	}
	defer conn.Close()

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	vr, err := newVisionPlugin(vcfg)
	if err != nil {
		return err
	}

	hub, err := newHubWithMode(conn, *listen, vr, initMode)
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

	hasDet := vr != nil && vr.HasDetector()
	if hub.LocalUDPAddr() != "" {
		fmt.Printf("car-agent: stm32=%s @ %d | udp=%s | vision_mode=%s | detector=%v | owner=%s\n",
			*port, *baud, hub.LocalUDPAddr(), hub.VisionMode(), hasDet, hub.Owner())
	} else {
		fmt.Printf("car-agent: Mode C standalone | stm32=%s @ %d | vision_mode=%s | detector=%v | owner=%s\n",
			*port, *baud, hub.VisionMode(), hasDet, hub.Owner())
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
