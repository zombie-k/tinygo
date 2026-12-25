// Command car-agent 是树莓派车端统一边缘代理（服务 AkeMan / Arcade 全功能双车）。
//
// 生命周期不变量：
//   - 建立统一可取消 runCtx；串口连续异常导致 hub.Run 退出时立即 cancelRun() 再汇合 <-visDone，
//     彻底根除拔掉 USB 串口后的永久挂死死锁。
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

// visionConfig 承载 ort 与 !ort 共享的视觉插件参数。
type visionConfig struct {
	VisionMode     relay.VisionMode
	ModelExplicit  bool
	RotateExplicit bool
	Camera         string
	CameraBackend  string
	RpicamWidth    int
	RpicamHeight   int
	RpicamFPS      float64
	RpicamArgs     string
	RotateDeg      int
	DetectorKind   string
	ModelPath      string
	ORTLib         string
	TrackMode      string
	YawSign        float64
	PitchSign      float64
	MaxThrottle    int
	MinScore       float64
	ForwardPitch   int
	GesturePause   bool
	ReacquireTurn  bool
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
	rot := cfg.RotateDeg
	keepZero := false
	if cfg.RotateExplicit && rot == 0 {
		keepZero = true
	} else if !cfg.RotateExplicit {
		rot = capture.DefaultRpicamRotateDeg
	}
	opts := capture.RpicamOptions{
		CameraIndex: camIdx,
		Width:       cfg.RpicamWidth,
		Height:      cfg.RpicamHeight,
		FPS:         cfg.RpicamFPS,
		RotateDeg:   rot,
		KeepZeroRot: keepZero,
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
	case relay.VisionOff:
		if legacyVision {
			return "", errors.New("car-agent: -vision and -vision-mode off conflict")
		}
		return relay.VisionOff, nil
	case relay.VisionStream:
		return relay.VisionStream, nil
	case relay.VisionDetect:
		return relay.VisionDetect, nil
	case relay.VisionTrack:
		return relay.VisionTrack, nil
	default:
		return "", fmt.Errorf("car-agent: invalid -vision-mode %q (want off, stream, detect or track)", rawMode)
	}
}

type visionRunner interface {
	visionHooks
	Start(ctx context.Context, hub *Hub) <-chan error
	Close() error
}

// runSession 编排 Hub 与可选 visionRunner 的共享生命周期：
// 任意一侧退出立即触发 cancelRun()，保证串口异常退出时绝不在 <-visDone 永久挂死。
func runSession(ctx context.Context, hub *Hub, vr visionRunner) error {
	runCtx, cancelRun := context.WithCancel(ctx)
	defer cancelRun()

	var visDone chan struct{}
	if vr != nil {
		visErr := vr.Start(runCtx, hub)
		visDone = make(chan struct{})
		go func() {
			defer close(visDone)
			if err := <-visErr; err != nil && !errors.Is(err, context.Canceled) {
				fmt.Fprintf(os.Stderr, "car-agent: vision plugin stopped: %v\n", err)
				cancelRun()
			}
		}()
	}

	runErr := hub.Run(runCtx)
	// 串口连续异常或信号触发 hub.Run 退出后，立即取消 runCtx 通知视觉协程退出再汇合。
	cancelRun()
	if visDone != nil {
		<-visDone
	}
	return runErr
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
	listen := flag.String("listen", ":9000", "面向 PC 的 UDP 监听地址（留空 \"\" 即纯本地无网络）")

	visionMode := flag.String("vision-mode", "", "视觉形态：off / stream / detect / track（需 -tags ort）")
	vision := flag.Bool("vision", false, "等价于 -vision-mode track（需 -tags ort）")
	camera := flag.String("camera", "0", "摄像头设备号、GStreamer 管道或 rpicam CSI 索引")
	cameraBackend := flag.String("camera-backend", capture.BackendGoCV, "采图后端：gocv 或 rpicam")
	rpicamWidth := flag.Int("rpicam-width", capture.DefaultRpicamWidth, "rpicam 输出宽度（须为 64 的倍数）")
	rpicamHeight := flag.Int("rpicam-height", capture.DefaultRpicamHeight, "rpicam 输出高度（正偶数）")
	rpicamFPS := flag.Float64("rpicam-fps", capture.DefaultRpicamFPS, "rpicam 采集帧率")
	rpicamArgs := flag.String("rpicam-args", "", "透传给 rpicam-vid 的额外硬件 ISP 参数")
	rotateDeg := flag.Int("rotate", 0, "画面顺时针旋转角度：0 / 90 / 180 / 270（rpicam 未显式指定时默认硬件 180°）")
	detectorKind := flag.String("detector", "auto", "检测器：auto / yolo / ultraface / yunet / scrfd / yolo26pose")
	modelPath := flag.String("model", "vision/models/yolo/yolov8n-320.onnx", "ONNX 模型路径（stream 模式可留空 \"\"）")
	ortLib := flag.String("ort", detect.DefaultORTLib(), "libonnxruntime 路径")
	trackMode := flag.String("track-mode", "gimbal", "视觉跟踪模式：chassis / gimbal / cascade")
	yawSign := flag.Float64("yaw-sign", 1, "水平云台方向符号：+1 或 -1")
	pitchSign := flag.Float64("pitch-sign", 1, "俯仰云台方向符号：+1 或 -1")
	maxThrottle := flag.Int("max-throttle", -1, "覆盖跟随最大油门 [0,100]（<0 使用默认值）")
	minScore := flag.Float64("min-score", -1, "覆盖最低检测分数 (0,1]（<0 使用默认值）")
	forwardPitch := flag.Int("forward-pitch", -1, "覆盖前视俯仰角 [0,180]（<0 使用默认 75°）")
	gesturePause := flag.Bool("gesture-pause", false, "启用 17 点举手暂停（默认关闭）")
	reacquireTurn := flag.Bool("reacquire-turn", false, "REACQUIRE 期间允许车体限幅原地转向（默认关闭）")
	flag.Parse()

	initMode, err := resolveVisionMode(*vision, *visionMode)
	if err != nil {
		return err
	}
	camBackend, err := capture.NormalizeBackend(*cameraBackend)
	if err != nil {
		return err
	}
	var modelExplicit, rotateExplicit bool
	flag.Visit(func(f *flag.Flag) {
		switch f.Name {
		case "model":
			modelExplicit = true
		case "rotate":
			rotateExplicit = true
		}
	})

	ep, err := transport.ParseEndpoint(*port)
	if err != nil {
		return fmt.Errorf("car-agent: invalid -port %q: %w", *port, err)
	}
	if ep.Kind != transport.EndpointSerial {
		return fmt.Errorf("car-agent: -port must be a local serial device, got %q", *port)
	}
	if (*yawSign != 1 && *yawSign != -1) || (*pitchSign != 1 && *pitchSign != -1) {
		return errors.New("car-agent: -yaw-sign and -pitch-sign must be +1 or -1")
	}

	vcfg := visionConfig{
		VisionMode:     initMode,
		ModelExplicit:  modelExplicit,
		RotateExplicit: rotateExplicit,
		Camera:         *camera,
		CameraBackend:  camBackend,
		RpicamWidth:    *rpicamWidth,
		RpicamHeight:   *rpicamHeight,
		RpicamFPS:      *rpicamFPS,
		RpicamArgs:     *rpicamArgs,
		RotateDeg:      *rotateDeg,
		DetectorKind:   *detectorKind,
		ModelPath:      *modelPath,
		ORTLib:         *ortLib,
		TrackMode:      *trackMode,
		YawSign:        *yawSign,
		PitchSign:      *pitchSign,
		MaxThrottle:    *maxThrottle,
		MinScore:       *minScore,
		ForwardPitch:   *forwardPitch,
		GesturePause:   *gesturePause,
		ReacquireTurn:  *reacquireTurn,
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

	hasDet := vr != nil && vr.HasDetector()
	if hub.LocalUDPAddr() != "" {
		fmt.Printf("car-agent: stm32=%s @ %d | udp=%s | vision_mode=%s | detector=%v | owner=%s\n",
			*port, *baud, hub.LocalUDPAddr(), hub.VisionMode(), hasDet, hub.Owner())
	} else {
		fmt.Printf("car-agent: standalone | stm32=%s @ %d | vision_mode=%s | detector=%v | owner=%s\n",
			*port, *baud, hub.VisionMode(), hasDet, hub.Owner())
	}

	return runSession(ctx, hub, vr)
}
