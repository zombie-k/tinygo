//go:build ort

// Command follow-preview 是 Ubuntu PC 端的视觉跟踪实时可视化调试工具（零串口依赖）。
// 组装检测插件（vision/detect）、旋转工具（vision/capture）、纯控制律（vision/follow）
// 与可选 3D 桥接服务（vision/follow/bridge）。
//
// 快捷键：
//
//	q / ESC  退出
//	Space/p  暂停 / 继续
//	r        重置 Tracker 状态（俯仰/水平回 90°、清目标锁存与滤波器）
//	s        保存当前带决策叠加层的截图（PNG）
package main

import (
	"context"
	"flag"
	"fmt"
	"os"
	"os/signal"
	"path/filepath"
	"runtime"
	"strconv"
	"syscall"
	"time"

	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/detect"
	_ "github.com/zombie-k/tinygo/vision/detect/ultraface"
	_ "github.com/zombie-k/tinygo/vision/detect/yolo"
	"github.com/zombie-k/tinygo/vision/follow"
	"github.com/zombie-k/tinygo/vision/follow/bridge"
	"gocv.io/x/gocv"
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
	camera := flag.String("camera", "0", "摄像头设备号（如 0）或 GStreamer 管道")
	video := flag.String("video", "", "离线视频文件路径（设置后优先于 -camera，适合复现调参）")
	rotateDeg := flag.Int("rotate", 0, "画面顺时针旋转角度：0 / 90 / 180 / 270（摄像头倒装填 180）")
	detectorKind := flag.String("detector", "auto", "检测器插件：auto（按 ONNX 形状自动识别）/ yolo / ultraface")
	modelPath := flag.String("model", "vision/models/yolo/yolov8n-320.onnx", "ONNX 模型路径（如 vision/models/yolo/yolov8n-320.onnx 或 vision/models/ultraface/version-RFB-320.onnx）")
	ortLib := flag.String("ort", defaultORT(), "libonnxruntime.so 路径")
	trackModeFlag := flag.String("track-mode", "chassis", "跟踪模式：chassis（单轴俯仰+底盘直追）/ gimbal（纯二维云台，底盘静止）/ cascade（二维云台内环+底盘串级外环）")
	yawSign := flag.Float64("yaw-sign", 1, "水平云台舵机方向符号：+1 或 -1")
	saveDir := flag.String("save-dir", ".", "按 s 保存决策截图的输出目录")
	headless := flag.Bool("headless", false, "无窗口模式：只向终端打印逐帧决策日志")
	wsAddr := flag.String("ws", "", "实时桥接监听地址（如 :8765），同时提供 /ws (WebSocket)、/events (SSE)、/state 与 3D 仿真页面")
	simHTML := flag.String("sim-html", "vision/sim/sim3d.html", "桥接服务根路径托管的 3D 仿真 HTML 路径")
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

	var bridgeSrv *bridge.Server
	if *wsAddr != "" {
		bridgeSrv = bridge.NewServer(*simHTML)
		actualAddr, err := bridgeSrv.Start(*wsAddr)
		if err != nil {
			fmt.Fprintf(os.Stderr, "follow-preview: start bridge on %s: %v\n", *wsAddr, err)
			os.Exit(1)
		}
		defer bridgeSrv.Close()
		fmt.Printf("follow-preview: 3D bridge listening on http://%s (WS: /ws, SSE: /events, JSON: /state)\n", actualAddr)
	}

	det, err := detect.Open(kind, *modelPath, *ortLib)
	if err != nil {
		fmt.Fprintf(os.Stderr, "follow-preview: load detector: %v\n", err)
		os.Exit(1)
	}
	defer det.Close()
	fmt.Printf("follow-preview: loaded detector=%s target=%s mode=%s model=%s\n", det.Name(), det.Target(), mode, *modelPath)

	var src interface{} = *camera
	if *video != "" {
		src = *video
	} else if n, err := strconv.Atoi(*camera); err == nil {
		src = n
	}

	cap, err := gocv.OpenVideoCapture(src)
	if err != nil {
		fmt.Fprintf(os.Stderr, "follow-preview: open source %v: %v\n", src, err)
		os.Exit(1)
	}
	defer cap.Close()

	var win *gocv.Window
	if !*headless {
		win = gocv.NewWindow("Follow Vision Preview (No Serial)")
		defer win.Close()
	}

	frame := gocv.NewMat()
	defer frame.Close()
	rotated := gocv.NewMat()
	defer rotated.Close()
	displayFrame := frame

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	var tr *follow.Tracker
	var params follow.Params
	var frameW, frameH int
	var raw detect.RawFrame
	paused := false
	snapCount := 0
	lastTick := time.Now()
	videoBase := time.Now()
	fps := 0.0

	for ctx.Err() == nil {
		if !paused {
			if !cap.Read(&frame) || frame.Empty() {
				if *video != "" {
					fmt.Println("follow-preview: video finished")
					break
				}
				time.Sleep(15 * time.Millisecond)
				continue
			}

			view, err := capture.RotateMat(frame, &rotated, rot)
			if err != nil {
				fmt.Fprintf(os.Stderr, "follow-preview: rotate error: %v\n", err)
				break
			}
			displayFrame = view

			if !capture.CopyMatIntoFrame(displayFrame, &raw) {
				continue
			}

			t0 := time.Now()
			boxes, err := det.DetectBGR(raw)
			inferMs := float64(time.Since(t0).Microseconds()) / 1000.0
			if err != nil {
				fmt.Fprintf(os.Stderr, "follow-preview: detect error: %v\n", err)
				break
			}

			if tr == nil || frameW != raw.W || frameH != raw.H {
				frameW, frameH = raw.W, raw.H
				params = follow.DefaultParamsForTarget(det.Target(), float64(frameW), float64(frameH))
				params.ApplyTrackMode(mode)
				params.YawSign = *yawSign
				tr = follow.NewTracker(params)
			}

			wallNow := time.Now()
			dt := wallNow.Sub(lastTick).Seconds()
			lastTick = wallNow
			if dt > 0 {
				inst := 1.0 / dt
				if fps == 0 {
					fps = inst
				} else {
					fps = 0.85*fps + 0.15*inst
				}
			}

			trackNow := wallNow
			if *video != "" {
				if posMs := cap.Get(gocv.VideoCapturePosMsec); posMs > 0 {
					trackNow = videoBase.Add(time.Duration(posMs * float64(time.Millisecond)))
				}
			}

			cmd, dec := tr.UpdateDebug(trackNow, boxes)
			if bridgeSrv != nil {
				bridgeSrv.Publish(bridge.MakeFrame(trackNow, params, boxes, cmd, dec, fps, inferMs))
			}

			if *headless {
				fmt.Printf("[%s/%s] det=%s boxes=%d sel=%d lock=%v thr=%d turn=%d pitch=%d yaw=%d(off=%+.1f) d_box=%.0fmm d_pit=%.0fmm infer=%.1fms fps=%.1f\n",
					dec.State, dec.Mode, det.Name(), len(boxes), dec.SelectedIndex, dec.TrackLocked,
					cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Yaw, dec.YawOffsetDeg, dec.BoxDistMM, dec.PitchDistMM, inferMs, fps)
			} else {
				drawDecisionOverlay(&displayFrame, det.Name(), params, boxes, cmd, dec, fps, inferMs)
				win.IMShow(displayFrame)
			}
		}

		if win != nil {
			key := win.WaitKey(1)
			switch key {
			case 'q', 'Q', 27:
				return
			case ' ', 'p', 'P':
				paused = !paused
			case 'r', 'R':
				if frameW > 0 && frameH > 0 {
					tr = follow.NewTracker(params)
					fmt.Println("follow-preview: tracker reset")
				}
			case 's', 'S':
				snapCount++
				out := filepath.Join(*saveDir, fmt.Sprintf("follow_preview_%03d.png", snapCount))
				if gocv.IMWrite(out, displayFrame) {
					fmt.Printf("follow-preview: saved %s\n", out)
				}
			}
		}
	}
}
