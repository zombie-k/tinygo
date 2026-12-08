//go:build ort

// Command preview 是视觉跟踪实时可视化调试工具。
// 组装检测插件（vision/detect）、旋转工具（vision/capture）、纯控制律（vision/follow）、
// 可选 3D 桥接服务（vision/follow/bridge），以及可选 STM32 串口链路（-port，经 pkg/transport）。
// 默认不打开串口（纯预览）；传入 -port /dev/ttyUSB0 后可在实时预览的同时驱动真车云台与底盘。
//
// 快捷键：
//
//	q / ESC  退出（连接串口时自动停车回中）
//	Space/p  暂停 / 继续（暂停时底盘速度置零、云台保持当前角）
//	r        重置 Tracker 状态（俯仰/水平回 90°、清目标锁存与滤波器）
//	s        保存当前带决策叠加层的截图（PNG）
package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"os"
	"os/signal"
	"path/filepath"
	"runtime"
	"syscall"
	"time"

	"github.com/zombie-k/tinygo/pkg/transport"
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
	pitchSign := flag.Float64("pitch-sign", 1, "俯仰云台舵机方向符号：+1 或 -1")
	yawKp := flag.Float64("yaw-kp", -1, "覆盖水平云台角速度 P 增益（°/s）；<0 用默认值")
	yawKd := flag.Float64("yaw-kd", -1, "覆盖水平云台微分阻尼 Kd（°）；<0 用默认值")
	pitchKp := flag.Float64("pitch-kp", -1, "覆盖俯仰云台角速度 P 增益（°/s）；<0 用默认值")
	pitchKd := flag.Float64("pitch-kd", -1, "覆盖俯仰云台微分阻尼 Kd（°）；<0 用默认值")
	port := flag.String("port", "", "可选 STM32 串口或中继（如 /dev/ttyUSB0 或 udp://<pi>:9000）；留空则纯预览不发控制")
	udpStream := flag.String("udp", "", "远程拉流模式（如 udp://<pi-ip>:9000）：不打开本机相机与模型，直接渲染树莓派 car-agent 推送的 Meta+JPEG")
	baud := flag.Int("baud", 115200, "STM32 串口波特率（配合 -port 使用）")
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
	if *pitchSign != 1 && *pitchSign != -1 {
		fmt.Fprintln(os.Stderr, "pitch-sign must be 1 or -1")
		os.Exit(2)
	}

	var bridgeSrv *bridge.Server
	if *wsAddr != "" {
		bridgeSrv = bridge.NewServer(*simHTML)
		actualAddr, err := bridgeSrv.Start(*wsAddr)
		if err != nil {
			fmt.Fprintf(os.Stderr, "preview: start bridge on %s: %v\n", *wsAddr, err)
			os.Exit(1)
		}
		defer bridgeSrv.Close()
		fmt.Printf("preview: 3D bridge listening on http://%s (WS: /ws, SSE: /events, JSON: /state)\n", actualAddr)
	}

	if *udpStream != "" {
		if err := runRemoteUDP(*udpStream, *headless, *saveDir, bridgeSrv); err != nil {
			fmt.Fprintf(os.Stderr, "preview: %v\n", err)
			os.Exit(1)
		}
		return
	}

	det, err := detect.Open(kind, *modelPath, *ortLib)
	if err != nil {
		fmt.Fprintf(os.Stderr, "preview: load detector: %v\n", err)
		os.Exit(1)
	}
	defer det.Close()
	fmt.Printf("preview: loaded detector=%s target=%s mode=%s model=%s\n", det.Name(), det.Target(), mode, *modelPath)

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	// 离线视频走同步逐帧读取（便于暂停/复现）；实时摄像头走三缓冲 FrameSlot 独立采集协程以消除帧队列延迟。
	var videoCap *gocv.VideoCapture
	var frames capture.FrameSlot
	var camErr chan error
	if *video != "" {
		c, err := gocv.OpenVideoCapture(*video)
		if err != nil {
			fmt.Fprintf(os.Stderr, "preview: open video %s: %v\n", *video, err)
			os.Exit(1)
		}
		videoCap = c
		defer videoCap.Close()
	} else {
		camErr = make(chan error, 1)
		go func() {
			err := capture.CaptureLatestWithRotate(ctx, *camera, rot, &frames)
			if errors.Is(err, context.Canceled) {
				err = nil
			}
			camErr <- err
		}()
		defer func() {
			stop()
			if camErr != nil {
				if err := <-camErr; err != nil {
					fmt.Fprintf(os.Stderr, "preview: camera stopped: %v\n", err)
				}
			}
		}()
	}

	var win *gocv.Window
	if !*headless {
		title := "Follow Vision Preview (No Serial)"
		if *port != "" {
			title = fmt.Sprintf("Follow Vision Preview (%s)", *port)
		}
		win = gocv.NewWindow(title)
		defer win.Close()
		win.ResizeWindow(1080, 768)
	}

	videoFrame := gocv.NewMat()
	defer videoFrame.Close()
	rotated := gocv.NewMat()
	defer rotated.Close()
	var liveDisplay gocv.Mat
	hasLiveDisplay := false
	defer func() {
		if hasLiveDisplay {
			_ = liveDisplay.Close()
		}
	}()
	displayFrame := videoFrame

	var latest capture.Slot[follow.Command]
	var linkErr chan error
	if *port != "" {
		conn, err := transport.Open(*port, *baud, 500*time.Millisecond)
		if err != nil {
			fmt.Fprintf(os.Stderr, "preview: open serial %s: %v\n", *port, err)
			os.Exit(1)
		}
		linkErr = make(chan error, 1)
		go func() {
			err := runSerialLink(ctx, conn, &latest)
			if errors.Is(err, context.Canceled) {
				err = nil
			}
			linkErr <- err
		}()
		defer func() {
			stop()
			if linkErr != nil {
				if err := <-linkErr; err != nil {
					fmt.Fprintf(os.Stderr, "preview: serial link stopped: %v\n", err)
				}
			}
			_ = conn.Close()
		}()
		fmt.Printf("preview: serial link enabled on %s @ %d\n", *port, *baud)
	}

	var tr *follow.Tracker
	var params follow.Params
	var frameW, frameH int
	var raw detect.RawFrame
	var lastSeq uint64
	var lastCmd follow.Command
	paused := false
	snapCount := 0
	lastTick := time.Now()
	lastFrameAt := time.Time{}
	lastStaleUpdate := time.Time{}
	videoBase := time.Now()
	fps := 0.0

	for ctx.Err() == nil {
		if linkErr != nil {
			select {
			case err := <-linkErr:
				linkErr = nil
				if err != nil {
					fmt.Fprintf(os.Stderr, "preview: serial link error: %v\n", err)
				}
				return
			default:
			}
		}
		if camErr != nil {
			select {
			case err := <-camErr:
				camErr = nil
				if err != nil {
					fmt.Fprintf(os.Stderr, "preview: camera error: %v\n", err)
				}
				return
			default:
			}
		}

		gotFrame := false
		if !paused {
			if videoCap != nil {
				if !videoCap.Read(&videoFrame) || videoFrame.Empty() {
					fmt.Println("preview: video finished")
					break
				}
				view, err := capture.RotateMat(videoFrame, &rotated, rot)
				if err != nil {
					fmt.Fprintf(os.Stderr, "preview: rotate error: %v\n", err)
					break
				}
				displayFrame = view
				if !capture.CopyMatIntoFrame(displayFrame, &raw) {
					continue
				}
				gotFrame = true
			} else {
				f, seq, ok := frames.Acquire(lastSeq)
				if ok {
					lastSeq = seq
					raw = f
					gotFrame = true
				} else {
					now := time.Now()
					if linkErr != nil && tr != nil && !lastFrameAt.IsZero() && now.Sub(lastFrameAt) >= 300*time.Millisecond &&
						(lastStaleUpdate.IsZero() || now.Sub(lastStaleUpdate) >= 100*time.Millisecond) {
						lastStaleUpdate = now
						lastCmd = tr.Update(now, nil)
						latest.Store(lastCmd)
					}
				}
			}
		}

		if gotFrame {
			t0 := time.Now()
			boxes, err := det.DetectBGR(raw)
			inferMs := float64(time.Since(t0).Microseconds()) / 1000.0
			if err != nil {
				fmt.Fprintf(os.Stderr, "preview: detect error: %v\n", err)
				break
			}

			if tr == nil || frameW != raw.W || frameH != raw.H {
				frameW, frameH = raw.W, raw.H
				params = follow.DefaultParamsForTarget(det.Target(), float64(frameW), float64(frameH))
				params.ApplyTrackMode(mode)
				params.YawSign = *yawSign
				params.PitchSign = *pitchSign
				if *yawKp >= 0 {
					params.YawGain = *yawKp
				}
				if *yawKd >= 0 {
					params.YawKd = *yawKd
				}
				if *pitchKp >= 0 {
					params.PitchGain = *pitchKp
				}
				if *pitchKd >= 0 {
					params.PitchKd = *pitchKd
				}
				tr = follow.NewTracker(params)
			}

			wallNow := time.Now()
			lastFrameAt = wallNow
			lastStaleUpdate = time.Time{}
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
			if videoCap != nil {
				if posMs := videoCap.Get(gocv.VideoCapturePosMsec); posMs > 0 {
					trackNow = videoBase.Add(time.Duration(posMs * float64(time.Millisecond)))
				}
			}

			cmd, dec := tr.UpdateDebug(trackNow, boxes)
			lastCmd = cmd
			if linkErr != nil {
				latest.Store(cmd)
			}
			if bridgeSrv != nil {
				bridgeSrv.Publish(bridge.MakeFrame(trackNow, params, boxes, cmd, dec, fps, inferMs))
			}

			if *headless {
				fmt.Printf("[%s/%s] det=%s boxes=%d sel=%d lock=%v thr=%d turn=%d pitch=%d yaw=%d(off=%+.1f) d_box=%.0fmm d_pit=%.0fmm infer=%.1fms fps=%.1f\n",
					dec.State, dec.Mode, det.Name(), len(boxes), dec.SelectedIndex, dec.TrackLocked,
					cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Yaw, dec.YawOffsetDeg, dec.BoxDistMM, dec.PitchDistMM, inferMs, fps)
			} else {
				if videoCap == nil {
					matType := gocv.MatTypeCV8UC3
					if raw.Ch == 4 {
						matType = gocv.MatTypeCV8UC4
					}
					m, err := gocv.NewMatFromBytes(raw.H, raw.W, matType, raw.Pix)
					if err != nil {
						fmt.Fprintf(os.Stderr, "preview: mat convert error: %v\n", err)
						break
					}
					cloned := m.Clone()
					_ = m.Close()
					if hasLiveDisplay {
						_ = liveDisplay.Close()
					}
					liveDisplay = cloned
					hasLiveDisplay = true
					displayFrame = liveDisplay
				}
				drawDecisionOverlay(&displayFrame, det.Name(), params, boxes, cmd, dec, fps, inferMs)
				win.IMShow(displayFrame)
			}
		}

		if win != nil {
			waitMs := 1
			if !gotFrame {
				waitMs = 5
			}
			key := win.WaitKey(waitMs)
			switch key {
			case 'q', 'Q', 27:
				return
			case ' ', 'p', 'P':
				paused = !paused
				if paused && linkErr != nil {
					holdCmd := lastCmd
					holdCmd.Throttle = 0
					holdCmd.Turn = 0
					latest.Store(holdCmd)
				}
			case 'r', 'R':
				if frameW > 0 && frameH > 0 {
					tr = follow.NewTracker(params)
					fwdYaw := params.ForwardYaw
					if fwdYaw == 0 {
						fwdYaw = 90
					}
					lastCmd = follow.Command{
						Pitch:    params.ForwardPitch,
						PitchSet: true,
						Yaw:      fwdYaw,
						YawSet:   params.YawEnabled,
					}
					if linkErr != nil {
						latest.Store(lastCmd)
					}
					fmt.Println("preview: tracker reset")
				}
			case 's', 'S':
				if hasLiveDisplay || (videoCap != nil && !displayFrame.Empty()) {
					snapCount++
					out := filepath.Join(*saveDir, fmt.Sprintf("follow_preview_%03d.png", snapCount))
					if gocv.IMWrite(out, displayFrame) {
						fmt.Printf("preview: saved %s\n", out)
					}
				}
			}
		} else if !gotFrame {
			time.Sleep(5 * time.Millisecond)
		}
	}
}
