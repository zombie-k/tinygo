//go:build ort

// Command follow-preview 是 Ubuntu PC 端的视觉跟踪实时可视化调试工具。
//
// 它复用与树莓派完全一致的 YOLOv8n 检测器（Detector.DetectBGR）和跟踪控制律
// （Tracker.UpdateDebug），但不打开串口、不向 STM32 发送任何控制指令，专门用于：
//   - 在 Ubuntu 桌面实时观看摄像头或视频文件回放中的人框检测与目标选择；
//   - 高亮展示最终选中的目标框、图像中心与死区、目标中心误差连线；
//   - 实时渲染油门、转向、云台俯仰角、针孔估距 vs 俯仰估距、IoU 锁存与否决状态；
//   - 可选通过 -ws :8765 实时向 3D 仿真器（sim3d.html / sim3d.py）推送检测框与控制决策。
//
// 快捷键：
//   q / ESC  退出
//   Space/p  暂停 / 继续
//   r        重置 Tracker 状态（俯仰回 90°、清目标锁存）
//   s        保存当前带决策叠加层的截图（PNG）
package main

import (
	"flag"
	"fmt"
	"os"
	"path/filepath"
	"runtime"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/vision/follow"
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
	modelPath := flag.String("model", "vision/follow/models/yolov8n-320.onnx", "YOLOv8n ONNX 模型路径（输入 320）")
	ortLib := flag.String("ort", defaultORT(), "libonnxruntime.so 路径")
	saveDir := flag.String("save-dir", ".", "按 s 保存决策截图的输出目录")
	headless := flag.Bool("headless", false, "无窗口模式：只向终端打印逐帧决策日志")
	wsAddr := flag.String("ws", "", "实时桥接监听地址（如 :8765），同时提供 /ws (WebSocket)、/events (SSE)、/state 与 3D 仿真页面")
	simHTML := flag.String("sim-html", "vision/sim/sim3d.html", "桥接服务根路径托管的 3D 仿真 HTML 路径")
	flag.Parse()

	var bridge *follow.BridgeServer
	if *wsAddr != "" {
		bridge = follow.NewBridgeServer(*simHTML)
		actualAddr, err := bridge.Start(*wsAddr)
		if err != nil {
			fmt.Fprintf(os.Stderr, "follow-preview: start bridge on %s: %v\n", *wsAddr, err)
			os.Exit(1)
		}
		defer bridge.Close()
		fmt.Printf("follow-preview: 3D bridge listening on http://%s (WS: /ws, SSE: /events, JSON: /state)\n", actualAddr)
	}

	det, err := follow.NewDetector(*modelPath, *ortLib)
	if err != nil {
		fmt.Fprintf(os.Stderr, "follow-preview: load detector: %v\n", err)
		os.Exit(1)
	}
	defer det.Close()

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

	var tr *follow.Tracker
	var params follow.Params
	var frameW, frameH int
	var rawBuf []byte
	paused := false
	snapCount := 0
	lastTick := time.Now()
	fps := 0.0

	for {
		if !paused {
			if !cap.Read(&frame) || frame.Empty() {
				if *video != "" {
					fmt.Println("follow-preview: video finished")
					break
				}
				time.Sleep(15 * time.Millisecond)
				continue
			}

			raw, ok := matToRawFrame(frame, &rawBuf)
			if !ok {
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
				params = follow.DefaultParams(float64(frameW), float64(frameH))
				tr = follow.NewTracker(params)
			}

			now := time.Now()
			dt := now.Sub(lastTick).Seconds()
			lastTick = now
			if dt > 0 {
				inst := 1.0 / dt
				if fps == 0 {
					fps = inst
				} else {
					fps = 0.85*fps + 0.15*inst
				}
			}

			cmd, dec := tr.UpdateDebug(now, boxes)
			if bridge != nil {
				bridge.Publish(follow.MakeBridgeFrame(now, params, boxes, cmd, dec, fps, inferMs))
			}

			if *headless {
				fmt.Printf("[%s] boxes=%d sel=%d lock=%v thr=%d turn=%d pitch=%d d_box=%.0fmm d_pit=%.0fmm infer=%.1fms fps=%.1f\n",
					dec.State, len(boxes), dec.SelectedIndex, dec.TrackLocked,
					cmd.Throttle, cmd.Turn, cmd.Pitch, dec.BoxDistMM, dec.PitchDistMM, inferMs, fps)
			} else {
				drawDecisionOverlay(&frame, params, boxes, cmd, dec, fps, inferMs)
				win.IMShow(frame)
			}
		}

		if win != nil {
			key := win.WaitKey(1)
			switch key {
			case 'q', 'Q', 27: // ESC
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
				if gocv.IMWrite(out, frame) {
					fmt.Printf("follow-preview: saved %s\n", out)
				}
			}
		}
	}
}

// matToRawFrame 将 OpenCV Mat 转为连续 BGR RawFrame，复用切片避免每帧分配。
func matToRawFrame(m gocv.Mat, buf *[]byte) (follow.RawFrame, bool) {
	w, h, ch := m.Cols(), m.Rows(), m.Channels()
	if w <= 0 || h <= 0 || ch < 3 {
		return follow.RawFrame{}, false
	}
	data, err := m.DataPtrUint8()
	if err != nil {
		return follow.RawFrame{}, false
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
	return follow.RawFrame{
		W:      w,
		H:      h,
		Stride: rowBytes,
		Ch:     ch,
		Pix:    pix,
	}, true
}
