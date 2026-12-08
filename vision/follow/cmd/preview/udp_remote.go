//go:build ort

package main

import (
	"context"
	"fmt"
	"os"
	"os/signal"
	"path/filepath"
	"syscall"
	"time"

	"github.com/zombie-k/tinygo/pkg/relay"
	"github.com/zombie-k/tinygo/pkg/transport"
	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/follow"
	"github.com/zombie-k/tinygo/vision/follow/bridge"
	"gocv.io/x/gocv"
)

// runRemoteUDP 连接到树莓派 car-agent（udp://<pi-ip>:9000），零本地相机/模型加载：
// 接收同步 MEDIA_FRAME（Meta + JPEG），在 PC 上用与本地预览完全一致的 drawDecisionOverlay 渲染，
// 并支持按 r 复位跟踪器、按 Space 在 vision/pc 间切换控制权、按 s 截图、按 q/ESC 退出。
func runRemoteUDP(udpAddr string, headless bool, saveDir string, bridgeSrv *bridge.Server) error {
	conn, err := transport.Open(udpAddr, 115200, time.Second)
	if err != nil {
		return fmt.Errorf("open %s: %w", udpAddr, err)
	}
	defer conn.Close()
	if !conn.IsUDP() {
		return fmt.Errorf("-udp requires udp://host:port, got %q", udpAddr)
	}

	var latest capture.Slot[relay.MediaFrame]
	conn.SetMediaHandler(func(mf relay.MediaFrame) {
		latest.Store(mf)
	})

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	// 后台持续 Poll 以驱动 udpPort 读循环（退出前等待协程结束再 Close，避免并发关闭竞态）
	pollCtx, pollCancel := context.WithCancel(ctx)
	pollDone := make(chan struct{})
	go func() {
		defer close(pollDone)
		for pollCtx.Err() == nil {
			_, _, _ = conn.Poll(20 * time.Millisecond)
		}
	}()
	defer func() {
		pollCancel()
		<-pollDone
	}()

	var win *gocv.Window
	if !headless {
		win = gocv.NewWindow(fmt.Sprintf("Follow Remote Preview (%s)", udpAddr))
		defer win.Close()
	}

	fmt.Printf("preview: remote UDP stream subscribed to %s (q=quit, r=reset, Space=toggle owner, s=snap)\n", udpAddr)

	var lastSeq uint64
	var curOwner relay.Owner = relay.OwnerVision
	var lastMat gocv.Mat
	hasLastMat := false
	defer func() {
		if hasLastMat {
			_ = lastMat.Close()
		}
	}()
	snapCount := 0

	for ctx.Err() == nil {
		mf, seq, ok := latest.LoadSeq()
		gotFrame := ok && seq != lastSeq
		if gotFrame {
			lastSeq = seq
			curOwner = mf.Meta.Owner
			detName, params, boxes, cmd, dec, fps, inferMs := mediaToOverlayInputs(mf.Meta)

			if bridgeSrv != nil && mf.Meta.Vision != nil {
				bridgeSrv.Publish(bridge.MakeFrame(
					time.UnixMilli(mf.Meta.TimestampMs),
					params, boxes, cmd, dec, fps, inferMs,
				))
			}

			if headless {
				fmt.Printf("[REMOTE owner=%s %s/%s] det=%s boxes=%d thr=%d turn=%d pitch=%d yaw=%d fps=%.1f infer=%.1fms\n",
					mf.Meta.Owner, dec.State, dec.Mode, detName, len(boxes),
					cmd.Throttle, cmd.Turn, cmd.Pitch, cmd.Yaw, fps, inferMs)
			} else if len(mf.JPEG) > 0 {
				img, err := gocv.IMDecode(mf.JPEG, gocv.IMReadColor)
				if err == nil {
					if img.Empty() {
						_ = img.Close()
					} else {
						drawDecisionOverlay(&img, detName, params, boxes, cmd, dec, fps, inferMs)
						win.IMShow(img)
						if hasLastMat {
							_ = lastMat.Close()
						}
						lastMat = img
						hasLastMat = true
					}
				}
			}
		}

		if win != nil {
			key := win.WaitKey(5)
			switch key {
			case 'q', 'Q', 27:
				return nil
			case 'r', 'R':
				_ = conn.SendAgentCmd(relay.AgentCmd{Op: relay.OpResetTracker})
				fmt.Println("preview: sent remote reset_tracker")
			case ' ':
				next := relay.OwnerPC
				if curOwner == relay.OwnerPC {
					next = relay.OwnerVision
				}
				_ = conn.SendAgentCmd(relay.AgentCmd{Op: relay.OpSetOwner, Owner: next})
				fmt.Printf("preview: requested remote owner=%s\n", next)
			case 's', 'S':
				if hasLastMat {
					snapCount++
					out := filepath.Join(saveDir, fmt.Sprintf("follow_remote_%03d.png", snapCount))
					if gocv.IMWrite(out, lastMat) {
						fmt.Printf("preview: saved %s\n", out)
					}
				}
			}
		} else if !gotFrame {
			time.Sleep(10 * time.Millisecond)
		}
	}
	return nil
}

func mediaToOverlayInputs(m relay.FrameMeta) (
	detName string,
	p follow.Params,
	boxes []follow.Box,
	cmd follow.Command,
	dec follow.Decision,
	fps, inferMs float64,
) {
	if m.Vision == nil {
		p = follow.DefaultParams(640, 480)
		return "none", p, nil, follow.Command{PitchSet: true, Pitch: 90, Yaw: 90}, follow.Decision{State: "IDLE"}, 0, 0
	}
	v := m.Vision
	cmd = follow.Command{
		Throttle: v.TargetThrottle,
		Turn:     v.TargetTurn,
		PitchSet: true,
		Pitch:    v.TargetPitch,
		YawSet:   v.TargetYawSet,
		Yaw:      v.TargetYaw,
		Seen:     v.HasSelected,
	}
	detName = v.Detector
	p = follow.DefaultParams(float64(v.FrameW), float64(v.FrameH))
	if tm, err := follow.NormalizeTrackMode(v.TrackMode); err == nil {
		p.ApplyTrackMode(tm)
	}
	if v.Deadzone > 0 {
		p.Deadzone = v.Deadzone
		p.GimbalDeadzone = v.Deadzone
	}
	if v.VertDeadzone > 0 {
		p.VertDeadzone = v.VertDeadzone
	}
	boxes = make([]follow.Box, len(v.Boxes))
	for i, b := range v.Boxes {
		boxes[i] = follow.Box{X: b.X, Y: b.Y, W: b.W, H: b.H, Score: b.Score}
	}
	dec = follow.Decision{
		State:         v.State,
		Mode:          p.TrackMode(),
		HasSelected:   v.HasSelected,
		SelectedIndex: v.SelectedIndex,
		RawSelected:   follow.Box{X: v.RawBox.X, Y: v.RawBox.Y, W: v.RawBox.W, H: v.RawBox.H, Score: v.RawBox.Score},
		Selected:      follow.Box{X: v.SelectedBox.X, Y: v.SelectedBox.Y, W: v.SelectedBox.W, H: v.SelectedBox.H, Score: v.SelectedBox.Score},
		TrackLocked:   v.TrackLocked,
		HorizErr:      v.HorizErr,
		VertErr:       v.VertErr,
		BoxDistMM:     v.BoxDistMM,
		PitchDistMM:   v.PitchDistMM,
		YawOffsetDeg:  v.YawOffsetDeg,
	}
	if v.FrameH > 0 {
		dec.HeightRatio = v.SelectedBox.H / float64(v.FrameH)
	}
	return detName, p, boxes, cmd, dec, v.FPS, v.InferMs
}
