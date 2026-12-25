//go:build ort

package main

import (
	"context"
	"errors"
	"fmt"
	"math"
	"os"
	"strings"
	"sync"
	"time"

	"github.com/zombie-k/tinygo/pkg/relay"
	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/detect"
	_ "github.com/zombie-k/tinygo/vision/detect/scrfd"
	_ "github.com/zombie-k/tinygo/vision/detect/ultraface"
	_ "github.com/zombie-k/tinygo/vision/detect/yolo"
	_ "github.com/zombie-k/tinygo/vision/detect/yolo26pose"
	_ "github.com/zombie-k/tinygo/vision/detect/yunet"
	"github.com/zombie-k/tinygo/vision/follow"
)

type visionPlugin struct {
	mu           sync.Mutex
	params       follow.Params
	tr           *follow.Tracker
	mode         follow.TrackMode
	det          detect.Detector
	closeOnce    sync.Once
	camera       string
	camBackend   string
	rpicamOpts   capture.RpicamOptions
	rot          int
	detectorName string
	resetPending bool
}

func (v *visionPlugin) Close() error {
	var err error
	v.closeOnce.Do(func() {
		if v.det != nil {
			err = v.det.Close()
		}
	})
	return err
}

func (v *visionPlugin) HasDetector() bool { return v.det != nil }

func (v *visionPlugin) Status() (string, float64, float64, float64, float64) {
	v.mu.Lock()
	defer v.mu.Unlock()
	return string(v.mode), v.params.YawGain, v.params.YawKd, v.params.PitchGain, v.params.PitchKd
}

func validateGain(name string, p *float64) error {
	if p == nil {
		return nil
	}
	v := *p
	if math.IsNaN(v) || math.IsInf(v, 0) || v < 0 || v > 500 {
		return fmt.Errorf("invalid %s: %v (want finite [0, 500])", name, v)
	}
	return nil
}

func (v *visionPlugin) ApplyTuning(cmd relay.AgentCmd) error {
	if v.det == nil {
		return errors.New("detector not loaded (start agent with -model)")
	}
	if err := validateGain("yaw_kp", cmd.YawKp); err != nil {
		return err
	}
	if err := validateGain("yaw_kd", cmd.YawKd); err != nil {
		return err
	}
	if err := validateGain("pitch_kp", cmd.PitchKp); err != nil {
		return err
	}
	if err := validateGain("pitch_kd", cmd.PitchKd); err != nil {
		return err
	}
	var nextMode follow.TrackMode
	if cmd.TrackMode != "" {
		var err error
		nextMode, err = follow.NormalizeTrackMode(cmd.TrackMode)
		if err != nil {
			return err
		}
	}
	v.mu.Lock()
	defer v.mu.Unlock()
	if cmd.TrackMode != "" {
		v.mode = nextMode
		v.params.ApplyTrackMode(nextMode)
	}
	if cmd.YawKp != nil {
		v.params.YawGain = *cmd.YawKp
	}
	if cmd.YawKd != nil {
		v.params.YawKd = *cmd.YawKd
	}
	if cmd.PitchKp != nil {
		v.params.PitchGain = *cmd.PitchKp
	}
	if cmd.PitchKd != nil {
		v.params.PitchKd = *cmd.PitchKd
	}
	if v.tr != nil {
		v.tr.UpdateParams(v.params)
	}
	return nil
}

func (v *visionPlugin) ResetTracker() {
	v.mu.Lock()
	v.resetPending = true
	v.mu.Unlock()
}

func newVisionPlugin(cfg visionConfig) (visionRunner, error) {
	if cfg.VisionMode == "" || cfg.VisionMode == relay.VisionOff {
		return nil, nil
	}
	rot, err := capture.NormalizeRotateDeg(cfg.RotateDeg)
	if err != nil {
		return nil, err
	}
	mode, err := follow.NormalizeTrackMode(cfg.TrackMode)
	if err != nil {
		return nil, err
	}
	camBackend, err := capture.NormalizeBackend(cfg.CameraBackend)
	if err != nil {
		return nil, err
	}
	var rpicamOpts capture.RpicamOptions
	if camBackend == capture.BackendRpicam {
		rpicamOpts, err = buildRpicamOptions(cfg)
		if err != nil {
			return nil, err
		}
		bin, err := capture.ResolveRpicamBin("")
		if err != nil {
			return nil, err
		}
		rpicamOpts.Bin = bin
	}

	modelPath := strings.TrimSpace(cfg.ModelPath)
	loadDetector := true
	if modelPath == "" {
		if cfg.VisionMode == relay.VisionStream {
			loadDetector = false
		} else {
			return nil, fmt.Errorf("agent: -model is required for -vision-mode %s", cfg.VisionMode)
		}
	} else if cfg.VisionMode == relay.VisionStream && !cfg.ModelExplicit {
		if _, statErr := os.Stat(modelPath); errors.Is(statErr, os.ErrNotExist) {
			fmt.Fprintf(os.Stderr, "car-agent: default model %q not found; running in stream-only mode (has_detector=false)\n", modelPath)
			loadDetector = false
		}
	}

	var det detect.Detector
	var initParams follow.Params
	var detName string
	if loadDetector {
		kind, err := detect.NormalizeKind(cfg.DetectorKind)
		if err != nil {
			return nil, err
		}
		det, err = detect.Open(kind, modelPath, cfg.ORTLib)
		if err != nil {
			return nil, fmt.Errorf("agent: open detector: %w", err)
		}
		initParams = follow.DefaultParamsForTarget(det.Target(), 640, 480)
		initParams.ApplyTrackMode(mode)
		if err := applyVisionConfigToParams(&initParams, cfg); err != nil {
			_ = det.Close()
			return nil, err
		}
		detName = det.Name()
	}

	return &visionPlugin{
		params:       initParams,
		mode:         mode,
		det:          det,
		camera:       cfg.Camera,
		camBackend:   camBackend,
		rpicamOpts:   rpicamOpts,
		rot:          rot,
		detectorName: detName,
	}, nil
}

func (v *visionPlugin) Start(ctx context.Context, hub *Hub) <-chan error {
	errCh := make(chan error, 1)
	go func() {
		defer v.Close()
		errCh <- v.runLoop(ctx, hub)
	}()
	return errCh
}

func (v *visionPlugin) runLoop(ctx context.Context, hub *Hub) error {
	var frames capture.FrameSlot
	camCtx, camCancel := context.WithCancel(ctx)
	camErr := make(chan error, 1)
	go func() {
		var err error
		if v.camBackend == capture.BackendRpicam {
			err = capture.CaptureRpicam(camCtx, v.rpicamOpts, &frames)
		} else {
			err = capture.CaptureLatestWithRotate(camCtx, v.camera, v.rot, &frames)
		}
		if errors.Is(err, context.Canceled) {
			err = nil
		}
		camErr <- err
	}()
	camExited := false
	defer func() {
		camCancel()
		if !camExited {
			select {
			case <-camErr:
			case <-time.After(1500 * time.Millisecond):
			}
		}
	}()

	type jpegJob struct {
		raw     detect.RawFrame
		quality int
		meta    relay.FrameMeta
		vmode   relay.VisionMode
		gen     uint64
	}
	encCtx, encCancel := context.WithCancel(ctx)
	var (
		jpegMu     sync.Mutex
		jpegPend   jpegJob
		jpegHasJob bool
		jpegNotify = make(chan struct{}, 1)
		jpegDone   = make(chan struct{})
	)
	go func() {
		defer close(jpegDone)
		var work jpegJob
		for {
			select {
			case <-encCtx.Done():
				return
			case <-jpegNotify:
			}
			for {
				if encCtx.Err() != nil {
					return
				}
				jpegMu.Lock()
				if !jpegHasJob {
					jpegMu.Unlock()
					break
				}
				work.raw.Pix, jpegPend.raw.Pix = jpegPend.raw.Pix, work.raw.Pix
				work.raw.W, work.raw.H, work.raw.Stride, work.raw.Ch = jpegPend.raw.W, jpegPend.raw.H, jpegPend.raw.Stride, jpegPend.raw.Ch
				work.quality, work.meta, work.vmode, work.gen = jpegPend.quality, jpegPend.meta, jpegPend.vmode, jpegPend.gen
				jpegHasJob = false
				jpegMu.Unlock()

				jpegBytes, err := capture.EncodeRawFrameJPEG(work.raw, work.quality)
				if err != nil {
					continue
				}
				if hub.VisionMode() != work.vmode || (work.vmode == relay.VisionTrack && hub.OwnerGen() != work.gen) {
					continue
				}
				hub.PublishMedia(relay.MediaFrame{Meta: work.meta, JPEG: jpegBytes})
			}
		}
	}()
	defer func() {
		encCancel()
		<-jpegDone
	}()
	enqueueJPEG := func(raw detect.RawFrame, quality int, meta relay.FrameMeta, vmode relay.VisionMode, gen uint64) {
		jpegMu.Lock()
		if cap(jpegPend.raw.Pix) < len(raw.Pix) {
			jpegPend.raw.Pix = make([]byte, len(raw.Pix))
		}
		jpegPend.raw.Pix = jpegPend.raw.Pix[:len(raw.Pix)]
		copy(jpegPend.raw.Pix, raw.Pix)
		jpegPend.raw.W, jpegPend.raw.H, jpegPend.raw.Stride, jpegPend.raw.Ch = raw.W, raw.H, raw.Stride, raw.Ch
		jpegPend.quality, jpegPend.meta, jpegPend.vmode, jpegPend.gen = quality, meta, vmode, gen
		jpegHasJob = true
		jpegMu.Unlock()
		select {
		case jpegNotify <- struct{}{}:
		default:
		}
	}

	var lastSeq uint64
	var lastFrameAt, lastStale time.Time
	lastTick := time.Now()
	var frameW, frameH int
	var fps float64

	for ctx.Err() == nil {
		select {
		case err := <-camErr:
			camExited = true
			return err
		default:
		}

		// 采图前捕获控制权代次 ownerGen，确保本次视觉提交（含相机断流急停）严格绑定采图前令牌。
		gen := hub.OwnerGen()
		wctx, wcancel := context.WithTimeout(ctx, 100*time.Millisecond)
		raw, seq, ok := frames.WaitAcquire(wctx, lastSeq)
		wcancel()
		if !ok {
			if ctx.Err() != nil {
				return ctx.Err()
			}
			// 相机断流 >= 300ms 时按预捕获 gen 递交空框急停（严禁现场读新 OwnerGen 绕过令牌栅栏）。
			if hub.VisionMode() == relay.VisionTrack && hub.OwnerGen() == gen {
				now := time.Now()
				v.mu.Lock()
				if v.tr != nil && !lastFrameAt.IsZero() && now.Sub(lastFrameAt) >= 300*time.Millisecond &&
					(lastStale.IsZero() || now.Sub(lastStale) >= 100*time.Millisecond) {
					lastStale = now
					fb := telemetryToSensorFeedback(hub.TelemetrySnapshot())
					cmd, _ := v.tr.UpdateWithSensors(now, nil, fb)
					v.mu.Unlock()
					hub.SubmitVisionCommandForGen(gen, cmd)
				} else {
					v.mu.Unlock()
				}
			}
			continue
		}
		lastSeq = seq
		now := time.Now()
		lastFrameAt = now
		lastStale = time.Time{}

		vmode := hub.VisionMode()
		wantVideo, quality := hub.HasVideoSubscribers()
		// 无订阅者时跳过 STREAM/DETECT 的推理与 JPEG 编码，仅 TRACK 保持本地闭环。
		if vmode == relay.VisionOff || (vmode != relay.VisionTrack && !wantVideo) {
			continue
		}

		if dt := now.Sub(lastTick).Seconds(); dt > 0 && dt < 2.0 {
			inst := 1.0 / dt
			if fps == 0 {
				fps = inst
			} else {
				fps = 0.85*fps + 0.15*inst
			}
		}
		lastTick = now

		if vmode == relay.VisionStream {
			if hub.VisionMode() != relay.VisionStream {
				continue
			}
			enqueueJPEG(raw, quality, relay.FrameMeta{
				TimestampMs: now.UnixMilli(),
				Owner:       hub.Owner(),
				Telemetry:   hub.TelemetrySnapshot(),
				Vision: &relay.VisionMeta{
					VisionMode: relay.VisionStream,
					FrameW:     raw.W,
					FrameH:     raw.H,
					FPS:        finiteOrZero(fps),
				},
			}, relay.VisionStream, gen)
			continue
		}

		if v.det == nil {
			continue
		}
		t0 := time.Now()
		boxes, err := v.det.DetectBGR(raw)
		inferMs := float64(time.Since(t0).Microseconds()) / 1000.0
		if err != nil {
			return err
		}

		if vmode == relay.VisionDetect {
			if hub.VisionMode() != relay.VisionDetect {
				continue
			}
			enqueueJPEG(raw, quality, relay.FrameMeta{
				TimestampMs: now.UnixMilli(),
				Owner:       hub.Owner(),
				Telemetry:   hub.TelemetrySnapshot(),
				Vision: &relay.VisionMeta{
					VisionMode: relay.VisionDetect,
					Detector:   v.detectorName,
					FrameW:     raw.W,
					FrameH:     raw.H,
					FPS:        finiteOrZero(fps),
					InferMs:    finiteOrZero(inferMs),
					Boxes:      sanitizeBoxes(boxes),
				},
			}, relay.VisionDetect, gen)
			continue
		}

		if hub.VisionMode() != relay.VisionTrack || hub.OwnerGen() != gen {
			continue
		}
		telSnap := hub.TelemetrySnapshot()
		fb := telemetryToSensorFeedback(telSnap)

		v.mu.Lock()
		if v.tr == nil || frameW != raw.W || frameH != raw.H || v.resetPending {
			frameW, frameH = raw.W, raw.H
			p := v.params
			p.FrameW, p.FrameH = float64(frameW), float64(frameH)
			v.params = p
			v.tr = follow.NewTracker(p)
			v.resetPending = false
		}
		cmd, dec := v.tr.UpdateWithSensors(now, boxes, fb)
		curParams := v.params
		v.mu.Unlock()

		hub.SubmitVisionCommandForGen(gen, cmd)

		if wantVideo, quality := hub.HasVideoSubscribers(); wantVideo {
			if hub.VisionMode() != relay.VisionTrack || hub.OwnerGen() != gen {
				continue
			}
			cleanDec := dec.Sanitize()
			cmdCopy := cmd
			hDZ, vDZ := curParams.EffectiveDeadzone()
			enqueueJPEG(raw, quality, relay.FrameMeta{
				TimestampMs: now.UnixMilli(),
				Owner:       hub.Owner(),
				Telemetry:   telSnap,
				Vision: &relay.VisionMeta{
					VisionMode:   relay.VisionTrack,
					Detector:     v.detectorName,
					FrameW:       raw.W,
					FrameH:       raw.H,
					FPS:          finiteOrZero(fps),
					InferMs:      finiteOrZero(inferMs),
					Boxes:        sanitizeBoxes(boxes),
					Decision:     &cleanDec,
					Cmd:          &cmdCopy,
					Deadzone:     finiteOrZero(hDZ),
					VertDeadzone: finiteOrZero(vDZ),
					YawKp:        finiteOrZero(curParams.YawGain),
					YawKd:        finiteOrZero(curParams.YawKd),
					PitchKp:      finiteOrZero(curParams.PitchGain),
					PitchKd:      finiteOrZero(curParams.PitchKd),
				},
			}, relay.VisionTrack, gen)
		}
	}
	return nil
}

func finiteOrZero(v float64) float64 {
	if math.IsNaN(v) || math.IsInf(v, 0) {
		return 0
	}
	return v
}

func sanitizeBoxes(boxes []detect.Box) []detect.Box {
	if len(boxes) == 0 {
		return nil
	}
	out := make([]detect.Box, len(boxes))
	for i, b := range boxes {
		out[i] = detect.SanitizeBox(b)
	}
	return out
}
