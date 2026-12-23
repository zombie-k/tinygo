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
	"gocv.io/x/gocv"
)

// visionPlugin 封装运行在 edge/agent 内部的 ORT 视觉检测与二维云台跟随闭环，
// 实现 visionHooks 接口供 Hub 执行在线调参、模式切换与复位。
type visionPlugin struct {
	mu           sync.Mutex            // 保护 params / tr / mode / resetPending 的跨协程读写
	params       follow.Params         // 当前生效的跟随控制律与二维云台参数快照
	tr           *follow.Tracker       // 生产跟随控制器实例（首帧拿到实际画幅尺寸后惰性初始化）
	mode         follow.TrackMode      // 当前跟踪协同模式（chassis / gimbal / cascade）
	det          detect.Detector       // ONNX Runtime 目标检测器（YOLOv8n / YOLO11n / UltraFace）
	closeOnce    sync.Once             // 确保 det.Close() 至多调用一次，防止重复释放 C/ORT 资源
	camera       string                // 摄像头设备源（设备号、GStreamer 管道或 rpicam CSI 索引）
	camBackend   string                // 采图后端：gocv（默认）或 rpicam
	rpicamOpts   capture.RpicamOptions // rpicam 后端已校验并解析完可执行路径的参数快照
	rot          int                   // 采集画面顺时针旋转角度（0 / 90 / 180 / 270）
	detectorName string                // 检测器可读名称（用于 Meta HUD 展示，如 "yolo" / "ultraface"）
	target       detect.TargetProfile  // 检测器对应的目标物理轮廓（行人/人脸默认高度等）
	yawSign      float64               // 水平云台舵机极性（+1 或 -1），与固件安装方向对齐
	pitchSign    float64               // 俯仰云台舵机极性（+1 或 -1）
	resetPending bool                  // 延迟复位标记：由 ResetTracker 置位，推理循环下一拍安全重建 Tracker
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

func (v *visionPlugin) HasDetector() bool {
	return v.det != nil
}

func (v *visionPlugin) Status() (string, float64, float64, float64, float64) {
	v.mu.Lock()
	defer v.mu.Unlock()
	return string(v.mode), v.params.YawGain, v.params.YawKd, v.params.PitchGain, v.params.PitchKd
}

// validateGain 校验在线下发的 PD 增益指针：nil 表示保持原值，非 nil 须为有限实数且落在 [0, 500]。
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
	v.mu.Lock()
	defer v.mu.Unlock()
	if cmd.TrackMode != "" {
		m, err := follow.NormalizeTrackMode(cmd.TrackMode)
		if err != nil {
			return err
		}
		v.mode = m
		v.params.ApplyTrackMode(m)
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
	var target detect.TargetProfile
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
		target = det.Target()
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
		target:       target,
		yawSign:      cfg.YawSign,
		pitchSign:    cfg.PitchSign,
	}, nil
}

func (v *visionPlugin) Start(ctx context.Context, hub *Hub) <-chan error {
	errCh := make(chan error, 1)
	go func() {
		defer v.Close()
		errCh <- v.runLoop(ctx, hub, v.det, v.camera, v.rot)
	}()
	return errCh
}

func (v *visionPlugin) runLoop(ctx context.Context, hub *Hub, det detect.Detector, camera string, rot int) error {
	var frames capture.FrameSlot
	camCtx, camCancel := context.WithCancel(ctx)
	camErr := make(chan error, 1)
	go func() {
		var err error
		if v.camBackend == capture.BackendRpicam {
			err = capture.CaptureRpicam(camCtx, v.rpicamOpts, &frames)
		} else {
			err = capture.CaptureLatestWithRotate(camCtx, camera, rot, &frames)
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
			// CGo gocv.VideoCapture.Read() 不感知 ctx，若驱动卡死则限时放弃等待；
			// rpicam 后端自带 SIGTERM(500ms)->SIGKILL 进程组回收，1.5s 足以覆盖完整退出与 Wait。
			select {
			case <-camErr:
			case <-time.After(1500 * time.Millisecond):
			}
		}
	}()

	// 独立异步 JPEG 编码协程：仅在有视频订阅者时将 raw 拷贝到双缓冲单槽并后台编码，不阻塞 DetectBGR 主循环。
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
				// 双缓冲交换 Pix，稳态零堆分配；新帧直接覆盖未编码旧帧（最新帧优先）。
				work.raw.Pix, jpegPend.raw.Pix = jpegPend.raw.Pix, work.raw.Pix
				work.raw.W, work.raw.H, work.raw.Stride, work.raw.Ch = jpegPend.raw.W, jpegPend.raw.H, jpegPend.raw.Stride, jpegPend.raw.Ch
				work.quality = jpegPend.quality
				work.meta = jpegPend.meta
				work.vmode = jpegPend.vmode
				work.gen = jpegPend.gen
				jpegHasJob = false
				jpegMu.Unlock()

				jpegBytes := encodeRawFrameJPEG(work.raw, work.quality)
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
		jpegPend.quality = quality
		jpegPend.meta = meta
		jpegPend.vmode = vmode
		jpegPend.gen = gen
		jpegHasJob = true
		jpegMu.Unlock()
		select {
		case jpegNotify <- struct{}{}:
		default:
		}
	}

	var lastSeq uint64
	var lastFrameAt time.Time
	var lastStale time.Time
	var lastTick = time.Now()
	var frameW, frameH int
	var fps float64

	for ctx.Err() == nil {
		select {
		case err := <-camErr:
			camExited = true
			return err
		default:
		}

		raw, seq, ok := frames.Acquire(lastSeq)
		if !ok {
			if hub.VisionMode() == relay.VisionTrack {
				now := time.Now()
				v.mu.Lock()
				if v.tr != nil && !lastFrameAt.IsZero() && now.Sub(lastFrameAt) >= 300*time.Millisecond &&
					(lastStale.IsZero() || now.Sub(lastStale) >= 100*time.Millisecond) {
					lastStale = now
					fb := telemetryToSensorFeedback(hub.TelemetrySnapshot())
					cmd, _ := v.tr.UpdateWithSensors(now, nil, fb)
					v.mu.Unlock()
					hub.SubmitVisionCommand(cmd)
				} else {
					v.mu.Unlock()
				}
			}
			time.Sleep(5 * time.Millisecond)
			continue
		}
		lastSeq = seq
		now := time.Now()
		lastFrameAt = now
		lastStale = time.Time{}

		vmode := hub.VisionMode()
		gen := hub.OwnerGen()
		wantVideo, quality := hub.HasVideoSubscribers()
		// 无 PC 订阅者时：STREAM 跳过 JPEG 编码，DETECT 同时跳过 ONNX 推理与 JPEG 编码；
		// 仅 TRACK 在无订阅时继续闭环追踪（保住模式 C 树莓派独跑零 UDP 开销）。
		if vmode == relay.VisionOff || (vmode != relay.VisionTrack && !wantVideo) {
			continue
		}

		dt := now.Sub(lastTick).Seconds()
		lastTick = now
		if dt > 0 && dt < 2.0 {
			inst := 1.0 / dt
			if fps == 0 {
				fps = inst
			} else {
				fps = 0.85*fps + 0.15*inst
			}
		}

		if vmode == relay.VisionStream {
			if hub.VisionMode() != relay.VisionStream {
				continue
			}
			enqueueJPEG(raw, quality, relay.FrameMeta{
				TimestampMs: now.UnixMilli(),
				Owner:       hub.Owner(),
				Telemetry:   hub.TelemetrySnapshot(),
				Vision: &relay.VisionMeta{
					VisionMode: string(relay.VisionStream),
					State:      "STREAM",
					FrameW:     raw.W,
					FrameH:     raw.H,
					FPS:        finiteOrZero(fps),
				},
			}, relay.VisionStream, gen)
			continue
		}

		if det == nil {
			continue
		}
		t0 := time.Now()
		boxes, err := det.DetectBGR(raw)
		inferMs := float64(time.Since(t0).Microseconds()) / 1000.0
		if err != nil {
			return err
		}

		if vmode == relay.VisionDetect {
			if hub.VisionMode() != relay.VisionDetect {
				continue
			}
			outBoxes := toVisionBoxes(boxes)
			enqueueJPEG(raw, quality, relay.FrameMeta{
				TimestampMs: now.UnixMilli(),
				Owner:       hub.Owner(),
				Telemetry:   hub.TelemetrySnapshot(),
				Vision: &relay.VisionMeta{
					VisionMode: string(relay.VisionDetect),
					Detector:   v.detectorName,
					State:      "DETECT",
					FrameW:     raw.W,
					FrameH:     raw.H,
					FPS:        finiteOrZero(fps),
					InferMs:    finiteOrZero(inferMs),
					Boxes:      outBoxes,
				},
			}, relay.VisionDetect, gen)
			continue
		}

		// VisionTrack：推理中途若已切离 TRACK 或控制权代次变化，丢弃迟到帧避免误提交指令或闪出旧 HUD。
		if hub.VisionMode() != relay.VisionTrack || hub.OwnerGen() != gen {
			continue
		}

		telSnap := hub.TelemetrySnapshot()
		fb := telemetryToSensorFeedback(telSnap)

		v.mu.Lock()
		if v.tr == nil || frameW != raw.W || frameH != raw.H || v.resetPending {
			frameW, frameH = raw.W, raw.H
			p := v.params
			p.FrameW = float64(frameW)
			p.FrameH = float64(frameH)
			v.params = p
			v.tr = follow.NewTracker(p)
			v.resetPending = false
		}
		cmd, dec := v.tr.UpdateWithSensors(now, boxes, fb)
		curParams := v.params
		curMode := v.mode
		v.mu.Unlock()

		hub.SubmitVisionCommandForGen(gen, cmd)

		// 仅当有 PC 订阅视频流时才异步编码 JPEG（模式 C 树莓派独跑零拷贝零 CPU 开销）
		if wantVideo, quality := hub.HasVideoSubscribers(); wantVideo {
			if hub.VisionMode() != relay.VisionTrack || hub.OwnerGen() != gen {
				continue
			}
			outBoxes := toVisionBoxes(boxes)
			hDZ, vDZ := curParams.EffectiveDeadzone()
			enqueueJPEG(raw, quality, relay.FrameMeta{
				TimestampMs: now.UnixMilli(),
				Owner:       hub.Owner(),
				Telemetry:   telSnap,
				Vision: &relay.VisionMeta{
					VisionMode:     string(relay.VisionTrack),
					Detector:       v.detectorName,
					TrackMode:      string(curMode),
					State:          dec.State,
					BlockReason:    dec.BlockReason,
					FrameW:         raw.W,
					FrameH:         raw.H,
					FPS:            finiteOrZero(fps),
					InferMs:        finiteOrZero(inferMs),
					Boxes:          outBoxes,
					HasSelected:    dec.HasSelected,
					SelectedIndex:  dec.SelectedIndex,
					RawBox:         toVisionBoxPlain(dec.RawSelected),
					SelectedBox:    toVisionBoxPlain(dec.Selected),
					TrackLocked:    dec.TrackLocked,
					HorizErr:       finiteOrZero(dec.HorizErr),
					VertErr:        finiteOrZero(dec.VertErr),
					Deadzone:       finiteOrZero(hDZ),
					VertDeadzone:   finiteOrZero(vDZ),
					BoxDistMM:      finiteOrZero(dec.BoxDistMM),
					PitchDistMM:    finiteOrZero(dec.PitchDistMM),
					YawOffsetDeg:   finiteOrZero(dec.YawOffsetDeg),
					TargetThrottle: cmd.Throttle,
					TargetTurn:     cmd.Turn,
					TargetPitch:    cmd.Pitch,
					TargetYawSet:   cmd.YawSet,
					TargetYaw:      cmd.Yaw,
					YawKp:          finiteOrZero(curParams.YawGain),
					YawKd:          finiteOrZero(curParams.YawKd),
					PitchKp:        finiteOrZero(curParams.PitchGain),
					PitchKd:        finiteOrZero(curParams.PitchKd),
				},
			}, relay.VisionTrack, gen)
		}
	}
	return nil
}

func isFinite(v float64) bool {
	return !math.IsNaN(v) && !math.IsInf(v, 0)
}

func finiteOrZero(v float64) float64 {
	if isFinite(v) {
		return v
	}
	return 0
}

func toVisionBoxPlain(b detect.Box) relay.VisionBox {
	return relay.VisionBox{
		X:     finiteOrZero(b.X),
		Y:     finiteOrZero(b.Y),
		W:     finiteOrZero(b.W),
		H:     finiteOrZero(b.H),
		Score: finiteOrZero(b.Score),
	}
}

// toVisionBoxes 将检测框与可选关键点转换为线缆格式，并原地清洗非有限值为 [0, 0, 0]，
// 既保 5/17 点索引不偏移，又避免 encoding/json 因 NaN/Inf 报错导致整帧静默丢弃。
func toVisionBoxes(boxes []detect.Box) []relay.VisionBox {
	if len(boxes) == 0 {
		return nil
	}
	out := make([]relay.VisionBox, len(boxes))
	for i, b := range boxes {
		vb := toVisionBoxPlain(b)
		if len(b.Keypoints) > 0 {
			kps := make([][3]float64, len(b.Keypoints))
			for j, kp := range b.Keypoints {
				if isFinite(kp.X) && isFinite(kp.Y) && isFinite(kp.Conf) {
					rx := math.Round(kp.X*10) / 10
					ry := math.Round(kp.Y*10) / 10
					rc := math.Round(kp.Conf*1000) / 1000
					if isFinite(rx) && isFinite(ry) && isFinite(rc) {
						kps[j] = [3]float64{rx, ry, rc}
					}
				}
			}
			vb.Keypoints = kps
		}
		out[i] = vb
	}
	return out
}

func encodeRawFrameJPEG(raw detect.RawFrame, quality int) []byte {
	m, err := capture.FrameToMat(raw)
	if err != nil {
		return nil
	}
	defer m.Close()
	buf, err := gocv.IMEncodeWithParams(gocv.JPEGFileExt, m, []int{gocv.IMWriteJpegQuality, quality})
	if err != nil {
		return nil
	}
	defer buf.Close()
	out := make([]byte, len(buf.GetBytes()))
	copy(out, buf.GetBytes())
	return out
}
