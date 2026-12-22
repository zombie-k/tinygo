package capture

import (
	"bytes"
	"context"
	"errors"
	"fmt"
	"io"
	"math"
	"os"
	"os/exec"
	"strconv"
	"strings"
	"sync"
	"syscall"
	"time"
	"unicode"

	"github.com/zombie-k/tinygo/vision/detect"
)

const (
	BackendGoCV   = "gocv"
	BackendRpicam = "rpicam"

	DefaultRpicamWidth     = 640
	DefaultRpicamHeight    = 480
	DefaultRpicamFPS       = 30.0
	defaultRpicamStopGrace = 500 * time.Millisecond
)

// RpicamOptions 配置树莓派原生 rpicam-vid（或 libcamera-vid）YUV420 子进程采图管道。
type RpicamOptions struct {
	Bin         string        // 可选：显式指定可执行文件路径；留空时按 rpicam-vid -> libcamera-vid 自动查找
	CameraIndex int           // CSI 摄像头索引（默认 0；>0 时传 --camera <N>）
	Width       int           // 输出宽度（像素，须为正偶数；树莓派 4B ISP 建议 64 的倍数，默认 640）
	Height      int           // 输出高度（像素，须为正偶数，默认 480）
	FPS         float64       // 帧率（默认 30）
	RotateDeg   int           // 画面顺时针旋转角度：0 / 90 / 180 / 270
	ExtraArgs   []string      // 透传给 rpicam-vid 的额外硬件 ISP 参数（如 --ev 0.8 --metering spot）
	StopGrace   time.Duration // 退出时 SIGTERM 等待宽限期，超时升级 SIGKILL（默认 500ms）
}

// NormalizeBackend 校验并归一化采图后端名称（空字符串默认 gocv）。
func NormalizeBackend(raw string) (string, error) {
	switch strings.ToLower(strings.TrimSpace(raw)) {
	case "", BackendGoCV:
		return BackendGoCV, nil
	case BackendRpicam:
		return BackendRpicam, nil
	default:
		return "", fmt.Errorf("capture: invalid camera backend %q (want %q or %q)", raw, BackendGoCV, BackendRpicam)
	}
}

// ParseRpicamCameraIndex 将 -camera 参数解析为非负 CSI 摄像头编号（"" 默认为 0）。
func ParseRpicamCameraIndex(raw string) (int, error) {
	s := strings.TrimSpace(raw)
	if s == "" {
		return 0, nil
	}
	n, err := strconv.Atoi(s)
	if err != nil || n < 0 {
		return 0, fmt.Errorf("capture: rpicam backend expects non-negative numeric camera index, got %q", raw)
	}
	return n, nil
}

// SplitArgs 将透传参数字符串按空白与单/双引号拆分为 argv 切片，零外部依赖。
func SplitArgs(raw string) ([]string, error) {
	var args []string
	var cur strings.Builder
	inToken := false
	var quote rune
	escaped := false

	for _, r := range raw {
		if escaped {
			cur.WriteRune(r)
			escaped = false
			inToken = true
			continue
		}
		if quote != 0 {
			if r == '\\' && quote == '"' {
				escaped = true
				continue
			}
			if r == quote {
				quote = 0
				continue
			}
			cur.WriteRune(r)
			continue
		}
		switch {
		case r == '\\':
			escaped = true
			inToken = true
		case r == '\'' || r == '"':
			quote = r
			inToken = true
		case unicode.IsSpace(r):
			if inToken {
				args = append(args, cur.String())
				cur.Reset()
				inToken = false
			}
		default:
			cur.WriteRune(r)
			inToken = true
		}
	}
	if escaped || quote != 0 {
		return nil, fmt.Errorf("capture: unterminated quote or escape in rpicam args %q", raw)
	}
	if inToken {
		args = append(args, cur.String())
	}
	return args, nil
}

// ResolveRpicamBin 查找 rpicam-vid 可执行文件，若不存在则自动回退到 libcamera-vid。
func ResolveRpicamBin(explicit string) (string, error) {
	if s := strings.TrimSpace(explicit); s != "" {
		return s, nil
	}
	for _, name := range []string{"rpicam-vid", "libcamera-vid"} {
		if p, err := exec.LookPath(name); err == nil {
			return p, nil
		}
	}
	return "", errors.New("capture: neither rpicam-vid nor libcamera-vid found in PATH")
}

// reservedRpicamFlags 禁止经 ExtraArgs 覆盖的管道核心参数，防止与固定 YUV420 帧长失配。
var reservedRpicamFlags = map[string]string{
	"--codec":     "managed internally (yuv420)",
	"-o":          "managed internally (-o -)",
	"--output":    "managed internally (-o -)",
	"-t":          "managed internally (-t 0)",
	"--timeout":   "managed internally (-t 0)",
	"--width":     "use -rpicam-width instead",
	"--height":    "use -rpicam-height instead",
	"--framerate": "use -rpicam-fps instead",
	"-n":          "managed internally (--nopreview)",
	"--nopreview": "managed internally (--nopreview)",
	"--flush":     "managed internally (--flush)",
	"--camera":    "use -camera instead",
}

func (o RpicamOptions) normalized() (RpicamOptions, error) {
	if o.Width == 0 {
		o.Width = DefaultRpicamWidth
	}
	if o.Height == 0 {
		o.Height = DefaultRpicamHeight
	}
	if o.FPS == 0 {
		o.FPS = DefaultRpicamFPS
	}
	if o.StopGrace <= 0 {
		o.StopGrace = defaultRpicamStopGrace
	}
	if o.CameraIndex < 0 {
		return o, fmt.Errorf("capture: invalid rpicam camera index %d", o.CameraIndex)
	}
	if o.Width <= 0 || o.Height <= 0 || o.Width%2 != 0 || o.Height%2 != 0 {
		return o, fmt.Errorf("capture: rpicam dimensions must be positive even integers, got %dx%d", o.Width, o.Height)
	}
	if math.IsNaN(o.FPS) || math.IsInf(o.FPS, 0) || o.FPS <= 0 {
		return o, fmt.Errorf("capture: invalid rpicam fps %v", o.FPS)
	}
	normRot, err := NormalizeRotateDeg(o.RotateDeg)
	if err != nil {
		return o, err
	}
	o.RotateDeg = normRot
	for _, arg := range o.ExtraArgs {
		flagName := arg
		if eq := strings.IndexByte(arg, '='); eq >= 0 {
			flagName = arg[:eq]
		}
		if hint, forbidden := reservedRpicamFlags[flagName]; forbidden {
			return o, fmt.Errorf("capture: rpicam extra arg %q is not allowed (%s)", flagName, hint)
		}
	}
	return o, nil
}

// BuildRpicamArgs 校验选项并构造 rpicam-vid / libcamera-vid 命令行参数列表。
func BuildRpicamArgs(opts RpicamOptions) ([]string, error) {
	norm, err := opts.normalized()
	if err != nil {
		return nil, err
	}
	return buildRpicamArgs(norm), nil
}

func buildRpicamArgs(norm RpicamOptions) []string {
	args := make([]string, 0, 14+len(norm.ExtraArgs))
	args = append(args,
		"--codec", "yuv420",
		"--width", strconv.Itoa(norm.Width),
		"--height", strconv.Itoa(norm.Height),
		"--framerate", strconv.FormatFloat(norm.FPS, 'f', -1, 64),
		"--nopreview",
		"--flush",
		"-t", "0",
		"-o", "-",
	)
	if norm.CameraIndex > 0 {
		args = append(args, "--camera", strconv.Itoa(norm.CameraIndex))
	}
	args = append(args, norm.ExtraArgs...)
	return args
}

// CaptureRpicam 启动 rpicam-vid（或 libcamera-vid）子进程持续读取原始 YUV420 帧，
// 按顺时针 0/90/180/270° 转为紧凑 BGR 写入三缓冲 FrameSlot。
// 退出或异常时自动向子进程组发送 SIGTERM（超时升级 SIGKILL）并完成 Wait 回收，避免残留占镜孤儿进程。
func CaptureRpicam(ctx context.Context, opts RpicamOptions, dst *FrameSlot) error {
	norm, err := opts.normalized()
	if err != nil {
		return err
	}
	bin, err := ResolveRpicamBin(norm.Bin)
	if err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	args := buildRpicamArgs(norm)

	unlockThread := rpicamLockThread()
	defer unlockThread()

	pr, pw, err := os.Pipe()
	if err != nil {
		return fmt.Errorf("capture: create rpicam stdout pipe: %w", err)
	}

	var stderrTail tailBuffer
	cmd := exec.Command(bin, args...)
	cmd.Stdout = pw
	cmd.Stderr = &stderrTail
	cmd.SysProcAttr = rpicamSysProcAttr()

	if err := cmd.Start(); err != nil {
		_ = pw.Close()
		_ = pr.Close()
		return fmt.Errorf("capture: start %s: %w", bin, err)
	}
	// 父进程立即关闭写端，保证子进程退出后 pr.Read 立即返回 EOF，同时避免与 cmd.Wait 竞争关 FD。
	_ = pw.Close()

	reaped := make(chan struct{})
	var waitErr error
	go func() {
		waitErr = cmd.Wait()
		close(reaped)
	}()

	var stopOnce sync.Once
	stopChild := func() {
		stopOnce.Do(func() {
			select {
			case <-reaped:
				return
			default:
			}
			killRpicamProcess(cmd, syscall.SIGTERM)
			select {
			case <-reaped:
				return
			case <-time.After(norm.StopGrace):
			}
			killRpicamProcess(cmd, syscall.SIGKILL)
			<-reaped
		})
	}

	doneReading := make(chan struct{})
	watchDone := make(chan struct{})
	go func() {
		defer close(watchDone)
		select {
		case <-ctx.Done():
			stopChild()
		case <-doneReading:
		}
	}()

	var cleanupOnce sync.Once
	cleanup := func() {
		cleanupOnce.Do(func() {
			close(doneReading)
			<-watchDone
			_ = pr.Close()
			// 若非外部取消而是子进程先关闭 stdout，短暂等待自然退出以保留真实 exit status，避免 SIGTERM 覆盖退出码。
			if ctx.Err() == nil {
				select {
				case <-reaped:
				case <-time.After(100 * time.Millisecond):
				}
			}
			stopChild()
			<-reaped
		})
	}
	defer cleanup()

	frameBytes := norm.Width * norm.Height * 3 / 2
	yuvBuf := make([]byte, frameBytes)

	for ctx.Err() == nil {
		if _, err := io.ReadFull(pr, yuvBuf); err != nil {
			if ctx.Err() != nil {
				cleanup()
				return ctx.Err()
			}
			cleanup()
			return formatRpicamExitError(bin, err, waitErr, stderrTail.String())
		}
		wb := dst.WriteBuffer()
		if err := YUV420ToBGR(yuvBuf, norm.Width, norm.Height, norm.RotateDeg, wb); err != nil {
			cleanup()
			return err
		}
		dst.Publish()
	}

	cleanup()
	return ctx.Err()
}

func formatRpicamExitError(bin string, readErr, waitErr error, stderr string) error {
	msg := strings.TrimSpace(stderr)
	cause := readErr
	if waitErr != nil {
		cause = waitErr
	}
	if msg != "" {
		return fmt.Errorf("capture: %s stopped (%v): %s", bin, cause, msg)
	}
	return fmt.Errorf("capture: %s stopped: %w", bin, cause)
}

// YUV420ToBGR 将紧凑平面 I420（YUV420p）原始字节按 BT.601 10 位定点算法单趟转换为 BGR，
// 并按顺时针 rotateDeg（0/90/180/270）直接写入复用的 dst.Pix（预热后零堆分配）。
// shortcut: assumes packed I420 (stride==width), enforce/document 64-aligned width on Pi 4B ISP if stride-padded widths are ever needed.
func YUV420ToBGR(yuv []byte, w, h, rotateDeg int, dst *detect.RawFrame) error {
	if dst == nil {
		return errors.New("capture: nil destination frame")
	}
	if w <= 0 || h <= 0 || w%2 != 0 || h%2 != 0 {
		return fmt.Errorf("capture: YUV420 requires positive even dimensions, got %dx%d", w, h)
	}
	normDeg, err := NormalizeRotateDeg(rotateDeg)
	if err != nil {
		return err
	}
	ySize := w * h
	uvSize := (w / 2) * (h / 2)
	if len(yuv) < ySize+2*uvSize {
		return fmt.Errorf("capture: YUV420 buffer too short (%d < %d)", len(yuv), ySize+2*uvSize)
	}

	outW, outH := w, h
	if normDeg == 90 || normDeg == 270 {
		outW, outH = h, w
	}
	rowBytes := outW * 3
	need := outH * rowBytes
	if cap(dst.Pix) < need {
		dst.Pix = make([]byte, need)
	}
	pix := dst.Pix[:need]

	yPlane := yuv[:ySize]
	uPlane := yuv[ySize : ySize+uvSize]
	vPlane := yuv[ySize+uvSize : ySize+2*uvSize]
	halfW := w / 2
	halfH := h / 2

	switch normDeg {
	case 0:
		for cy := 0; cy < halfH; cy++ {
			y0 := cy * 2
			yRow0 := yPlane[y0*w : y0*w+w]
			yRow1 := yPlane[(y0+1)*w : (y0+1)*w+w]
			uRow := uPlane[cy*halfW : cy*halfW+halfW]
			vRow := vPlane[cy*halfW : cy*halfW+halfW]
			dRow0 := pix[y0*rowBytes : y0*rowBytes+rowBytes]
			dRow1 := pix[(y0+1)*rowBytes : (y0+1)*rowBytes+rowBytes]
			for cx := 0; cx < halfW; cx++ {
				cb := int32(uRow[cx]) - 128
				cr := int32(vRow[cx]) - 128
				bOff := 1815*cb + 512
				gOff := -352*cb - 731*cr + 512
				rOff := 1436*cr + 512

				x0 := cx * 2
				d0 := x0 * 3
				putBGR(dRow0, d0, yRow0[x0], bOff, gOff, rOff)
				putBGR(dRow0, d0+3, yRow0[x0+1], bOff, gOff, rOff)
				putBGR(dRow1, d0, yRow1[x0], bOff, gOff, rOff)
				putBGR(dRow1, d0+3, yRow1[x0+1], bOff, gOff, rOff)
			}
		}
	case 180:
		for cy := 0; cy < halfH; cy++ {
			y0 := cy * 2
			yRow0 := yPlane[y0*w : y0*w+w]
			yRow1 := yPlane[(y0+1)*w : (y0+1)*w+w]
			uRow := uPlane[cy*halfW : cy*halfW+halfW]
			vRow := vPlane[cy*halfW : cy*halfW+halfW]
			dRow0 := pix[(h-1-y0)*rowBytes : (h-y0)*rowBytes]
			dRow1 := pix[(h-2-y0)*rowBytes : (h-1-y0)*rowBytes]
			for cx := 0; cx < halfW; cx++ {
				cb := int32(uRow[cx]) - 128
				cr := int32(vRow[cx]) - 128
				bOff := 1815*cb + 512
				gOff := -352*cb - 731*cr + 512
				rOff := 1436*cr + 512

				x0 := cx * 2
				dx0 := (w - 1 - x0) * 3
				putBGR(dRow0, dx0, yRow0[x0], bOff, gOff, rOff)
				putBGR(dRow0, dx0-3, yRow0[x0+1], bOff, gOff, rOff)
				putBGR(dRow1, dx0, yRow1[x0], bOff, gOff, rOff)
				putBGR(dRow1, dx0-3, yRow1[x0+1], bOff, gOff, rOff)
			}
		}
	case 90:
		for cy := 0; cy < halfH; cy++ {
			y0 := cy * 2
			yRow0 := yPlane[y0*w : y0*w+w]
			yRow1 := yPlane[(y0+1)*w : (y0+1)*w+w]
			uRow := uPlane[cy*halfW : cy*halfW+halfW]
			vRow := vPlane[cy*halfW : cy*halfW+halfW]
			dx0 := (h - 1 - y0) * 3
			dx1 := (h - 2 - y0) * 3
			for cx := 0; cx < halfW; cx++ {
				cb := int32(uRow[cx]) - 128
				cr := int32(vRow[cx]) - 128
				bOff := 1815*cb + 512
				gOff := -352*cb - 731*cr + 512
				rOff := 1436*cr + 512

				x0 := cx * 2
				r0 := x0 * rowBytes
				r1 := (x0 + 1) * rowBytes
				putBGR(pix, r0+dx0, yRow0[x0], bOff, gOff, rOff)
				putBGR(pix, r1+dx0, yRow0[x0+1], bOff, gOff, rOff)
				putBGR(pix, r0+dx1, yRow1[x0], bOff, gOff, rOff)
				putBGR(pix, r1+dx1, yRow1[x0+1], bOff, gOff, rOff)
			}
		}
	case 270:
		for cy := 0; cy < halfH; cy++ {
			y0 := cy * 2
			yRow0 := yPlane[y0*w : y0*w+w]
			yRow1 := yPlane[(y0+1)*w : (y0+1)*w+w]
			uRow := uPlane[cy*halfW : cy*halfW+halfW]
			vRow := vPlane[cy*halfW : cy*halfW+halfW]
			dx0 := y0 * 3
			dx1 := (y0 + 1) * 3
			for cx := 0; cx < halfW; cx++ {
				cb := int32(uRow[cx]) - 128
				cr := int32(vRow[cx]) - 128
				bOff := 1815*cb + 512
				gOff := -352*cb - 731*cr + 512
				rOff := 1436*cr + 512

				x0 := cx * 2
				r0 := (w - 1 - x0) * rowBytes
				r1 := (w - 2 - x0) * rowBytes
				putBGR(pix, r0+dx0, yRow0[x0], bOff, gOff, rOff)
				putBGR(pix, r1+dx0, yRow0[x0+1], bOff, gOff, rOff)
				putBGR(pix, r0+dx1, yRow1[x0], bOff, gOff, rOff)
				putBGR(pix, r1+dx1, yRow1[x0+1], bOff, gOff, rOff)
			}
		}
	}

	dst.W = outW
	dst.H = outH
	dst.Stride = rowBytes
	dst.Ch = 3
	dst.Pix = pix
	return nil
}

func putBGR(dst []byte, off int, y byte, bOff, gOff, rOff int32) {
	yy := int32(y) << 10
	dst[off] = clampByte((yy + bOff) >> 10)
	dst[off+1] = clampByte((yy + gOff) >> 10)
	dst[off+2] = clampByte((yy + rOff) >> 10)
}

func clampByte(v int32) byte {
	if uint32(v) <= 255 {
		return byte(v)
	}
	if v < 0 {
		return 0
	}
	return 255
}

// tailBuffer 仅保留最近 4 KiB 日志，避免长时间运行下 rpicam-vid stderr 撑爆内存或阻塞管道。
type tailBuffer struct {
	mu  sync.Mutex
	buf bytes.Buffer
}

const maxTailBufferBytes = 4096

func (t *tailBuffer) Write(p []byte) (int, error) {
	t.mu.Lock()
	defer t.mu.Unlock()
	if len(p) >= maxTailBufferBytes {
		t.buf.Reset()
		t.buf.Write(p[len(p)-maxTailBufferBytes:])
		return len(p), nil
	}
	if over := t.buf.Len() + len(p) - maxTailBufferBytes; over > 0 {
		t.buf.Next(over)
	}
	t.buf.Write(p)
	return len(p), nil
}

func (t *tailBuffer) String() string {
	t.mu.Lock()
	defer t.mu.Unlock()
	return t.buf.String()
}
