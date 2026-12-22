package capture

import (
	"context"
	"errors"
	"fmt"
	"os"
	"os/exec"
	"os/signal"
	"path/filepath"
	"reflect"
	"runtime"
	"strconv"
	"strings"
	"syscall"
	"testing"
	"time"

	"github.com/zombie-k/tinygo/vision/detect"
)

func makeUniformI420(w, h int, y, u, v byte) []byte {
	ySize := w * h
	uvSize := (w / 2) * (h / 2)
	buf := make([]byte, ySize+2*uvSize)
	for i := 0; i < ySize; i++ {
		buf[i] = y
	}
	for i := ySize; i < ySize+uvSize; i++ {
		buf[i] = u
	}
	for i := ySize + uvSize; i < len(buf); i++ {
		buf[i] = v
	}
	return buf
}

func absDiff(a, b byte) int {
	if a > b {
		return int(a - b)
	}
	return int(b - a)
}

func TestYUV420ToBGRColorsAndZeroAlloc(t *testing.T) {
	cases := []struct {
		name                string
		y, u, v             byte
		wantB, wantG, wantR byte
	}{
		{"black", 0, 128, 128, 0, 0, 0},
		{"white", 255, 128, 128, 255, 255, 255},
		{"red", 76, 85, 255, 0, 0, 255},
		{"green", 150, 44, 21, 0, 255, 0},
		{"blue", 29, 255, 107, 255, 0, 0},
	}

	var dst detect.RawFrame
	for _, tc := range cases {
		yuv := makeUniformI420(4, 4, tc.y, tc.u, tc.v)
		if err := YUV420ToBGR(yuv, 4, 4, 0, &dst); err != nil {
			t.Fatalf("%s: unexpected error: %v", tc.name, err)
		}
		if dst.W != 4 || dst.H != 4 || dst.Ch != 3 || dst.Stride != 12 {
			t.Fatalf("%s: bad geometry %+v", tc.name, dst)
		}
		if absDiff(dst.Pix[0], tc.wantB) > 2 || absDiff(dst.Pix[1], tc.wantG) > 2 || absDiff(dst.Pix[2], tc.wantR) > 2 {
			t.Fatalf("%s: got BGR=(%d,%d,%d), want ~(%d,%d,%d)",
				tc.name, dst.Pix[0], dst.Pix[1], dst.Pix[2], tc.wantB, tc.wantG, tc.wantR)
		}
	}

	// 预热后应零堆分配。
	yuv := makeUniformI420(64, 48, 120, 128, 128)
	if err := YUV420ToBGR(yuv, 64, 48, 0, &dst); err != nil {
		t.Fatal(err)
	}
	allocs := testing.AllocsPerRun(50, func() {
		if err := YUV420ToBGR(yuv, 64, 48, 0, &dst); err != nil {
			t.Fatal(err)
		}
	})
	if allocs != 0 {
		t.Fatalf("YUV420ToBGR allocs = %v, want 0", allocs)
	}
}

func TestYUV420ToBGRRotations(t *testing.T) {
	// 6x4 灰度测试图，四个 2x2 角块赋予不同亮度，验证 0/90/180/270 顺时针旋转几何关系。
	const w, h = 6, 4
	yuv := makeUniformI420(w, h, 0, 128, 128)
	setBlock := func(x0, y0 int, val byte) {
		for dy := 0; dy < 2; dy++ {
			for dx := 0; dx < 2; dx++ {
				yuv[(y0+dy)*w+(x0+dx)] = val
			}
		}
	}
	const (
		tl = 20
		tr = 80
		bl = 160
		br = 230
	)
	setBlock(0, 0, tl)
	setBlock(4, 0, tr)
	setBlock(0, 2, bl)
	setBlock(4, 2, br)

	pixelY := func(f detect.RawFrame, x, y int) byte {
		return f.Pix[y*f.Stride+x*3]
	}

	cases := []struct {
		deg    int
		wantW  int
		wantH  int
		tl, tr byte
		bl, br byte
	}{
		{0, 6, 4, tl, tr, bl, br},
		{90, 4, 6, bl, tl, br, tr},
		{180, 6, 4, br, bl, tr, tl},
		{270, 4, 6, tr, br, tl, bl},
	}

	var dst detect.RawFrame
	for _, tc := range cases {
		if err := YUV420ToBGR(yuv, w, h, tc.deg, &dst); err != nil {
			t.Fatalf("deg=%d: %v", tc.deg, err)
		}
		if dst.W != tc.wantW || dst.H != tc.wantH {
			t.Fatalf("deg=%d: got %dx%d, want %dx%d", tc.deg, dst.W, dst.H, tc.wantW, tc.wantH)
		}
		got := [4]byte{
			pixelY(dst, 0, 0),
			pixelY(dst, dst.W-1, 0),
			pixelY(dst, 0, dst.H-1),
			pixelY(dst, dst.W-1, dst.H-1),
		}
		want := [4]byte{tc.tl, tc.tr, tc.bl, tc.br}
		if got != want {
			t.Fatalf("deg=%d: corners [TL,TR,BL,BR]=%v, want %v", tc.deg, got, want)
		}
	}
}

func TestSplitArgsAndBuildRpicamArgs(t *testing.T) {
	got, err := SplitArgs(`--ev 0.8 --metering spot --tuning-file "/tmp/my cam.json"`)
	if err != nil {
		t.Fatalf("SplitArgs error: %v", err)
	}
	want := []string{"--ev", "0.8", "--metering", "spot", "--tuning-file", "/tmp/my cam.json"}
	if !reflect.DeepEqual(got, want) {
		t.Fatalf("SplitArgs = %#v, want %#v", got, want)
	}
	if _, err := SplitArgs(`--ev "unterminated`); err == nil {
		t.Fatal("expected error for unterminated quote")
	}

	args, err := BuildRpicamArgs(RpicamOptions{
		CameraIndex: 1,
		Width:       640,
		Height:      480,
		FPS:         30,
		ExtraArgs:   []string{"--ev", "0.8", "--metering", "spot"},
	})
	if err != nil {
		t.Fatalf("BuildRpicamArgs error: %v", err)
	}
	wantArgs := []string{
		"--codec", "yuv420",
		"--width", "640",
		"--height", "480",
		"--framerate", "30",
		"--nopreview",
		"--flush",
		"-t", "0",
		"-o", "-",
		"--camera", "1",
		"--ev", "0.8",
		"--metering", "spot",
	}
	if !reflect.DeepEqual(args, wantArgs) {
		t.Fatalf("BuildRpicamArgs = %#v, want %#v", args, wantArgs)
	}

	// 禁止经 ExtraArgs 覆盖管道核心参数。
	for _, bad := range [][]string{{"--codec", "mjpeg"}, {"--width=1280"}, {"-o", "/tmp/x"}} {
		if _, err := BuildRpicamArgs(RpicamOptions{ExtraArgs: bad}); err == nil {
			t.Fatalf("expected error for reserved extra args %v", bad)
		}
	}
	if _, err := BuildRpicamArgs(RpicamOptions{Width: 641, Height: 480}); err == nil {
		t.Fatal("expected error for odd width")
	}
	if b, err := NormalizeBackend(""); err != nil || b != BackendGoCV {
		t.Fatalf("NormalizeBackend('') = (%q, %v)", b, err)
	}
	if b, err := NormalizeBackend("RPICAM"); err != nil || b != BackendRpicam {
		t.Fatalf("NormalizeBackend('RPICAM') = (%q, %v)", b, err)
	}
	if _, err := NormalizeBackend("unknown"); err == nil {
		t.Fatal("expected error for unknown backend")
	}
	if idx, err := ParseRpicamCameraIndex("0"); err != nil || idx != 0 {
		t.Fatalf("ParseRpicamCameraIndex('0') = (%d, %v)", idx, err)
	}
	if _, err := ParseRpicamCameraIndex("/dev/video0"); err == nil {
		t.Fatal("expected error for non-numeric camera index")
	}
}

func TestResolveRpicamBinFallback(t *testing.T) {
	if runtime.GOOS == "windows" {
		t.Skip("executable bit test requires unix")
	}
	dir := t.TempDir()
	mkBin := func(name string) string {
		p := filepath.Join(dir, name)
		if err := os.WriteFile(p, []byte("#!/bin/sh\n"), 0o755); err != nil {
			t.Fatal(err)
		}
		return p
	}

	t.Setenv("PATH", dir)
	if _, err := ResolveRpicamBin(""); err == nil {
		t.Fatal("expected error when neither rpicam-vid nor libcamera-vid exists")
	}

	libcam := mkBin("libcamera-vid")
	got, err := ResolveRpicamBin("")
	if err != nil || got != libcam {
		t.Fatalf("fallback ResolveRpicamBin = (%q, %v), want %q", got, err, libcam)
	}

	rpicam := mkBin("rpicam-vid")
	got, err = ResolveRpicamBin("")
	if err != nil || got != rpicam {
		t.Fatalf("primary ResolveRpicamBin = (%q, %v), want %q", got, err, rpicam)
	}
}

// TestFakeRpicamHelper 作为测试自身的可执行子进程，模拟 rpicam-vid 的各种输出与退出行为。
func TestFakeRpicamHelper(t *testing.T) {
	mode := os.Getenv("TINYGO_TEST_FAKE_RPICAM")
	if mode == "" {
		return
	}
	switch mode {
	case "stream":
		// 持续吐出 4x4 纯亮灰帧直到被取消或管道关闭。
		frame := makeUniformI420(4, 4, 200, 128, 128)
		for {
			if _, err := os.Stdout.Write(frame); err != nil {
				os.Exit(0)
			}
			time.Sleep(5 * time.Millisecond)
		}
	case "crash":
		fmt.Fprintln(os.Stderr, "ERROR: *** no cameras available ***")
		os.Exit(2)
	case "stubborn":
		// 忽略 SIGTERM，并在同进程组内派生一个占住 stdout 的孙进程，验证进程组 SIGKILL 兜底回收。
		signal.Ignore(syscall.SIGTERM)
		child := exec.Command(os.Args[0], "-test.run=TestFakeRpicamHelper")
		child.Env = append(os.Environ(), "TINYGO_TEST_FAKE_RPICAM=grandchild")
		child.Stdout = os.Stdout
		if err := child.Start(); err != nil {
			os.Exit(3)
		}
		pidFile := os.Getenv("TINYGO_TEST_PID_FILE")
		if pidFile != "" {
			_ = os.WriteFile(pidFile, []byte(fmt.Sprintf("%d %d", os.Getpid(), child.Process.Pid)), 0o600)
		}
		// 先输出一帧，让父测试确认子进程已就绪进入稳定态。
		frame := makeUniformI420(4, 4, 100, 128, 128)
		_, _ = os.Stdout.Write(frame)
		select {}
	case "grandchild":
		signal.Ignore(syscall.SIGTERM)
		select {}
	}
}

func makeFakeRpicamWrapper(t *testing.T, mode, pidFile string) string {
	t.Helper()
	dir := t.TempDir()
	script := filepath.Join(dir, "fake-rpicam-vid")
	content := fmt.Sprintf("#!/bin/sh\nexport TINYGO_TEST_FAKE_RPICAM=%s\nexport TINYGO_TEST_PID_FILE=%s\nexec %q -test.run=TestFakeRpicamHelper\n",
		mode, pidFile, os.Args[0])
	if err := os.WriteFile(script, []byte(content), 0o755); err != nil {
		t.Fatal(err)
	}
	return script
}

func TestCaptureRpicamStreamsFramesAndCancelsCleanly(t *testing.T) {
	if runtime.GOOS == "windows" {
		t.Skip("shell wrapper test requires unix")
	}
	wrapper := makeFakeRpicamWrapper(t, "stream", "")

	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()

	var slot FrameSlot
	errCh := make(chan error, 1)
	go func() {
		errCh <- CaptureRpicam(ctx, RpicamOptions{
			Bin:       wrapper,
			Width:     4,
			Height:    4,
			FPS:       30,
			RotateDeg: 180,
		}, &slot)
	}()

	deadline := time.Now().Add(3 * time.Second)
	var lastSeq uint64
	got := false
	for time.Now().Before(deadline) {
		f, seq, ok := slot.Acquire(lastSeq)
		if ok {
			lastSeq = seq
			if f.W != 4 || f.H != 4 || f.Ch != 3 {
				t.Fatalf("bad frame geometry: %+v", f)
			}
			if absDiff(f.Pix[0], 200) > 2 {
				t.Fatalf("unexpected pixel value %d, want ~200", f.Pix[0])
			}
			got = true
			break
		}
		time.Sleep(5 * time.Millisecond)
	}
	if !got {
		t.Fatal("timed out waiting for frame from fake rpicam")
	}

	cancel()
	select {
	case err := <-errCh:
		if !errors.Is(err, context.Canceled) {
			t.Fatalf("expected context.Canceled, got %v", err)
		}
	case <-time.After(3 * time.Second):
		t.Fatal("CaptureRpicam did not exit promptly on cancel")
	}
}

func TestCaptureRpicamPropagatesStderrOnCrash(t *testing.T) {
	if runtime.GOOS == "windows" {
		t.Skip("shell wrapper test requires unix")
	}
	wrapper := makeFakeRpicamWrapper(t, "crash", "")

	var slot FrameSlot
	err := CaptureRpicam(context.Background(), RpicamOptions{
		Bin:    wrapper,
		Width:  4,
		Height: 4,
		FPS:    30,
	}, &slot)
	if err == nil {
		t.Fatal("expected error on crashed rpicam")
	}
	if !strings.Contains(err.Error(), "no cameras available") {
		t.Fatalf("expected stderr in error, got: %v", err)
	}
}

func TestCaptureRpicamKillsStubbornProcessGroup(t *testing.T) {
	if runtime.GOOS != "linux" {
		t.Skip("process-group SIGKILL test runs on linux")
	}
	pidFile := filepath.Join(t.TempDir(), "pids")
	wrapper := makeFakeRpicamWrapper(t, "stubborn", pidFile)

	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()

	var slot FrameSlot
	errCh := make(chan error, 1)
	go func() {
		errCh <- CaptureRpicam(ctx, RpicamOptions{
			Bin:       wrapper,
			Width:     4,
			Height:    4,
			FPS:       30,
			StopGrace: 100 * time.Millisecond,
		}, &slot)
	}()

	// 等待首帧确认子进程与孙进程均已启动。
	deadline := time.Now().Add(3 * time.Second)
	for {
		if _, _, ok := slot.Acquire(0); ok {
			break
		}
		if time.Now().After(deadline) {
			t.Fatal("timed out waiting for stubborn fake rpicam ready frame")
		}
		time.Sleep(5 * time.Millisecond)
	}

	cancel()
	select {
	case err := <-errCh:
		if !errors.Is(err, context.Canceled) {
			t.Fatalf("expected context.Canceled, got %v", err)
		}
	case <-time.After(3 * time.Second):
		t.Fatal("CaptureRpicam hung on stubborn SIGTERM-ignoring process group")
	}

	raw, err := os.ReadFile(pidFile)
	if err != nil {
		t.Fatalf("read pid file: %v", err)
	}
	for _, field := range strings.Fields(string(raw)) {
		pid, err := strconv.Atoi(field)
		if err != nil {
			t.Fatalf("parse pid %q: %v", field, err)
		}
		// 轮询片刻等待内核完成被 SIGKILL 孙进程的清理。
		dead := false
		for i := 0; i < 40; i++ {
			if err := syscall.Kill(pid, 0); errors.Is(err, syscall.ESRCH) {
				dead = true
				break
			}
			time.Sleep(10 * time.Millisecond)
		}
		if !dead {
			t.Fatalf("orphan process pid=%d still alive after CaptureRpicam returned", pid)
		}
	}
}

func BenchmarkYUV420ToBGR640x480(b *testing.B) {
	yuv := makeUniformI420(640, 480, 128, 128, 128)
	var dst detect.RawFrame
	_ = YUV420ToBGR(yuv, 640, 480, 0, &dst)
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		_ = YUV420ToBGR(yuv, 640, 480, 0, &dst)
	}
}
