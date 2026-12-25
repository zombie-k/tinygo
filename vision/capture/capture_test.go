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
	"sync"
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

func TestSlotAndFrameSlotWaitAcquire(t *testing.T) {
	var s Slot[int]
	if _, ok := s.Load(); ok {
		t.Fatal("empty slot should return ok=false")
	}
	seq1 := s.Store(42)
	v, seq, ok := s.LoadSeq()
	if !ok || v != 42 || seq != seq1 {
		t.Fatalf("LoadSeq = (%d, %d, %v)", v, seq, ok)
	}
	s.Clear()
	if _, ok := s.Load(); ok {
		t.Fatal("cleared slot should return ok=false")
	}

	var fs FrameSlot
	ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
	defer cancel()

	var wg sync.WaitGroup
	wg.Add(1)
	go func() {
		defer wg.Done()
		for i := 1; i <= 5; i++ {
			wb := fs.WriteBuffer()
			wb.W, wb.H, wb.Ch, wb.Stride = 2, 2, 3, 6
			wb.Pix = append(wb.Pix[:0], byte(i), 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
			fs.Publish()
			time.Sleep(5 * time.Millisecond)
		}
	}()

	f, seq, ok := fs.WaitAcquire(ctx, 0)
	if !ok || seq == 0 || f.W != 2 || len(f.Pix) != 12 {
		t.Fatalf("WaitAcquire failed: ok=%v seq=%d frame=%+v", ok, seq, f)
	}
	wg.Wait()
	if _, latestSeq, ok := fs.Acquire(seq); ok {
		seq = latestSeq
	}

	// 验证 ctx 取消时 WaitAcquire 立即退出而非永久阻塞。
	cctx, ccancel := context.WithCancel(context.Background())
	ccancel()
	if _, _, ok := fs.WaitAcquire(cctx, seq); ok {
		t.Fatal("expected WaitAcquire to return false on canceled ctx")
	}
}

func TestNormalizeRotateDeg(t *testing.T) {
	for _, tc := range [][2]int{{0, 0}, {90, 90}, {-90, 270}, {180, 180}, {-180, 180}, {450, 90}} {
		got, err := NormalizeRotateDeg(tc[0])
		if err != nil || got != tc[1] {
			t.Fatalf("NormalizeRotateDeg(%d) = (%d, %v), want %d", tc[0], got, err, tc[1])
		}
	}
	if _, err := NormalizeRotateDeg(45); err == nil {
		t.Fatal("expected error for 45 deg")
	}
}

func TestYUV420ToBGRColorsAndZeroAlloc(t *testing.T) {
	var dst detect.RawFrame
	yuv := makeUniformI420(64, 48, 76, 85, 255) // red
	if err := YUV420ToBGR(yuv, 64, 48, 0, &dst); err != nil {
		t.Fatal(err)
	}
	if absDiff(dst.Pix[0], 0) > 2 || absDiff(dst.Pix[1], 0) > 2 || absDiff(dst.Pix[2], 255) > 2 {
		t.Fatalf("red BGR = (%d,%d,%d)", dst.Pix[0], dst.Pix[1], dst.Pix[2])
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

func TestBuildRpicamArgsStrideAndDefaultHWRotation180(t *testing.T) {
	// 默认开启硬件 --rotation 180
	args, err := BuildRpicamArgs(RpicamOptions{
		CameraIndex: 1,
		Width:       640,
		Height:      480,
		FPS:         30,
		ExtraArgs:   []string{"--ev", "0.8"},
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
		"--rotation", "180",
		"--camera", "1",
		"--ev", "0.8",
	}
	if !reflect.DeepEqual(args, wantArgs) {
		t.Fatalf("BuildRpicamArgs = %#v, want %#v", args, wantArgs)
	}

	// 强制 64B ISP stride 对齐校验（非 64 倍数拒绝）
	for _, badW := range []int{4, 100, 300, 642} {
		if _, err := BuildRpicamArgs(RpicamOptions{Width: badW, Height: 480}); err == nil {
			t.Fatalf("expected 64B alignment error for width=%d", badW)
		}
	}
	// 禁止 ExtraArgs 覆盖保留参数（含 --rotation）
	for _, bad := range [][]string{{"--codec", "mjpeg"}, {"--rotation", "0"}, {"--width=1280"}} {
		if _, err := BuildRpicamArgs(RpicamOptions{ExtraArgs: bad}); err == nil {
			t.Fatalf("expected error for reserved extra args %v", bad)
		}
	}
}

// TestFakeRpicamHelper 作为子进程模拟 rpicam-vid；使用信号等待阻塞，杜绝 select{} 触发 Go 死锁检测提前 exit 2。
func TestFakeRpicamHelper(t *testing.T) {
	mode := os.Getenv("TINYGO_TEST_FAKE_RPICAM")
	if mode == "" {
		return
	}
	switch mode {
	case "stream":
		frame := makeUniformI420(64, 4, 200, 128, 128)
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
		signal.Ignore(syscall.SIGTERM)
		child := exec.Command(os.Args[0], "-test.run=TestFakeRpicamHelper")
		child.Env = append(os.Environ(), "TINYGO_TEST_FAKE_RPICAM=grandchild")
		child.Stdout = os.Stdout
		if err := child.Start(); err != nil {
			os.Exit(3)
		}
		if pidFile := os.Getenv("TINYGO_TEST_PID_FILE"); pidFile != "" {
			_ = os.WriteFile(pidFile, []byte(fmt.Sprintf("%d %d", os.Getpid(), child.Process.Pid)), 0o600)
		}
		frame := makeUniformI420(64, 4, 100, 128, 128)
		_, _ = os.Stdout.Write(frame)
		sigCh := make(chan os.Signal, 1)
		signal.Notify(sigCh, syscall.SIGINT)
		<-sigCh
	case "grandchild":
		signal.Ignore(syscall.SIGTERM)
		sigCh := make(chan os.Signal, 1)
		signal.Notify(sigCh, syscall.SIGINT)
		<-sigCh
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
			Bin: wrapper, Width: 64, Height: 4, FPS: 30, RotateDeg: 180,
		}, &slot)
	}()

	wctx, wcancel := context.WithTimeout(context.Background(), 3*time.Second)
	defer wcancel()
	f, _, ok := slot.WaitAcquire(wctx, 0)
	if !ok || f.W != 64 || f.H != 4 || absDiff(f.Pix[0], 200) > 2 {
		t.Fatalf("WaitAcquire got ok=%v frame=%+v", ok, f)
	}
	cancel()
	select {
	case err := <-errCh:
		if !errors.Is(err, context.Canceled) {
			t.Fatalf("expected context.Canceled, got %v", err)
		}
	case <-time.After(3 * time.Second):
		t.Fatal("CaptureRpicam did not exit promptly")
	}
}

func TestCaptureRpicamPropagatesStderrOnCrash(t *testing.T) {
	if runtime.GOOS == "windows" {
		t.Skip("shell wrapper test requires unix")
	}
	wrapper := makeFakeRpicamWrapper(t, "crash", "")
	var slot FrameSlot
	err := CaptureRpicam(context.Background(), RpicamOptions{
		Bin: wrapper, Width: 64, Height: 4, FPS: 30,
	}, &slot)
	if err == nil || !strings.Contains(err.Error(), "no cameras available") {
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
			Bin: wrapper, Width: 64, Height: 4, FPS: 30, StopGrace: 100 * time.Millisecond,
		}, &slot)
	}()

	wctx, wcancel := context.WithTimeout(context.Background(), 3*time.Second)
	defer wcancel()
	if _, _, ok := slot.WaitAcquire(wctx, 0); !ok {
		t.Fatal("timed out waiting for stubborn fake rpicam ready frame")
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
