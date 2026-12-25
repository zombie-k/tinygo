//go:build linux

package capture

import (
	"os/exec"
	"runtime"
	"syscall"
)

func rpicamSysProcAttr() *syscall.SysProcAttr {
	return &syscall.SysProcAttr{
		Setpgid:   true,
		Pdeathsig: syscall.SIGTERM,
	}
}

// rpicamLockThread 固定当前协程到 OS 线程，防止 Linux PR_SET_PDEATHSIG 因 Go 线程退出误杀子进程。
func rpicamLockThread() func() {
	runtime.LockOSThread()
	return runtime.UnlockOSThread
}

func killRpicamProcess(cmd *exec.Cmd, sig syscall.Signal) {
	if cmd == nil || cmd.Process == nil {
		return
	}
	if err := syscall.Kill(-cmd.Process.Pid, sig); err != nil {
		_ = cmd.Process.Signal(sig)
	}
}
