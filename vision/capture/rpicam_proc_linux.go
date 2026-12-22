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

// rpicamLockThread 将当前协程固定到单个 OS 线程直到调用方解锁，
// 避免 Linux PR_SET_PDEATHSIG 因创建子进程的 Go 线程退出而误触发。
func rpicamLockThread() func() {
	runtime.LockOSThread()
	return runtime.UnlockOSThread
}

func killRpicamProcess(cmd *exec.Cmd, sig syscall.Signal) {
	if cmd == nil || cmd.Process == nil {
		return
	}
	// Setpgid=true 使子进程成为新进程组组长（pgid == pid），负 PID 信号同步覆盖子进程树。
	_ = syscall.Kill(-cmd.Process.Pid, sig)
}
