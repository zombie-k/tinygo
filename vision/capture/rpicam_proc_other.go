//go:build !linux

package capture

import (
	"os/exec"
	"syscall"
)

func rpicamSysProcAttr() *syscall.SysProcAttr {
	return nil
}

func rpicamLockThread() func() {
	return func() {}
}

func killRpicamProcess(cmd *exec.Cmd, sig syscall.Signal) {
	if cmd == nil || cmd.Process == nil {
		return
	}
	if sig == syscall.SIGKILL {
		_ = cmd.Process.Kill()
		return
	}
	_ = cmd.Process.Signal(sig)
}
