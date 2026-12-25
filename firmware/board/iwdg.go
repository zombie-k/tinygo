//go:build stm32 && stm32f103

// 本文件实现 STM32F103 独立看门狗（IWDG，内部 40 kHz LSI 时钟）与 RCC_CSR 复位原因读取。
// 启动期（如 MPU 静止校准）不应开启看门狗；应在进入 10ms 主循环前调用 EnableWatchdog，
// 并在每拍末尾调用 FeedWatchdog。
package board

import (
	"runtime/volatile"
	"unsafe"
)

const (
	iwdgBase uintptr = 0x40003000
	iwdgKR           = iwdgBase + 0x00
	iwdgPR           = iwdgBase + 0x04
	iwdgRLR          = iwdgBase + 0x08
	iwdgSR           = iwdgBase + 0x0C

	iwdgKeyReload uint32 = 0xAAAA
	iwdgKeyEnable uint32 = 0xCCCC
	iwdgKeyUnlock uint32 = 0x5555

	// PR=4 -> 64 分频：LSI(40 kHz)/64 = 625 Hz（每 tick 约 1.6 ms），12 位 RLR 覆盖 1.6..6552 ms。
	iwdgPrescaler64 uint32 = 4
	iwdgTicksPerSec uint32 = 625

	rccCSR        uintptr = 0x40021024
	rccCSRRMVF    uint32  = 1 << 24
	rccCSRPinRst  uint32  = 1 << 26
	rccCSRPorRst  uint32  = 1 << 27
	rccCSRSftRst  uint32  = 1 << 28
	rccCSRIWDGRst uint32  = 1 << 29
	rccCSRWWDGRst uint32  = 1 << 30
	rccCSRLPwrRst uint32  = 1 << 31
)

// TakeResetReason 读取并清除 RCC_CSR 复位标志，返回简短原因标签。
func TakeResetReason() string {
	csr := (*volatile.Register32)(unsafe.Pointer(rccCSR))
	v := csr.Get()
	csr.Set(v | rccCSRRMVF)
	switch {
	case v&rccCSRIWDGRst != 0:
		return "IWDG"
	case v&rccCSRWWDGRst != 0:
		return "WWDG"
	case v&rccCSRPorRst != 0:
		return "POR"
	case v&rccCSRSftRst != 0:
		return "SFT"
	case v&rccCSRLPwrRst != 0:
		return "LPWR"
	case v&rccCSRPinRst != 0:
		return "PIN"
	default:
		return "NONE"
	}
}

// EnableWatchdog 启动 STM32F103 独立看门狗，timeoutMs 夹紧在 [50, 6000] ms。
// 一旦启动无法在软件中关闭，调用方必须在进入主循环前调用并按周期喂狗。
func EnableWatchdog(timeoutMs uint32) {
	if timeoutMs < 50 {
		timeoutMs = 50
	} else if timeoutMs > 6000 {
		timeoutMs = 6000
	}
	reload := timeoutMs * iwdgTicksPerSec / 1000
	if reload < 1 {
		reload = 1
	} else if reload > 4095 {
		reload = 4095
	}

	kr := (*volatile.Register32)(unsafe.Pointer(iwdgKR))
	pr := (*volatile.Register32)(unsafe.Pointer(iwdgPR))
	rlr := (*volatile.Register32)(unsafe.Pointer(iwdgRLR))
	sr := (*volatile.Register32)(unsafe.Pointer(iwdgSR))

	kr.Set(iwdgKeyEnable)
	kr.Set(iwdgKeyUnlock)
	for i := 0; i < 100_000 && sr.Get()&0x03 != 0; i++ {
	}

	pr.Set(iwdgPrescaler64)
	rlr.Set(reload)
	for i := 0; i < 100_000 && sr.Get()&0x03 != 0; i++ {
	}

	kr.Set(iwdgKeyReload)
}

// FeedWatchdog 刷新 IWDG 计数器；主循环每拍调用一次。
func FeedWatchdog() {
	kr := (*volatile.Register32)(unsafe.Pointer(iwdgKR))
	kr.Set(iwdgKeyReload)
}
