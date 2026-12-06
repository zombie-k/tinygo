//go:build stm32 && stm32f103

// 本文件实现 STM32F103 独立看门狗（IWDG），使用内部低速时钟 LSI（约 40 kHz），
// 独立于主时钟与主循环。一旦主循环因 I2C/外设异常或未知死循环卡死超过设定时间，
// IWDG 自动复位 MCU，防止电机保持最后一次 PWM 失控。
// 注意：启动期（如 MPU 2 秒校准）不应开启看门狗；应在进入 10ms 主循环前调用
// EnableWatchdog，并在主循环每拍调用 FeedWatchdog。
package board

import (
	"runtime/volatile"
	"unsafe"
)

const (
	iwdgBase uintptr = 0x40003000
	iwdgKR           = iwdgBase + 0x00 // 键寄存器
	iwdgPR           = iwdgBase + 0x04 // 预分频寄存器
	iwdgRLR          = iwdgBase + 0x08 // 重装载寄存器
	iwdgSR           = iwdgBase + 0x0C // 状态寄存器（bit0=PVU, bit1=RVU）

	iwdgKeyReload uint32 = 0xAAAA // 喂狗
	iwdgKeyEnable uint32 = 0xCCCC // 启动看门狗
	iwdgKeyUnlock uint32 = 0x5555 // 解锁 PR/RLR 写入

	// PR=4 对应 64 分频：LSI(40 kHz) / 64 = 625 Hz（每 tick 约 1.6 ms），
	// 12 位 RLR 最大 4095，覆盖约 1.6 ms .. 6552 ms。
	iwdgPrescaler64 uint32 = 4
	iwdgTicksPerSec uint32 = 625

	// RCC_CSR：STM32F103 复位原因标志寄存器（RM0008 §7.3.10）
	rccCSR        uintptr = 0x40021024
	rccCSRRMVF    uint32  = 1 << 24 // 写 1 清除全部复位标志
	rccCSRPinRst  uint32  = 1 << 26 // 外部 NRST 复位
	rccCSRPorRst  uint32  = 1 << 27 // 上电 / 欠压掉电复位（POR/PDR）
	rccCSRSftRst  uint32  = 1 << 28 // 软件复位
	rccCSRIWDGRst uint32  = 1 << 29 // 独立看门狗超时复位
	rccCSRWWDGRst uint32  = 1 << 30 // 窗口看门狗复位
	rccCSRLPwrRst uint32  = 1 << 31 // 低功耗管理复位
)

// TakeResetReason 读取并清除 STM32F103 的 RCC_CSR 复位标志，返回简短原因标签，
// 用于区分真断电欠压（POR）、看门狗卡死（IWDG）、NRST 干扰（PIN）与软复位（SFT）。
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

// EnableWatchdog 启动 STM32F103 独立看门狗。timeoutMs 夹紧在 [50, 6000] ms。
// 一旦启动无法在软件内关闭，直到芯片复位；调用方必须在进入主循环前调用并每拍喂狗。
func EnableWatchdog(timeoutMs uint32) {
	if timeoutMs < 50 {
		timeoutMs = 50
	}
	if timeoutMs > 6000 {
		timeoutMs = 6000
	}
	reload := timeoutMs * iwdgTicksPerSec / 1000
	if reload < 1 {
		reload = 1
	}
	if reload > 4095 {
		reload = 4095
	}

	kr := (*volatile.Register32)(unsafe.Pointer(iwdgKR))
	pr := (*volatile.Register32)(unsafe.Pointer(iwdgPR))
	rlr := (*volatile.Register32)(unsafe.Pointer(iwdgRLR))
	sr := (*volatile.Register32)(unsafe.Pointer(iwdgSR))

	// 1. 启动 IWDG（硬件自动打开 LSI 时钟），随后解锁并等待 LSI 域同步
	kr.Set(iwdgKeyEnable)
	kr.Set(iwdgKeyUnlock)
	for i := 0; i < 100_000 && sr.Get()&0x03 != 0; i++ {
	}

	// 2. 写入 64 分频与重装载值，等待 PVU/RVU 清零完成跨时钟域同步
	pr.Set(iwdgPrescaler64)
	rlr.Set(reload)
	for i := 0; i < 100_000 && sr.Get()&0x03 != 0; i++ {
	}

	// 3. 装载新重装载值到计数器
	kr.Set(iwdgKeyReload)
}

// FeedWatchdog 刷新 IWDG 计数器，防止超时复位；主循环每拍调用一次。
func FeedWatchdog() {
	kr := (*volatile.Register32)(unsafe.Pointer(iwdgKR))
	kr.Set(iwdgKeyReload)
}
