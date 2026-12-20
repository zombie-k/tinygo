//go:build tinygo

// 本文件负责启动早期的调试口复用配置。STM32F103 复位后 PA15/PB3/PB4 默认
// 复用为 JTAG（JTDI/JTDO/NJTRST），而本板把它们用作 Tracking1..3，必须先
// 调用 DisableJTAG 才能当普通 GPIO。操作只改 AFIO_MAPR 的 SWJ_CFG 位，
// 保留 SWD（PA13/PA14），烧录与调试不受影响。
// 寄存器操作绕过 machine 驱动：直接 volatile 读写，避免编译器优化掉。
// 并发/调用时机：仅在单线程初始化阶段调用一次；必须先开 AFIO 时钟，
// 否则对 MAPR 的写入不会生效。
package board

import (
	"runtime/volatile"
	"unsafe"
)

const (
	// RCC_APB2ENR：APB2 外设时钟使能，bit0 = AFIOEN
	RCC_APB2ENR = 0x40021018 // RCC_APB2ENR 寄存器地址
	// AFIO_MAPR：复用功能重映射，bit26:24 = SWJ_CFG
	AFIO_MAPR = 0x40010004 // AFIO_MAPR 寄存器地址
)

// DisableJTAG 关闭 JTAG-DP 但保留 SW-DP，从而释放 PA15(JTDI)、PB3(JTDO)、
// PB4(NJTRST) 作为普通 GPIO（本板用作 Tracking1..3）。
//
// 原理：先置位 RCC_APB2ENR.AFIOEN 开启 AFIO 时钟，再把 AFIO_MAPR 的
// SWJ_CFG[2:0] 写成 010b（JTAG-DP disabled + SW-DP enabled）；PA13(SWDIO)
// 与 PA14(SWCLK) 继续用于 SWD 调试。SWJ_CFG 是只写位、回读为 0，
// 读-改-写不会破坏 MAPR 的其他重映射位。重复调用无副作用。
func DisableJTAG() {
	// 1. 开启 AFIO（复用功能 IO）时钟：RCC_APB2ENR 的 bit0 是 AFIOEN。
	//    volatile 写确保该副作用不会被编译器省略。
	rccReg := (*volatile.Register32)(unsafe.Pointer(uintptr(RCC_APB2ENR)))
	rccReg.Set(rccReg.Get() | (1 << 0))

	// 2. 修改 AFIO_MAPR 的 SWJ_CFG 位（bit26:24），采用读-改-写。
	afioReg := (*volatile.Register32)(unsafe.Pointer(uintptr(AFIO_MAPR)))
	current := afioReg.Get()

	// 先清除原有 SWJ_CFG 配置（清零 bit24~26）：
	// 0b111 << 24 = 0x07000000。
	current &^= 7 << 24

	// 再写入 010b（2 << 24）：关闭 JTAG，保留 SWD。
	current |= 2 << 24

	// 写回寄存器后立即生效；此后 PA15/PB3/PB4 可被 GPIO 驱动接管。
	afioReg.Set(current)
}
