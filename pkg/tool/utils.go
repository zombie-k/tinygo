//go:build tinygo

package tool

import (
	"runtime/volatile"
	"unsafe"
)

const (
	// 寄存器基址和偏移量
	RccApb2Enr = 0x40021018 // RCC_APB2ENR 寄存器地址
	AfioMapr   = 0x40010004 // AFIO_MAPR 寄存器地址
)

// DisableJTAG 关闭 JTAG 但保留 SWD
// 从而释放 PA15 (JTDI), PB3 (JTDO), PB4 (NJTRST) 作为普通 GPIO 使用
func DisableJTAG() {
	// 1. 开启 AFIO (复用功能 IO) 时钟
	// RCC_APB2ENR 的第 0 位是 AFIOEN
	rccReg := (*volatile.Register32)(unsafe.Pointer(uintptr(RccApb2Enr)))
	rccReg.Set(rccReg.Get() | (1 << 0))

	// 2. 修改 AFIO_MAPR 寄存器的 SWJ_CFG 位 (第 24, 25, 26 位)
	afioReg := (*volatile.Register32)(unsafe.Pointer(uintptr(AfioMapr)))
	current := afioReg.Get()

	// 先清除原有的 SWJ_CFG 配置 (清零 24~26 位)
	// 0b111 << 24 = 0x07000000
	current &^= 7 << 24

	// 设置为 010 (即 2 << 24): 关闭 JTAG，开启 SWD
	current |= 2 << 24

	// 写入寄存器生效
	afioReg.Set(current)
}
