//go:build tinygo

// 本文件关闭 JTAG-DP 但保留 SW-DP，释放 PA15/PB3/PB4 供 5 路循迹传感器使用。
// 注意：AFIO_MAPR.SWJ_CFG 为只写位域（回读恒为 0），任何调用 TIM4.Channel 修改 MAPR
// 的操作之后都必须再次调用 DisableJTAG，防止 JTAG 被写回开启。
package board

import (
	"runtime/volatile"
	"unsafe"
)

const (
	rccAPB2ENR uintptr = 0x40021018 // bit0 = AFIOEN
	afioMAPR   uintptr = 0x40010004 // bit26:24 = SWJ_CFG
)

// DisableJTAG 将 AFIO_MAPR.SWJ_CFG 置为 010b（关闭 JTAG，保留 PA13/PA14 SWD）。
// 重复调用无副作用。
func DisableJTAG() {
	rccReg := (*volatile.Register32)(unsafe.Pointer(rccAPB2ENR))
	rccReg.Set(rccReg.Get() | (1 << 0))

	afioReg := (*volatile.Register32)(unsafe.Pointer(afioMAPR))
	cur := afioReg.Get()
	cur &^= 7 << 24
	cur |= 2 << 24
	afioReg.Set(cur)
}
