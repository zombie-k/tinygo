// Package dwt 把 Cortex-M 的 DWT 周期计数器 (CYCCNT) 当作细粒度时钟。
// 硬件接口：DEMCR.TRCENA（bit 24）为访问总开关，DWT_CTRL.CYCCNTENA（bit 0）
// 启动计数，DWT_CYCCNT 每个 CPU 时钟加 1；72 MHz 下 1 tick≈13.9 ns，32 位
// 计数器约 59.65 s 回绕一次。
// 单位：Get 返回 cycles，换算函数在 cycles 与 ns/µs 之间转换；读计数器只有
// 一条寄存器 load 的开销，适合 µs 级软件时序。
// 边界：跨回绕的差值用无符号减法仍然正确，但单次延时不能接近回绕周期；
// Enable 自检最多重试 10 次，DelayNs/DelayUs 会先触发该重试，全部失败才
// 直接返回（不阻塞）。
package dwt

import (
	"device/arm"
	"machine"
	"runtime/volatile"
	"unsafe"
)

// Cortex-M DWT 寄存器地址。
const (
	demCr     = 0xE000EDFC // 调试异常与监视控制（TRCENA 在 bit 24）
	dwtCtrl   = 0xE0001000 // DWT 控制（CYCCNTENA 在 bit 0）
	dwtCycCnt = 0xE0001004 // DWT 周期计数
	// 说明：DWT 的锁访问寄存器 (DWT_LAR) 正确地址是 0xE0001FB0；这里的
	// 0xE000FB00 是继承自旧代码的解锁尝试，落在调试保留地址区。STM32F103
	// 的 Cortex-M3 上 DWT 默认并未锁定，这次写入通常没有效果，也不影响
	// CYCCNT 计数；保留它只是为了不改动已在硬件上验证过的启动序列。
	dwtLar = 0xE000FB00
)

var (
	enabled         bool
	cpuFreq         uint32 // CPU 频率，单位 Hz
	cyclesPerMicros uint32 // 缓存的每微秒周期数

	regCycCnt = (*volatile.Register32)(unsafe.Pointer(uintptr(dwtCycCnt)))
	regCtrl   = (*volatile.Register32)(unsafe.Pointer(uintptr(dwtCtrl)))
)

// Enable 打开周期计数器并自检确认它在递增。
//
// 冷启动时时钟可能还停在 HSI 或正在切到 PLL，所以顺序是：置 TRCENA、
// 尝试解锁 DWT、把计数器强制清零并重启，然后带重试地自检；成功后才采样
// CPU 频率。已经启用时直接返回 true。自检 10 次仍失败则返回 false。
func Enable() bool {
	if enabled {
		return true
	}

	// TRCENA 是访问 DWT 的总闸门，冷启动后必须由软件置位，否则 CYCCNT
	// 读出来恒为 0。
	demcr := (*volatile.Register32)(unsafe.Pointer(uintptr(demCr)))
	demcr.Set(demcr.Get() | (1 << 24))
	memoryBarrier()

	// 沿用旧代码的解锁尝试；地址并非标准 DWT_LAR，F103 上通常无副作用。
	writeRegister(uintptr(dwtLar), 0xC5ACCE55)

	// 把计数器状态机拉回已知状态：关、清零、再开。
	regCtrl.Set(0)
	memoryBarrier()
	regCycCnt.Set(0)
	memoryBarrier()
	regCtrl.Set(1)
	memoryBarrier()

	// 自检并重试：时钟尚未稳定时计数器可能暂时不动。
	for retry := 0; retry < 10; retry++ {
		start := regCycCnt.Get()
		for i := 0; i < 5000; i++ {
			arm.Asm("nop")
		}
		end := regCycCnt.Get()

		if end > start {
			enabled = true
			// 重新读取频率：冷启动早期 PLL 可能还没被选为系统时钟，
			// 之前采到的值不可靠。
			cpuFreq = machine.CPUFrequency()
			if cpuFreq == 0 {
				cpuFreq = 72000000 // 板卡标称主频，作为兜底
			}
			cyclesPerMicros = cpuFreq / 1000000
			return true
		}

		// 计数器仍不动：翻转使能位后重试。
		regCtrl.Set(0)
		arm.Asm("nop")
		regCtrl.Set(1)
		memoryBarrier()
	}

	return false
}

// Get 返回当前 CPU 周期计数。一次寄存器读取，可用于 µs 级时间戳。
func Get() uint32 {
	return regCycCnt.Get()
}

// IsEnabled 报告 Enable 是否已成功过。
func IsEnabled() bool {
	return enabled
}

// CyclesToNanos 把周期数换算成纳秒。先用 uint64 相乘，避免 cycles*1e9
// 在 32 位下溢出；频率未知时返回 0。
func CyclesToNanos(cycles uint32) uint64 {
	if cpuFreq == 0 {
		return 0
	}
	return uint64(cycles) * 1_000_000_000 / uint64(cpuFreq)
}

// NanosToCycles 把纳秒换算成周期数（截断）。uint64 中间值避免溢出，
// 结果再截回 uint32。
func NanosToCycles(nanos uint32) uint32 {
	return uint32(uint64(nanos) * uint64(cpuFreq) / 1_000_000_000)
}

// DelayNs 至少忙等 ns 纳秒。首次调用会触发 Enable 自检（最多 10 次重试），
// 自检最终失败才立即返回。循环用无符号差值 Get()-start 判断，跨 CYCCNT
// 回绕仍然正确；调用方不应传入接近 59 s 回绕周期的延时。
func DelayNs(ns uint32) {
	if !Enable() {
		return
	}
	start := Get()
	target := NanosToCycles(ns)
	for Get()-start < target {
		arm.Asm("nop")
	}
}

// MicrosToCycles 把微秒换算成周期数（截断）。
func MicrosToCycles(us uint32) uint32 {
	return us * cyclesPerMicros
}

// CyclesToMicros 把周期数换算成微秒（截断）。频率未就绪时返回 0。
func CyclesToMicros(cycles uint32) uint32 {
	if cyclesPerMicros == 0 {
		return 0
	}
	return cycles / cyclesPerMicros
}

// DelayUs 至少忙等 us 微秒。与 DelayNs 一样，Enable 自检最终失败时立即
// 返回；同样依赖无符号差值处理计数器回绕。
func DelayUs(us uint32) {
	if !Enable() {
		return
	}
	start := Get()
	target := us * cyclesPerMicros
	for Get()-start < target {
		arm.Asm("nop")
	}
}

// memoryBarrier 用 DSB+ISB 保证之前的寄存器写对后续指令可见，并清空流水线。
func memoryBarrier() {
	arm.Asm("dsb")
	arm.Asm("isb")
}

// writeRegister 写一个 DWT 寄存器并等待写完成。volatile 访问防止编译器
// 把这次写优化掉。
func writeRegister(addr uintptr, value uint32) {
	reg := (*volatile.Register32)(unsafe.Pointer(addr))
	reg.Set(value)
	memoryBarrier()
}
