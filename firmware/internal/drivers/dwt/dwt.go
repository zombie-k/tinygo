// Package dwt exposes the Cortex-M DWT cycle counter as a fine-grained clock.
//
// Reading CYCCNT costs one register load (a few nanoseconds). At 72 MHz one
// tick is about 13.9 ns. The counter is 32 bits and wraps roughly every 60 s.
package dwt

import (
	"device/arm"
	"machine"
	"runtime/volatile"
	"unsafe"
)

// Cortex-M DWT registers.
const (
	demCr     = 0xE000EDFC // debug exception and monitor control
	dwtCtrl   = 0xE0001000 // DWT control
	dwtCycCnt = 0xE0001004 // DWT cycle count
	dwtLar    = 0xE000FB00 // DWT lock access
)

var (
	enabled         bool
	cpuFreq         uint32 // CPU frequency in Hz
	cyclesPerMicros uint32 // cached cycles per microsecond

	regCycCnt = (*volatile.Register32)(unsafe.Pointer(uintptr(dwtCycCnt)))
	regCtrl   = (*volatile.Register32)(unsafe.Pointer(uintptr(dwtCtrl)))
)

// Enable turns on the cycle counter and verifies that it advances.
//
// The sequence handles a cold start: TRCENA is asserted, the DWT lock is
// opened, the counter is forcibly reset and restarted, and the self-check is
// retried to cover the HSI -> HSE -> PLL clock switch. It returns true once
// the counter is running and the CPU frequency has been sampled.
func Enable() bool {
	if enabled {
		return true
	}

	// TRCENA is the global gate for accessing DWT; it must be set by hand
	// after a cold boot.
	demcr := (*volatile.Register32)(unsafe.Pointer(uintptr(demCr)))
	demcr.Set(demcr.Get() | (1 << 24))
	memoryBarrier()

	// Cortex-M3 requires software unlock of the DWT.
	writeRegister(uintptr(dwtLar), 0xC5ACCE55)

	// Force the counter state machine into a known state: off, zero, on.
	regCtrl.Set(0)
	memoryBarrier()
	regCycCnt.Set(0)
	memoryBarrier()
	regCtrl.Set(1)
	memoryBarrier()

	// Self-check with retries; the clock may still be ramping up.
	for retry := 0; retry < 10; retry++ {
		start := regCycCnt.Get()
		for i := 0; i < 5000; i++ {
			arm.Asm("nop")
		}
		end := regCycCnt.Get()

		if end > start {
			enabled = true
			// Re-read the frequency: at cold start the PLL may not have
			// been selected yet when the previous value was sampled.
			cpuFreq = machine.CPUFrequency()
			if cpuFreq == 0 {
				cpuFreq = 72000000
			}
			cyclesPerMicros = cpuFreq / 1000000
			return true
		}

		// Still stuck: toggle the enable bit and retry.
		regCtrl.Set(0)
		arm.Asm("nop")
		regCtrl.Set(1)
		memoryBarrier()
	}

	return false
}

// Get returns the current CPU cycle count.
func Get() uint32 {
	return regCycCnt.Get()
}

// IsEnabled reports whether Enable has succeeded.
func IsEnabled() bool {
	return enabled
}

// CyclesToNanos converts a cycle count to nanoseconds.
func CyclesToNanos(cycles uint32) uint64 {
	if cpuFreq == 0 {
		return 0
	}
	return uint64(cycles) * 1_000_000_000 / uint64(cpuFreq)
}

// NanosToCycles converts nanoseconds to a cycle count.
func NanosToCycles(nanos uint32) uint32 {
	return uint32(uint64(nanos) * uint64(cpuFreq) / 1_000_000_000)
}

// DelayNs busy-waits for at least ns nanoseconds.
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

// MicrosToCycles converts microseconds to a cycle count.
func MicrosToCycles(us uint32) uint32 {
	return us * cyclesPerMicros
}

// CyclesToMicros converts a cycle count to microseconds (truncating).
func CyclesToMicros(cycles uint32) uint32 {
	if cyclesPerMicros == 0 {
		return 0
	}
	return cycles / cyclesPerMicros
}

// DelayUs busy-waits for at least us microseconds.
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

// memoryBarrier orders register writes before subsequent instruction fetches.
func memoryBarrier() {
	arm.Asm("dsb")
	arm.Asm("isb")
}

// writeRegister writes a DWT register and waits for the write to complete.
func writeRegister(addr uintptr, value uint32) {
	reg := (*volatile.Register32)(unsafe.Pointer(addr))
	reg.Set(value)
	memoryBarrier()
}
