//go:build stm32 && stm32f103

package oleddma

import (
	"device/stm32"
	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"runtime/interrupt"
	"unsafe"
)

var (
	dmaActive *Device
	dmaOnce   uint8
	dmaIntr   interrupt.Interrupt
)

func (d *Device) startDMA(flushIdx uint8) bool {
	src := &d.frames[flushIdx]
	src.ctrl = 0x40

	// 标记忙（ISR 清除）
	d.busy.Set(1)
	dmaActive = d

	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)

	ch := &stm32.DMA1.CH[5] // Channel 6 → I2C1_TX
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)

	// 清除 Ch6 全部标志
	stm32.DMA1.IFCR.Set(0x0F << 20)

	ch.PAR.Set(uint32(uintptr(unsafe.Pointer(&stm32.I2C1.DR))))
	ch.MAR.Set(uint32(uintptr(unsafe.Pointer(&src.ctrl))))
	ch.NDTR.Set(uint32(1 + BufLen)) // 0x40 + 1024

	// DIR=mem→periph, MINC, PL=high, TCIE
	var cr uint32
	cr |= stm32.DMA_CH_CR_DIR
	cr |= stm32.DMA_CH_CR_MINC
	cr |= 2 << stm32.DMA_CH_CR_PL_Pos
	cr |= stm32.DMA_CH_CR_TCIE
	ch.CR.Set(cr)

	ensureDMAIRQ()

	stm32.I2C1.CR2.SetBits(stm32.I2C_CR2_DMAEN)

	if !i2cStartWrite(uint8(d.addr)) {
		// 启动失败：清理（锁由 beginFlush 释放）
		ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
		stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
		d.busy.Set(0)
		return false
	}

	ch.CR.SetBits(stm32.DMA_CH_CR_EN)
	return true
}

func ensureDMAIRQ() {
	if dmaOnce != 0 {
		return
	}
	dmaOnce = 1
	dmaIntr = interrupt.New(stm32.IRQ_DMA1_Channel6, func(interrupt.Interrupt) {
		dma1Channel6ISR()
	})
	dmaIntr.SetPriority(0x40)
	dmaIntr.Enable()
}

func dma1Channel6ISR() {
	stm32.DMA1.IFCR.Set(0x0F << 20)

	ch := &stm32.DMA1.CH[5]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)

	// 等最后字节移出再 STOP
	for i := 0; i < 20000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_BTF) {
			break
		}
	}
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)

	// 若已被 RunControl 抢占 Abort，busy 已为 0，勿重复 Unlock
	if dmaActive != nil && dmaActive.busy.Get() != 0 {
		dmaActive.busy.Set(0)
		i2cbus.Unlock()
	}
}

func i2cStartWrite(addr7 uint8) bool {
	// 总线空闲
	for i := 0; i < 50000; i++ {
		if !stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) {
			break
		}
		if i == 49999 {
			return false
		}
	}

	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_START)
	for i := 0; i < 50000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_SB) {
			break
		}
		if i == 49999 {
			return false
		}
	}

	_ = stm32.I2C1.SR1.Get()
	stm32.I2C1.DR.Set(uint32(addr7 << 1)) // write

	for i := 0; i < 50000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_AF) {
			stm32.I2C1.SR1.ClearBits(stm32.I2C_SR1_AF)
			stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
			return false
		}
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_ADDR) {
			break
		}
		if i == 49999 {
			return false
		}
	}
	_ = stm32.I2C1.SR1.Get()
	_ = stm32.I2C1.SR2.Get()

	for i := 0; i < 50000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_TxE) {
			return true
		}
	}
	return false
}
