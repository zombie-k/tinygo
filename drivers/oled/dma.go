//go:build tinygo

package oled

import (
	"device/stm32"
	"unsafe"
)

/*
================================================================================
OLED DMA 刷屏（STM32F103 + I2C1_TX / DMA1_Channel6）
================================================================================
传输内容：1031 字节 = [0x40, 0x21,0,127, 0x22,0,7, 1024 字节显存]
  1. CPU 发送 0x40（第一个控制字节）；
  2. DMA 从 buf[1] 开始搬运剩余 1030 字节到 I2C1_DR；
  3. 发送完成后等待 BTF，发 STOP，清 busy。
--------------------------------------------------------------------------------
采用轮询 TCIF6，不用 DMA 中断，避免与 TinyGo 运行时/其他 IRQ 冲突。
Flush 启动后立即返回；Busy/pollDMA 在下一帧前收尾。
================================================================================
*/

const dmaChannel = 5 // DMA1_Channel6 对应数组下标 5

func (o *SSD1306) initDMA() bool {
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)
	ch := &stm32.DMA1.CH[dmaChannel]
	ch.PAR.Set(uint32(uintptr(unsafe.Pointer(&stm32.I2C1.DR))))
	// DIR=1(Mem->Periph), MINC=1(地址递增), PL=2(高优先级), 不开 TCIE
	ch.CR.Set(stm32.DMA_CH_CR_DIR |
		stm32.DMA_CH_CR_MINC |
		(2 << stm32.DMA_CH_CR_PL_Pos))
	return true
}

func (o *SSD1306) waitI2CIdle() bool {
	for i := 0; i < 100000; i++ {
		if !stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) {
			return true
		}
	}
	return false
}

func (o *SSD1306) waitSR1(bit uint32) bool {
	for i := 0; i < 100000; i++ {
		if stm32.I2C1.SR1.HasBits(bit) {
			return true
		}
	}
	return false
}

// startDMA 启动一次非阻塞 DMA 传输。
func (o *SSD1306) startDMA(index uint8) bool {
	buf := &o.bufs[index]
	if !o.waitI2CIdle() {
		return false
	}
	ch := &stm32.DMA1.CH[dmaChannel]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF6)

	ch.MAR.Set(uint32(uintptr(unsafe.Pointer(&buf[1]))))
	ch.NDTR.Set(uint32(frameLen - 1))
	ch.CR.Set(stm32.DMA_CH_CR_DIR |
		stm32.DMA_CH_CR_MINC |
		(2 << stm32.DMA_CH_CR_PL_Pos))
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)

	o.busy = true
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_START)
	if !o.waitSR1(stm32.I2C_SR1_SB) {
		o.busy = false
		return false
	}
	stm32.I2C1.DR.Set(uint32(o.addr << 1))
	if !o.waitSR1(stm32.I2C_SR1_ADDR) {
		o.busy = false
		return false
	}
	_ = stm32.I2C1.SR2.Get()

	// 第一个字节 0x40 由 CPU 发送，DMA 接力 buf[1:]。
	stm32.I2C1.DR.Set(uint32(buf[0]))
	ch.CR.SetBits(stm32.DMA_CH_CR_EN)
	stm32.I2C1.CR2.SetBits(stm32.I2C_CR2_DMAEN)
	return true
}

// pollDMA 检查并收尾已完成的 DMA；未完成返回 false。
func (o *SSD1306) pollDMA() bool {
	if !o.busy {
		return true
	}
	if !stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF6) {
		return false
	}
	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF6)
	ch := &stm32.DMA1.CH[dmaChannel]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)

	for i := 0; i < 100000; i++ {
		if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_BTF) {
			break
		}
	}
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
	o.busy = false
	return true
}
