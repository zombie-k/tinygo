//go:build stm32 && stm32f103

package oled

import (
	"device/arm"
	"device/stm32"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"runtime/interrupt"
)

// AbortDMA —— 控制路径（舵机/MPU）抢占显示时调用。
//
// 正在进行的像素 DMA 被掐断：
//   - 屏幕可能停在半帧（花屏），下一帧 FlushAsync 会再设窗口并重传；
//   - 总线锁立刻 Unlock，让 RunControl 里的短事务马上能发。
//
// 为什么可以粗暴 STOP？
//
//	显示不是安全关键；控制延迟才是。残帧可接受。
func AbortDMA() {
	abortActiveDMA()
}

func abortActiveDMA() {
	// 关中断防止与 dma1Channel6ISR 并发操作 DMA/I2C 寄存器或二次 Unlock i2cbus。
	state := interrupt.Disable()
	d := dmaActive
	if d == nil || d.busy.Get() == 0 {
		interrupt.Restore(state)
		return
	}

	// 1) 停 DMA，不再往 DR 塞像素；同时清除 NVIC pending 位，防止恢复中断后幽灵 ISR 进入
	ch := &stm32.DMA1.CH[5]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
	stm32.DMA1.IFCR.Set(0x0F << 20)
	arm.ClearPendingIRQ(stm32.IRQ_DMA1_Channel6)

	// 2) 发 STOP，结束当前 I2C 写事务（从机侧丢掉未完成的一帧）
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)

	// 3) 清除可能残留的 AF / BERR / ARLO 错误位，避免总线卡死
	const errMask = stm32.I2C_SR1_AF | stm32.I2C_SR1_BERR | stm32.I2C_SR1_ARLO
	if stm32.I2C1.SR1.HasBits(errMask) {
		stm32.I2C1.SR1.ClearBits(errMask)
	}

	d.busy.Set(0)
	i2cbus.Unlock()
	interrupt.Restore(state)
}
