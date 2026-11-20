//go:build stm32 && stm32f103

package oleddma

import (
	"device/stm32"
	"github.com/zombie-k/tinygo/pkg/i2cbus"
)

// AbortDMA 高优先级控制抢占：立刻停 OLED DMA，释放总线。
// 可能造成当前帧花屏；下一帧 FlushAsync 再画完整。
func AbortDMA() {
	abortActiveDMA()
}

func abortActiveDMA() {
	d := dmaActive
	if d == nil || d.busy.Get() == 0 {
		return
	}

	ch := &stm32.DMA1.CH[5]
	ch.CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
	stm32.DMA1.IFCR.Set(0x0F << 20)

	// 尝试结束当前 I2C 事务
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
	// 清可能的 AF
	if stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_AF) {
		stm32.I2C1.SR1.ClearBits(stm32.I2C_SR1_AF)
	}

	d.busy.Set(0)
	i2cbus.Unlock()
}
