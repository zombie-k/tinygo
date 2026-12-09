//go:build stm32 && stm32f103

package i2cbus

import "device/stm32"

// waitHardwareIdle 等待 I2C1 完成物理 STOP 且总线空闲（CR1.STOP==0 && SR2.BUSY==0）。
// 72MHz 下约 2ms 上限；若超时说明从机（如被半字节掐断的 SSD1306）拉死 SDA，
// 返回 false 触发 busRecover（SWRST + 9-clock 解锁）。
func waitHardwareIdle() bool {
	for i := 0; i < 20_000; i++ {
		if !stm32.I2C1.CR1.HasBits(stm32.I2C_CR1_STOP) &&
			!stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) {
			return true
		}
	}
	return false
}
