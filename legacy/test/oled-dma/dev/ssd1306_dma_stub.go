//go:build !stm32 || !stm32f103

package dev

// 非 stm32f103 构建上的 FlushDMA 退化实现（直接使用阻塞刷新）。
func (d *SSD1306I2C) FlushDMA() {
	d.FlushBlocking()
}
