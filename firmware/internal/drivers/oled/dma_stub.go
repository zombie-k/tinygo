//go:build !tinygo

package oled

// 主机测试没有 STM32 寄存器，也没有真实 DMA；用空后端让 Flush 走阻塞
// I²C 回退，从而用 fake 总线验证整帧线上格式与错误处理。

// dmaState 在主机侧不保存任何硬件状态。
type dmaState struct{}

// initDMA 在主机上始终失败，Flush 因而走 I2C.Tx 阻塞路径。
func (d *Device) initDMA() bool { return false }

// startDMA 在主机上不可用。
func (d *Device) startDMA() bool { return false }

// pollDMA 在主机上没有在途传输，视为已完成。
func (d *Device) pollDMA() bool { return true }

// abortDMA 在主机上只需清除在途标志。
func (d *Device) abortDMA() {
	d.busy = false
	d.busyPolls = 0
}
