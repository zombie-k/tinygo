//go:build !stm32 || !stm32f103

package oled

import "github.com/zombie-k/tinygo/firmware/driver/i2cbus"

// startPageDMA 非 F103：退化为栈缓冲阻塞发送单页 129B（零堆分配，便于语法检查 / 其他目标）。
// 调用方 beginPageFlush 已持锁；此处传完后 Unlock。
func (d *Device) startPageDMA(page uint8) bool {
	stubActive = d
	d.busy.Set(1)
	var payload [PAGE_DMA_LEN]byte
	payload[0] = 0x40
	copy(payload[1:], d.pages[page].pix[:])
	_ = d.i2c.Tx(d.addr, payload[:], nil)
	if d.busy.Get() != 0 {
		d.busy.Set(0)
		i2cbus.Unlock()
	}
	return true
}
