//go:build !stm32 || !stm32f103

package oleddma

import "github.com/zombie-k/tinygo/firmware/internal/drivers/i2cbus"

// startDMA 非 F103：退化为整帧阻塞 I2C 发送（便于语法检查 / 其他目标）。
// 调用方 beginFlush 已持锁；此处传完后 Unlock。
func (d *Device) startDMA(flushIdx uint8) bool {
	stubActive = d
	d.busy.Set(1)
	src := &d.frames[flushIdx]
	src.ctrl = 0x40
	payload := make([]byte, 1+BufLen)
	payload[0] = 0x40
	copy(payload[1:], src.pix[:])
	_ = d.i2c.Tx(d.addr, payload, nil)
	if d.busy.Get() != 0 {
		d.busy.Set(0)
		i2cbus.Unlock()
	}
	return true
}
