//go:build !stm32 || !stm32f103

package oleddma

import "github.com/zombie-k/tinygo/firmware/internal/drivers/i2cbus"

// AbortDMA 非 F103：若有进行中的伪 DMA（阻塞路径极少并发），清 busy 并 Unlock。
func AbortDMA() {
	abortActiveDMA()
}

var stubActive *Device

func abortActiveDMA() {
	d := stubActive
	if d == nil || d.busy.Get() == 0 {
		return
	}
	d.busy.Set(0)
	i2cbus.Unlock()
}
