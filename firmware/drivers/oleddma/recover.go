//go:build tinygo

package oleddma

import (
	"machine"
	"time"
)

// RecoverI2C 用 GPIO 手动发 9 个 SCL 时钟并生成 STOP，解除从机把 SDA 拉低
// 造成的总线死锁。
//
// 典型场景：上一次固件在整帧传输中途复位/断电，SSD1306 仍停在某个字节的
// ACK 位并拉住 SDA；仅重新 Configure I2C 外设（SWRST）不会让从机释放总线，
// 下一次 Init 会直接失败。9 个时钟让从机移出剩余位，STOP 后总线回到空闲。
//
// 调用时机：必须在 machine.I2C1.Configure 之前，且在没有任何 I2C 事务时。
// 该函数只操作 SCL/SDA 两根 GPIO；结束后两脚保持高电平，随后 Configure
// 会把它们切回复用开漏。不要在正常刷屏过程中调用。
func RecoverI2C(scl, sda machine.Pin) {
	// 调用方必须在 I2C Configure 之前调用；GPIO 模式会覆盖复用功能。
	// 不直接写 I2C1 寄存器，避免在 I2C 时钟尚未使能时访问外设。
	scl.Configure(machine.PinConfig{Mode: machine.PinOutput})
	scl.Low()
	sda.Low()
	time.Sleep(5 * time.Microsecond)

	// 先释放 SDA（上拉输入），SCL 输出高；若 SDA 已高则无需恢复。
	scl.High()
	sda.Configure(machine.PinConfig{Mode: machine.PinInputPullup})
	time.Sleep(5 * time.Microsecond)

	// 最多 9 个时钟；一旦 SDA 被从机释放就提前结束。
	for i := 0; i < 9; i++ {
		if sda.Get() {
			break
		}
		scl.Low()
		time.Sleep(5 * time.Microsecond)
		scl.High()
		time.Sleep(5 * time.Microsecond)
	}

	// 生成 STOP：SCL 低时拉低 SDA，SCL 高时释放 SDA。
	scl.Low()
	time.Sleep(5 * time.Microsecond)
	sda.Configure(machine.PinConfig{Mode: machine.PinOutput})
	sda.Low()
	time.Sleep(5 * time.Microsecond)
	scl.High()
	time.Sleep(5 * time.Microsecond)
	sda.High()
	time.Sleep(5 * time.Microsecond)
}
