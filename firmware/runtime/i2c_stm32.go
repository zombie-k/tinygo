//go:build stm32 && stm32f103

package runtime

import (
	"device/stm32"
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
)

var (
	i2c1SCL machine.Pin
	i2c1SDA machine.Pin
)

// InitI2C1 执行开机 9-clock 恢复、400 kHz 配置，并向 i2cbus 注册运行期硬件锁死自愈回调。
func InitI2C1(scl, sda machine.Pin) {
	i2c1SCL = scl
	i2c1SDA = sda
	oled.RecoverI2C(scl, sda)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       scl,
		SDA:       sda,
	})
	time.Sleep(50 * time.Millisecond)
	i2cbus.SetBusRecover(recoverI2C1Runtime)
}

func recoverI2C1Runtime() {
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_SWRST)
	stm32.I2C1.CR1.ClearBits(stm32.I2C_CR1_SWRST)
	oled.RecoverI2C(i2c1SCL, i2c1SDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       i2c1SCL,
		SDA:       i2c1SDA,
	})
}
