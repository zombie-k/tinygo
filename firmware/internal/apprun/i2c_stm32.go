//go:build stm32 && stm32f103

package apprun

import (
	"device/stm32"
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
)

var (
	i2c1SCL machine.Pin // 缓存 I2C1 SCL 引脚，供运行期总线锁死自愈时执行 9-clock 与重配
	i2c1SDA machine.Pin // 缓存 I2C1 SDA 引脚，供运行期总线锁死自愈时释放被从机拉死的 SDA
)

// InitI2C1 完成 I2C1 开机 9-clock 恢复、400kHz 配置，并向 i2cbus 注册运行期硬件锁死自愈回调。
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

// recoverI2C1Runtime 在 I2C1 硬件持续 BUSY（如从机半字节拉死 SDA）时执行：
// 软复位 I2C1 外设（SWRST）→ 9-clock 释放从机 SDA → 重新配置 400kHz I2C1。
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
