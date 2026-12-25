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

// recoverI2C1IfStuck 在单次 I2C 事务失败（NACK/超时）后清理残留错误位，
// 若硬件仍处于 STOP/BUSY 或 POS 异常状态则执行 SWRST + 9-clock 恢复，避免连带锁死后续 OLED 刷新。
func recoverI2C1IfStuck() {
	const errMask = stm32.I2C_SR1_AF | stm32.I2C_SR1_BERR | stm32.I2C_SR1_ARLO
	if stm32.I2C1.SR1.HasBits(errMask) {
		stm32.I2C1.SR1.ClearBits(errMask)
	}
	if stm32.I2C1.CR1.HasBits(stm32.I2C_CR1_POS) {
		stm32.I2C1.CR1.ClearBits(stm32.I2C_CR1_POS)
	}
	for i := 0; i < 4000; i++ {
		if !stm32.I2C1.CR1.HasBits(stm32.I2C_CR1_STOP) &&
			!stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) {
			return
		}
	}
	recoverI2C1Runtime()
}
