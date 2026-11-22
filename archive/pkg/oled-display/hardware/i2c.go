package hardware

import (
	"device/stm32"
	"machine"
)

// I2CDevice I2C设备封装
type I2CDevice struct {
	bus    *stm32.I2C_Type
	config machine.I2CConfig
}

// NewI2CDevice 创建I2C设备
func NewI2CDevice(bus *machine.I2C) *I2CDevice {
	return &I2CDevice{
		//bus: stm32.I2C1, // STM32F103只有I2C1
		bus: bus.Bus, // STM32F103只有I2C1
	}
}

// Configure 配置I2C
func (i2c *I2CDevice) Configure(config machine.I2CConfig) error {
	i2c.config = config

	// 使能GPIO时钟
	stm32.RCC.APB2ENR.SetBits(stm32.RCC_APB2ENR_IOPBEN)

	// 配置PB6(SCL)和PB7(SDA)为复用开漏输出
	// PB6
	stm32.GPIOB.CRL.SetBits((0b11 << 28) | (0b10 << 30)) // CNF=10, MODE=11
	// PB7
	stm32.GPIOB.CRL.SetBits((0b11 << 24) | (0b10 << 26))

	// 使能I2C1时钟
	stm32.RCC.APB1ENR.SetBits(stm32.RCC_APB1ENR_I2C1EN)

	// 复位I2C
	stm32.RCC.APB1RSTR.SetBits(stm32.RCC_APB1RSTR_I2C1RST)
	stm32.RCC.APB1RSTR.ClearBits(stm32.RCC_APB1RSTR_I2C1RST)

	// 配置I2C时序
	// STM32F103 APB1时钟通常是36MHz
	// 对于400kHz快速模式: CCR = APB1_freq / (3 * I2C_freq) = 36MHz / (3 * 400kHz) = 30
	// 对于标准模式(100kHz): CCR = 36MHz / (2 * 100kHz) = 180
	// 使用快速模式(400kHz)
	i2c.bus.CR2.Set((36 << 0)) // 36MHz APB1时钟

	// 配置CCR：快速模式，CCR = 30
	// CCR[15] = 1 (快速模式), CCR[14] = 0 (Duty cycle 2:1), CCR[11:0] = 30
	ccr := uint32(30) | stm32.I2C_CCR_F_S
	i2c.bus.CCR.Set(ccr)

	// TRISE: 快速模式最大上升时间300ns
	// TRISE = (300ns / (1/36MHz)) + 1 = 10.8 + 1 ≈ 12
	i2c.bus.TRISE.Set(12)

	// 使能I2C
	i2c.bus.CR1.SetBits(stm32.I2C_CR1_PE)

	return nil
}

// Tx 发送数据（阻塞）
func (i2c *I2CDevice) Tx(addr uint16, w, r []byte) error {
	// 发送数据
	if len(w) > 0 {
		if err := i2c.start(addr, false); err != nil {
			return err
		}

		for _, b := range w {
			if err := i2c.sendByte(b); err != nil {
				return err
			}
		}
	}

	// 接收数据
	if len(r) > 0 {
		if err := i2c.start(addr, true); err != nil {
			return err
		}

		for i := range r {
			if i == len(r)-1 {
				// 最后字节不发送ACK
				i2c.bus.CR1.ClearBits(stm32.I2C_CR1_ACK)
			} else {
				i2c.bus.CR1.SetBits(stm32.I2C_CR1_ACK)
			}

			// 等待RXNE
			for !i2c.bus.SR1.HasBits(stm32.I2C_SR1_RxNE) {
			}

			r[i] = byte(i2c.bus.DR.Get())
		}
	}

	// 发送STOP
	i2c.bus.CR1.SetBits(stm32.I2C_CR1_STOP)

	return nil
}

// start 发送START条件
func (i2c *I2CDevice) start(addr uint16, read bool) error {
	// 等待总线空闲
	for i2c.bus.SR2.HasBits(stm32.I2C_SR2_BUSY) {
	}

	// 发送START
	i2c.bus.CR1.SetBits(stm32.I2C_CR1_START)

	// 等待SB标志
	for !i2c.bus.SR1.HasBits(stm32.I2C_SR1_SB) {
	}

	// 发送地址
	addrByte := byte(addr << 1)
	if read {
		addrByte |= 1
	}

	i2c.bus.DR.Set(uint32(addrByte))

	// 等待ADDR标志
	for !i2c.bus.SR1.HasBits(stm32.I2C_SR1_ADDR) {
	}

	// 清除ADDR标志
	_ = i2c.bus.SR2.Get()

	return nil
}

// sendByte 发送单字节
func (i2c *I2CDevice) sendByte(b byte) error {
	i2c.bus.DR.Set(uint32(b))

	// 等待BTF（字节传输完成）
	for !i2c.bus.SR1.HasBits(stm32.I2C_SR1_BTF) {
	}

	return nil
}

// WriteRegister 写寄存器
func (i2c *I2CDevice) WriteRegister(addr uint8, reg uint8, data []byte) error {
	w := make([]byte, len(data)+1)
	w[0] = reg
	copy(w[1:], data)

	return i2c.Tx(uint16(addr), w, nil)
}

// ReadRegister 读寄存器
func (i2c *I2CDevice) ReadRegister(addr uint8, reg uint8, data []byte) error {
	// 先发送寄存器地址
	if err := i2c.Tx(uint16(addr), []byte{reg}, nil); err != nil {
		return err
	}

	// 然后读取数据
	return i2c.Tx(uint16(addr), nil, data)
}
