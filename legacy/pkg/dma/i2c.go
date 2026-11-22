package dma

import (
	//"device/arm"
	"device/stm32"
	"machine"
	"runtime"
	"runtime/volatile"
	"unsafe"
)

// STM32F103 DMA1 Channel 6 用于 I2C1_TX
var (
	i2cReg = stm32.I2C1
)

type I2CDMAController struct {
	bus machine.I2C
}

func NewI2CDMA(bus machine.I2C) *I2CDMAController {
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)
	return &I2CDMAController{bus: bus}
}

func (d *I2CDMAController) WriteAsync(addr uint8, data []byte) {
	if len(data) == 0 {
		return
	}

	// 1. 等待总线空闲
	// 必须确保上一次传输彻底结束，否则 TXE 状态可能不对
	for i2cReg.SR2.HasBits(stm32.I2C_SR2_BUSY) {
		runtime.Gosched()
	}

	// --- 步骤 A: 提前配置并开启 DMA ---

	// 1. 禁用 DMA 通道以进行配置
	stm32.DMA1.CH[5].CR.ClearBits(stm32.DMA_CH_CR_EN)
	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF6) // 清除标志位

	// 2. 设置外设和内存地址
	stm32.DMA1.CH[5].PAR.Set(uint32(uintptr(unsafe.Pointer(&i2cReg.DR))))
	stm32.DMA1.CH[5].MAR.Set(uint32(uintptr(unsafe.Pointer(&data[0])))) // 从第0个字节开始
	stm32.DMA1.CH[5].NDTR.Set(uint32(len(data)))

	// 3. 配置控制寄存器
	stm32.DMA1.CH[5].CR.Set(stm32.DMA_CH_CR_DIR | stm32.DMA_CH_CR_MINC | (0b10 << stm32.DMA_CH_CR_PL_Pos))

	// 4. 【关键】开启 I2C 的 DMA 请求
	i2cReg.CR2.SetBits(stm32.I2C_CR2_DMAEN)

	// 5. 【关键】开启 DMA 通道
	// 此时因为总线空闲，TXE=1。DMA 会立即将 data[0] (0x40) 写入 I2C_DR。
	// 这叫“Pre-load (预装载)”。TXE 随后变为 0。
	stm32.DMA1.CH[5].CR.SetBits(stm32.DMA_CH_CR_EN)

	// --- 步骤 B: 启动 I2C 传输 ---

	// 1. 发送 START
	i2cReg.CR1.SetBits(stm32.I2C_CR1_START)
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_SB) {
	}

	// 2. 发送设备地址
	// 注意：此时 DR 寄存器里虽然有我们刚才 DMA 预装的 0x40，
	// 但写 Address 操作不会覆盖它（Address 发送是独立的移位过程）
	i2cReg.DR.Set(uint32(addr << 1))
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_ADDR) {
	}

	// 3. 清除 ADDR，开始传输
	// 硬件检测到 ADDR 清除后，会立即将刚才预装在 DR 里的 0x40 移入移位寄存器发送。
	// 移入后，TXE 再次变高，DMA 收到信号，继续搬运 buffer[1]...
	_ = i2cReg.SR2.Get()
}

func (d *I2CDMAController) WriteAsync2(addr uint8, data []byte) {
	if len(data) == 0 {
		return
	}

	// 1. 等待总线空闲
	for i2cReg.SR2.HasBits(stm32.I2C_SR2_BUSY) {
		runtime.Gosched()
	}

	// --- 步骤 A: 配置 DMA 发送 data[1:] (跳过第0个字节) ---
	// 注意：这里我们配置 DMA 从 data[1] 开始搬运，长度减 1

	// 禁用通道
	stm32.DMA1.CH[5].CR.ClearBits(stm32.DMA_CH_CR_EN)
	// 清除所有中断标志
	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CGIF6)

	// 设置外设地址 (I2C1_DR)
	stm32.DMA1.CH[5].PAR.Set(uint32(uintptr(unsafe.Pointer(&i2cReg.DR))))

	// 【关键】：内存地址指向 data[1]
	if len(data) > 1 {
		stm32.DMA1.CH[5].MAR.Set(uint32(uintptr(unsafe.Pointer(&data[1]))))
		stm32.DMA1.CH[5].NDTR.Set(uint32(len(data) - 1))
	} else {
		// 极少情况：如果只有1个字节，就不需要DMA搬运了，设为0防错
		stm32.DMA1.CH[5].NDTR.Set(0)
	}

	// 配置 DMA 控制寄存器 (Dir=Mem2Per, MINC, PL=High)
	// 此时千万不要设置 EN，也不要设置 I2C_CR2_DMAEN
	stm32.DMA1.CH[5].CR.Set(stm32.DMA_CH_CR_DIR | stm32.DMA_CH_CR_MINC | (0b10 << stm32.DMA_CH_CR_PL_Pos))

	// 确保 I2C 的 DMA 请求先关闭
	i2cReg.CR2.ClearBits(stm32.I2C_CR2_DMAEN)

	// --- 步骤 B: I2C 握手 ---

	// 发送 START
	i2cReg.CR1.SetBits(stm32.I2C_CR1_START)
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_SB) {
	}

	// 发送 ADDR
	i2cReg.DR.Set(uint32(addr << 1))
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_ADDR) {
	}

	// 清除 ADDR (开始传输)
	_ = i2cReg.SR2.Get()

	// --- 步骤 C: CPU 手动发送第 0 字节 (0x40) ---
	// 这一步非常快，绝对不会卡死
	i2cReg.DR.Set(uint32(data[0]))

	// --- 步骤 D: 只有在只有 >1 字节数据时才开启 DMA 接力 ---
	if len(data) > 1 {
		// 1. 开启 DMA 通道 (此时它在等待请求)
		stm32.DMA1.CH[5].CR.SetBits(stm32.DMA_CH_CR_EN)

		// 2. 开启 I2C 的 DMA 请求开关
		// 当 CPU 发送的 data[0] 完成移位后，TXE 变高，
		// 硬件会自动触发 DMA 请求，搬运 data[1]...data[1024]
		i2cReg.CR2.SetBits(stm32.I2C_CR2_DMAEN)
	}
}

func (d *I2CDMAController) WriteAsync3(addr uint8, data []byte) {
	// 1. 等待总线空闲
	for i2cReg.SR2.HasBits(stm32.I2C_SR2_BUSY) {
		runtime.Gosched()
		//arm.Asm("nop")
	}

	// 2. 发送起始信号 (START)
	i2cReg.CR1.SetBits(stm32.I2C_CR1_START)
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_SB) {
	}

	// 3. 发送设备地址 (写模式)
	i2cReg.DR.Set(uint32(addr << 1))
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_ADDR) {
	}
	// 清除 ADDR
	_ = i2cReg.SR2.Get()

	// --- 配置 DMA1 Channel 6 ---
	// 禁用通道6 (CCR6) 才能配置
	stm32.DMA1.CH[5].CR.ClearBits(stm32.DMA_CH_CR_EN)

	// 设置外设地址 (PAR -> I2C1_DR)
	stm32.DMA1.CH[5].PAR.Set(uint32(uintptr(unsafe.Pointer(&i2cReg.DR))))

	// 设置内存地址 (MAR -> data)
	stm32.DMA1.CH[5].MAR.Set(uint32(uintptr(unsafe.Pointer(&data[0]))))

	// 设置传输数量 (NDTR)
	stm32.DMA1.CH[5].NDTR.Set(uint32(len(data)))

	// 配置控制寄存器 (CR)
	// DIR=1 (Memory to Peripheral), MINC=1, PL=High
	stm32.DMA1.CH[5].CR.Set(stm32.DMA_CH_CR_DIR | stm32.DMA_CH_CR_MINC | (0b10 << stm32.DMA_CH_CR_PL_Pos))

	// 开启 I2C 的 DMA 请求
	i2cReg.CR2.SetBits(stm32.I2C_CR2_DMAEN)
	// 开启 DMA 通道6
	stm32.DMA1.CH[5].CR.SetBits(stm32.DMA_CH_CR_EN)
}

func (d *I2CDMAController) TryFinish() bool {
	if !stm32.DMA1.CH[5].CR.HasBits(stm32.DMA_CH_CR_EN) {
		// DMA 没开，说明肯定是空闲的
		return true
	}

	// 2. 检查传输是否完成 (TCIF6)
	// ISR Bit 21: TCIF6 (Transfer Complete Channel 6)
	if stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF6) {
		// 清除 DMA 标志位 (CTCIF6)
		stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF6)

		// 禁用 DMA 通道
		stm32.DMA1.CH[5].CR.ClearBits(stm32.DMA_CH_CR_EN)

		// 等待 I2C 字节传输完成 (BTF)
		for !i2cReg.SR1.HasBits(stm32.I2C_SR1_BTF) {
		}
		// 发送停止信号
		i2cReg.CR1.SetBits(stm32.I2C_CR1_STOP)

		// 关闭 I2C DMA 请求
		i2cReg.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
		return true
	}

	return false
}

// Wait 等待 DMA 传输完成并发送 STOP
func (d *I2CDMAController) Wait() {
	for !d.TryFinish() {
		runtime.Gosched()
		//arm.Asm("nop")
	}
}

// IsBusy 检查 DMA 是否正在忙
func (d *I2CDMAController) IsBusy() bool {
	// 检查 DMA 通道6 开启状态 或 I2C 忙状态
	return !d.TryFinish()
}

func reg(addr uintptr) *volatile.Register32 {
	return (*volatile.Register32)(unsafe.Pointer(addr))
}

// WriteBlocking 使用 CPU 轮询方式发送数据 (原子操作，线程安全)
// 用于发送控制指令，替代 machine.I2C.Tx
func (d *I2CDMAController) WriteBlocking(addr uint8, data []byte) {
	if len(data) == 0 {
		return
	}

	// 1. 等待总线空闲
	for i2cReg.SR2.HasBits(stm32.I2C_SR2_BUSY) {
		runtime.Gosched()
	}

	// 2. 发送 START
	i2cReg.CR1.SetBits(stm32.I2C_CR1_START)
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_SB) {
	}

	// 3. 发送地址
	i2cReg.DR.Set(uint32(addr << 1))
	for !i2cReg.SR1.HasBits(stm32.I2C_SR1_ADDR) {
	}
	// 清除 ADDR
	_ = i2cReg.SR2.Get()

	// 4. 逐字节发送数据
	for _, b := range data {
		i2cReg.DR.Set(uint32(b))
		// 等待字节传输完成 (BTF) 或 发送缓冲区空 (TXE)
		// 为了最稳妥的命令发送，建议等待 BTF
		for !i2cReg.SR1.HasBits(stm32.I2C_SR1_BTF) {
		}
	}

	// 5. 发送 STOP
	i2cReg.CR1.SetBits(stm32.I2C_CR1_STOP)
}
