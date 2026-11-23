package display

import (
	"device/stm32"
	"image/color"
	"machine"
	"runtime/volatile"
	"unsafe"
)

type OledBuffer struct {
	_      uint32
	header [9]byte    // 指令头：控制字节(0x40) + 寻址命令
	data   [1024]byte // 显示数据
}

type OLED struct {
	// 硬件
	i2c  *stm32.I2C_Type
	addr uint8

	// 双缓冲（零拷贝）
	buffers    [2]OledBuffer
	frontIndex uint8 // 当前显示缓冲区索引
	backIndex  uint8 // 当前绘制缓冲区索引

	// DMA状态（原子操作）
	dmaBusy volatile.Register32

	width, height int16
}

var (
	// 全局实例（STM32F103只有一个I2C1）
	oledInstance *OLED
)

func NewOLED(i2c *machine.I2C, addr uint8) *OLED {
	if oledInstance != nil {
		return oledInstance
	}

	i2cReg := stm32.I2C1

	o := &OLED{
		i2c:    i2cReg,
		addr:   addr,
		width:  128,
		height: 64,
	}
	o.initDMA()
	o.initOLED()
	for i := 0; i < 2; i++ {
		o.buffers[i].header = [9]byte{
			0x40,         // 数据流开始（连续传输模式）
			0x21, 0, 127, // 设置列地址 起始列:0, 结束列:127
			0x22, 0, 7, // 设置页地址 0-7
			0x00, // 预留字节（对齐用）
		}
	}
	oledInstance = o
	return o
}

func (o *OLED) initDMA() {
	// 1. 使能DMA1时钟
	stm32.RCC.AHBENR.SetBits(stm32.RCC_AHBENR_DMA1EN)

	// 2. 获取DMA1_Channel6（I2C1_TX）
	dmaCh := &stm32.DMA1.CH[5]

	// 3. 配置DMA通道6
	dmaCh.PAR.Set(uint32(uintptr(unsafe.Pointer(&o.i2c.DR)))) // 外设地址：I2C数据寄存器
	// 配置控制寄存器：
	// - DIR=1: 内存到外设
	// - MINC=1: 内存地址递增
	// - PSIZE=0: 外设数据宽度8位
	// - MSIZE=0: 内存数据宽度8位
	// - PL=3: 最高优先级
	// - TCIE=1: 传输完成中断使能
	dmaCh.CR.Set(
		stm32.DMA_CH_CR_DIR | // 内存到外设
			stm32.DMA_CH_CR_MINC | // 内存地址递增
			(3 << stm32.DMA_CH_CR_PL_Pos) | // 最高优先级
			stm32.DMA_CH_CR_TCIE) // 传输完成中断

	// 4. 配置NVIC中断（一次性）
	stm32.NVIC.ISER0.Set(1 << stm32.IRQ_DMA1_Channel6)
}

func (o *OLED) initOLED() {
	// 一次性发送所有初始化命令（同步，不使用DMA）
	initCmds := []byte{
		0xAE,       // 关闭显示
		0x20, 0x00, // 水平寻址模式
		0xD5, 0x80, // 时钟分频
		0xA8, 0x3F, // 复用率
		0xD3, 0x00, // 显示偏移
		0x40,       // 起始行
		0x8D, 0x14, // 电荷泵
		0xA1,       // 段重映射
		0xC8,       // COM扫描方向
		0xDA, 0x12, // COM引脚配置
		0x81, 0xCF, // 对比度
		0xD9, 0xF1, // 预充电
		0xDB, 0x40, // VCOMH
		0xA4, // 全屏点亮
		0xA6, // 正常显示
		0xAF, // 开启显示
	}

	// 同步发送（只执行一次）
	o.i2cSendSync(initCmds)
}

// 同步I2C发送
func (o *OLED) i2cSendSync(data []byte) {
	// 等待总线空闲
	for o.i2c.SR2.HasBits(stm32.I2C_SR2_BUSY) {
	}
	// START
	o.i2c.CR1.SetBits(stm32.I2C_CR1_START)
	for !o.i2c.SR1.HasBits(stm32.I2C_SR1_SB) {
	}
	// 发送地址
	o.i2c.DR.Set(uint32(o.addr << 1))
	for !o.i2c.SR1.HasBits(stm32.I2C_SR1_ADDR) {
	}
	_ = o.i2c.SR2.Get()

	// 发送数据（控制字节0x00表示命令）
	o.i2c.DR.Set(0x00)
	for !o.i2c.SR1.HasBits(stm32.I2C_SR1_TxE) {
	}

	for _, b := range data {
		o.i2c.DR.Set(uint32(b))
		for !o.i2c.SR1.HasBits(stm32.I2C_SR1_BTF) {
		}
	}

	// STOP
	o.i2c.CR1.SetBits(stm32.I2C_CR1_STOP)
}

func (o *OLED) startDMA(bufferIndex uint8) {
	// 获取当前缓冲区
	buf := o.buffers[bufferIndex]

	// 获取DMA通道
	dmaCh := &stm32.DMA1.CH[5]

	// 1. 等待I2C总线空闲（最大1ms超时）
	timeout := 1000 // 1ms超时
	for o.i2c.SR2.HasBits(stm32.I2C_SR2_BUSY) && timeout > 0 {
		timeout--
	}
	if timeout == 0 {
		return // 总线忙，放弃本次传输
	}

	// 禁用DMA通道（快速配置）
	dmaCh.CR.ClearBits(stm32.DMA_CH_CR_EN)
	// 设置传输地址和长度（一次性设置整个buffer）
	dmaCh.MAR.Set(uint32(uintptr(unsafe.Pointer(&buf.header[0]))))
	// TODO: check len
	dmaCh.NDTR.Set(1040)
	// 4. 清除DMA标志
	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF6)
	// 5. 标记DMA忙
	o.dmaBusy.Set(1)
	// 6. 开启I2C DMA请求
	o.i2c.CR2.SetBits(stm32.I2C_CR2_DMAEN)
	// 7. 开启DMA通道
	dmaCh.CR.SetBits(stm32.DMA_CH_CR_EN)
	// 8. 启动I2C传输（地址阶段）
	o.i2c.CR1.SetBits(stm32.I2C_CR1_START)
}

// DMA1_Channel6中断处理
//
//go:export DMA1_Channel6_IRQHandler
func OLED_DMA_Handler() {
	// 检查传输完成标志
	if !stm32.DMA1.ISR.HasBits(stm32.DMA_ISR_TCIF6) {
		return
	}
	// 清除中断标志
	stm32.DMA1.IFCR.Set(stm32.DMA_IFCR_CTCIF6)
	if oledInstance == nil {
		return
	}
	// 1. 禁用DMA通道
	dmaCh := stm32.DMA1.CH[5]
	dmaCh.CR.ClearBits(stm32.DMA_CH_CR_EN)
	// 2. 关闭I2C DMA请求
	oledInstance.i2c.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
	// 3. 发送STOP（如果BTF标志已置位）
	if oledInstance.i2c.SR1.HasBits(stm32.I2C_SR1_BTF) {
		oledInstance.i2c.CR1.SetBits(stm32.I2C_CR1_STOP)
	}
	// 4. 标记DMA空闲
	oledInstance.dmaBusy.Set(0)
}

// 获取当前绘制缓冲区
func (o *OLED) Buffer() *[1024]byte {
	return &o.buffers[o.backIndex].data
}

// 设置像素（直接操作缓冲区）
//
//go:inline
func (o *OLED) SetPixel(x, y int16, c color.RGBA) {
	if x < 0 || x >= o.width || y < 0 || y >= o.height {
		return
	}

	page := y / 8
	bit := uint8(y % 8)
	idx := int(x) + int(page)*128

	// 获取当前绘制缓冲区
	buf := &o.buffers[o.backIndex].data
	if c.R > 0 || c.G > 0 || c.B > 0 {
		buf[idx] |= 1 << bit
	} else {
		buf[idx] &^= 1 << bit
	}
}

// 交换缓冲区并启动显示（非阻塞）
//
//go:inline
func (o *OLED) SwapBuffers() bool {
	// 如果DMA忙，返回false（跳过本次更新）
	if o.dmaBusy.Get() != 0 {
		return false
	}

	// 交换缓冲区索引（原子操作）
	o.frontIndex, o.backIndex = o.backIndex, o.frontIndex

	// 启动DMA传输
	o.startDMA(o.frontIndex)
	return true
}

// 强制显示（阻塞直到DMA空闲）
func (o *OLED) Display() {
	// 等待之前的DMA完成
	for o.dmaBusy.Get() != 0 {

	}
	// 交换并显示
	o.frontIndex, o.backIndex = o.backIndex, o.frontIndex
	o.startDMA(o.frontIndex)

	// 等待本次传输完成
	for o.dmaBusy.Get() != 0 {
	}
}
