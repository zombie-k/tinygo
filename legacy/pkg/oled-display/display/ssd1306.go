package display

import (
	"device/stm32"
	"github.com/zombie-k/tinygo/legacy/pkg/oled-display/hardware"
	"image/color"
	"machine"
	"runtime/volatile"
	"time"
	"unsafe"
)

// SSD1306 OLED显示驱动
type SSD1306 struct {
	// 硬件接口
	i2c *hardware.I2CDevice
	dma *hardware.DMAChannel

	// 显示缓冲区（双缓冲）
	buffers [2][1024]byte // 128x64 = 1024字节
	// ***************修正点1：大小改为 1025 (1字节控制字 + 1024字节显存)
	// index 0 固定存放 0x40
	//buffers [2][1025]byte // 128x64 = 1024字节 + 1字节控制字

	frontIndex uint8 // 显示缓冲区索引
	backIndex  uint8 // 绘制缓冲区索引

	// 状态标志
	dmaBusy     volatile.Register8
	initialized bool
	errorCount  volatile.Register32 // 错误计数器

	// 超时恢复机制
	lastFlushTime time.Time

	// 显示参数
	width  int16
	height int16
	addr   uint8

	uart *machine.UART
}

// 全局实例
var displayInstance *SSD1306

// NewSSD1306 创建SSD1306实例
func NewSSD1306(i2c *hardware.I2CDevice, addr uint8, uart *machine.UART) *SSD1306 {
	if displayInstance != nil {
		return displayInstance
	}

	d := &SSD1306{
		i2c:    i2c,
		addr:   addr,
		width:  128,
		height: 64,
		uart:   uart,
	}

	// ********修正点2：预先填充控制字节 0x40 (Co=0, D/C#=1)
	// 这样 DMA 传输时，第一个字节就是告诉 OLED "后面全是数据"
	//d.buffers[0][0] = 0x40
	//d.buffers[1][0] = 0x40

	// 初始化DMA通道6（I2C1_TX）
	d.dma = hardware.NewDMAChannel(6)
	if d.dma == nil {
		return nil
	}

	// 配置DMA
	d.dma.Configure(hardware.DMAConfig{
		Priority:  3,     // 最高优先级
		Direction: 1,     // 内存到外设
		Increment: true,  // 内存地址递增
		PeriphInc: false, // 外设地址不递增
		DataSize:  0,     // 8位数据
		Mode:      0,     // 正常模式
	})

	// 初始化OLED
	d.initialize()

	displayInstance = d
	return d
}

// initialize 初始化OLED
func (d *SSD1306) initialize() {
	if d.initialized {
		return
	}

	// SSD1306初始化命令序列
	commands := []byte{
		0xAE,       // 关闭显示
		0xD5, 0x80, // 设置显示时钟分频比/振荡器频率
		0xA8, 0x3F, // 设置复用率(1 to 64)
		0xD3, 0x00, // 设置显示偏移
		0x40,       // 设置显示起始行
		0x8D, 0x14, // 启用电荷泵
		0x20, 0x00, // 设置内存地址模式：水平寻址
		0xA1,       // 段重映射：列地址127映射到SEG0
		0xC8,       // COM扫描方向：从COM[N-1]到COM0
		0xDA, 0x12, // COM引脚硬件配置
		0x81, 0xCF, // 设置对比度
		0xD9, 0xF1, // 设置预充电周期
		0xDB, 0x40, // 设置VCOMH取消选择级别
		0xA4, // 显示从RAM内容
		0xA6, // 正常显示（非反色）
		0xAF, // 打开显示
	}

	// 发送初始化命令
	for i := 0; i < len(commands); i++ {
		d.sendCommand(commands[i])
	}

	// 清屏
	d.Clear()
	d.Flush()

	d.initialized = true
}

// sendCommand 发送命令
func (d *SSD1306) sendCommand(cmd byte) {
	// 1. 等待 DMA 任务结束 (软件标志)
	timeout := 1000000
	for d.dmaBusy.Get() != 0 && timeout > 0 {
		timeout--
	}

	// 2. 等待 I2C 总线空闲 (硬件标志)
	// 即使 DMA 结束了，STOP 信号可能还在发送中，此时 I2C 仍是 BUSY
	timeout = 100000
	for stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) && timeout > 0 {
		timeout--
	}

	// 如果超时了还没空闲，说明可能卡死了，尝试恢复
	if timeout == 0 {
		d.uart.Write([]byte("send command timeout\r\n"))
		d.recoverFromHang()

	}

	d.i2c.WriteRegister(d.addr, 0x00, []byte{cmd})
}

// checkI2CError 检查I2C错误标志
func (d *SSD1306) checkI2CError() bool {
	sr1 := stm32.I2C1.SR1.Get()
	// 检查错误标志：AF (Acknowledge Failure), BERR (Bus Error), ARLO (Arbitration Lost)
	hasError := false
	if sr1&stm32.I2C_SR1_AF != 0 {
		hasError = true
	}
	if sr1&stm32.I2C_SR1_BERR != 0 {
		hasError = true
	}
	if sr1&stm32.I2C_SR1_ARLO != 0 {
		hasError = true
	}
	if hasError {
		d.errorCount.Set(d.errorCount.Get() + 1)
	}
	return hasError
}

// recoverFromHang 从挂死状态恢复
func (d *SSD1306) recoverFromHang() {
	// 强制停止 DMA
	d.dma.Stop()

	// 强制重置 I2C 总线
	// 这里调用你硬件包里的 recoverI2C 或者手动复位逻辑
	d.hardResetI2C()

	// 清除标志位
	d.dmaBusy.Set(0)
}

// hardResetI2C 强力复位 I2C
func (d *SSD1306) hardResetI2C() {
	// 1. 禁用 DMA 请求
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)

	// 2. 发送 STOP
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)

	// 3. 软件复位 I2C (SWRST)
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_SWRST)
	// 稍作延时
	for i := 0; i < 100; i++ {
	}
	stm32.I2C1.CR1.ClearBits(stm32.I2C_CR1_SWRST)

	// 4. 重新使能 PE
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_PE)
	// 重新启用 ACK
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_ACK)
}

// recoverI2C 恢复I2C总线
func (d *SSD1306) recoverI2C() {
	// 读取SR1以获取错误状态
	sr1 := stm32.I2C1.SR1.Get()

	// 清除错误标志（通过读取SR1然后写入SR1来清除）
	// AF: 读取SR1，然后写入SR1的AF位（写1清除）
	if sr1&stm32.I2C_SR1_AF != 0 {
		_ = stm32.I2C1.SR1.Get()                 // 读取SR1
		stm32.I2C1.SR1.SetBits(stm32.I2C_SR1_AF) // 写1清除AF
	}
	// BERR: 读取SR1，然后写入SR1的BERR位
	if sr1&stm32.I2C_SR1_BERR != 0 {
		_ = stm32.I2C1.SR1.Get()
		stm32.I2C1.SR1.SetBits(stm32.I2C_SR1_BERR) // 写1清除BERR
	}
	// ARLO: 读取SR1，然后写入SR1的ARLO位
	if sr1&stm32.I2C_SR1_ARLO != 0 {
		_ = stm32.I2C1.SR1.Get()
		stm32.I2C1.SR1.SetBits(stm32.I2C_SR1_ARLO) // 写1清除ARLO
	}

	// 禁用DMA请求
	stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)

	// 发送STOP清除总线状态
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)

	// 等待总线空闲
	timeout := 10000
	for stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) && timeout > 0 {
		timeout--
	}

	// 如果总线仍然忙，强制复位I2C
	if stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY) {
		// 禁用I2C
		stm32.I2C1.CR1.ClearBits(stm32.I2C_CR1_PE)
		// 短暂延迟
		for i := 0; i < 100; i++ {
		}
		// 重新使能
		stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_PE)
	}
}

// waitWithTimeout 带超时的等待函数
func (d *SSD1306) waitWithTimeout(check func() bool, timeout int) bool {
	for i := 0; i < timeout; i++ {
		if check() {
			return true
		}
		// 检查I2C错误
		if d.checkI2CError() {
			d.recoverI2C()
			return false
		}
	}
	return false
}

// sendData 发送数据（使用DMA）
func (d *SSD1306) sendData(data []byte) {
	// 等待DMA空闲（带超时）
	timeout := 100000
	for d.dmaBusy.Get() != 0 && timeout > 0 {
		timeout--
	}
	if timeout == 0 {
		// 超时，强制释放
		d.dmaBusy.Set(0)
		d.dma.Stop()
		d.recoverI2C()
		d.uart.Write([]byte("sendData dma busy\r\n"))
		return
	}

	// 标记DMA忙
	d.dmaBusy.Set(1)

	// 等待总线空闲（带超时和错误检查）
	if !d.waitWithTimeout(func() bool {
		return !stm32.I2C1.SR2.HasBits(stm32.I2C_SR2_BUSY)
	}, 10000) {
		d.dmaBusy.Set(0)
		d.uart.Write([]byte("I2C_SR2_BUSY busy\r\n"))
		return
	}

	// 使能I2C DMA请求
	stm32.I2C1.CR2.SetBits(stm32.I2C_CR2_DMAEN)
	// 确保ACK打开
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_ACK)

	// 发送START
	stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_START)
	// 等待SB (Start Bit)（带超时和错误检查）
	if !d.waitWithTimeout(func() bool {
		return stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_SB)
	}, 10000) {
		d.dmaBusy.Set(0)
		stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
		d.uart.Write([]byte("I2C_SR1_SB busy\r\n"))
		return
	}

	// 发送地址 (写模式)
	addrByte := byte(d.addr << 1) // 7位地址左移，最低位0表示写
	stm32.I2C1.DR.Set(uint32(addrByte))

	// 等待ADDR (地址发送完成)（带超时和错误检查）
	if !d.waitWithTimeout(func() bool {
		return stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_ADDR)
	}, 10000) {
		d.dmaBusy.Set(0)
		stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
		stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
		d.uart.Write([]byte("I2C_SR1_ADDR busy\r\n"))
		return
	}
	// 清除ADDR标志 (读取SR1后读取SR2)
	_ = stm32.I2C1.SR2.Get()

	// 此时I2C处于主发送模式，等待数据写入DR
	// 先发送控制字节0x40（数据模式，Co=0, D/C#=1）
	// 等待TXE（发送数据寄存器空）（带超时和错误检查）
	if !d.waitWithTimeout(func() bool {
		return stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_TxE)
	}, 10000) {
		d.dmaBusy.Set(0)
		stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
		stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
		d.uart.Write([]byte("I2C_SR1_TxE busy\r\n"))
		return
	}
	stm32.I2C1.DR.Set(0x40)

	// 等待TXE再次置位，确保控制字节已写入DR，可以启动DMA（带超时和错误检查）
	if !d.waitWithTimeout(func() bool {
		return stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_TxE)
	}, 10000) {
		d.dmaBusy.Set(0)
		stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)
		stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)
		d.uart.Write([]byte("I2C_SR1_TxE busy\r\n"))
		return
	}

	// 设置DMA回调（必须在启动DMA之前设置）
	d.dma.SetCallback(func() {
		// DMA传输完成中断触发时，最后的数据可能还在I2C移位寄存器中
		// 必须等待BTF (Byte Transfer Finished) 标志，确保最后一个字节已完全传输
		// 使用超时保护，避免无限等待
		timeout := 10000
		for !stm32.I2C1.SR1.HasBits(stm32.I2C_SR1_BTF) && timeout > 0 {
			// 检查错误
			if d.checkI2CError() {
				// 发生错误，恢复总线
				d.recoverI2C()
				// 释放锁
				d.dmaBusy.Set(0)
				d.uart.Write([]byte("set callback busy\r\n"))
				return
			}
			timeout--
		}

		// 发送STOP
		stm32.I2C1.CR1.SetBits(stm32.I2C_CR1_STOP)

		// 禁用I2C DMA请求
		stm32.I2C1.CR2.ClearBits(stm32.I2C_CR2_DMAEN)

		// 释放锁
		d.dmaBusy.Set(0)
	})

	// 启动DMA传输（传输像素数据）
	// 注意：控制字节0x40已经通过I2C发送，DMA只传输像素数据
	d.dma.Start(
		uintptr(unsafe.Pointer(&stm32.I2C1.DR)),
		uintptr(unsafe.Pointer(&data[0])),
		uint32(len(data)),
	)

	// 使能DMA中断
	d.dma.EnableIRQ()
}

// Clear 清屏
func (d *SSD1306) Clear() {
	buf := d.Buffer()
	for i := range buf {
		buf[i] = 0
	}
}

// Display 更新显示
func (d *SSD1306) Display() error {
	return d.Flush()
}

// SetPixel 设置像素
func (d *SSD1306) SetPixel(x, y int16, c color.Color) {
	if x < 0 || x >= d.width || y < 0 || y >= d.height {
		return
	}

	page := y / 8
	bit := uint8(y % 8)
	idx := int(x) + int(page)*128

	buf := d.Buffer()

	// 获取颜色亮度
	r, g, b, _ := c.RGBA()
	brightness := (r + g + b) / 3

	if brightness > 0x7FFF {
		buf[idx] |= 1 << bit
	} else {
		buf[idx] &^= 1 << bit
	}
}

// Buffer 获取当前绘制缓冲区
func (d *SSD1306) Buffer() []byte {
	return d.buffers[d.backIndex][:]
}

// SwapBuffers 交换缓冲区
func (d *SSD1306) SwapBuffers() bool {
	if d.dmaBusy.Get() != 0 {
		d.uart.Write([]byte("SwapBuffers busy\r\n"))
		return false
	}

	// 交换缓冲区索引
	d.frontIndex, d.backIndex = d.backIndex, d.frontIndex

	//d.uart.Write([]byte("swap\r\n"))
	// 立即开始传输
	d.Flush()

	return true
}

// Flush 刷新显示
func (d *SSD1306) Flush() error {
	// 等待DMA空闲（带超时保护）
	timeout := 100000
	for d.dmaBusy.Get() != 0 && timeout > 0 {
		d.uart.Write([]byte("flush dma busy\r\n"))
		timeout--
	}
	if timeout == 0 {
		// 超时，强制恢复
		d.dmaBusy.Set(0)
		d.dma.Stop()
		d.recoverI2C()
		d.uart.Write([]byte("Flush timeout\r\n"))
		return nil // 返回nil，允许继续运行
	}

	// 设置显示区域（整个屏幕）
	d.sendCommand(0x21) // 设置列地址
	d.sendCommand(0x00) // 起始列
	d.sendCommand(0x7F) // 结束列

	d.sendCommand(0x22) // 设置页地址
	d.sendCommand(0x00) // 起始页
	d.sendCommand(0x07) // 结束页

	// 发送显示数据
	d.sendData(d.buffers[d.frontIndex][:])

	return nil
}

// Size 获取屏幕尺寸
func (d *SSD1306) Size() (width, height int16) {
	return d.width, d.height
}

// Bounds 获取屏幕边界
func (d *SSD1306) Bounds() (x0, y0, x1, y1 int16) {
	return 0, 0, d.width - 1, d.height - 1
}

// SetContrast 设置对比度
func (d *SSD1306) SetContrast(contrast uint8) {
	d.sendCommand(0x81)
	d.sendCommand(contrast)
}

// Invert 反色显示
func (d *SSD1306) Invert(invert bool) {
	if d.dmaBusy.Get() == 1 { // 假设I2C设备有Busy方法，检查I2C_SR2_BUSY标志
		// 尝试恢复总线
		d.uart.Write([]byte("invert dma busy\r\n"))
		//d.recoverI2C()
	}
	if invert {
		d.sendCommand(0xA7)
	} else {
		d.sendCommand(0xA6)
	}
}

// PowerOn 打开显示
func (d *SSD1306) PowerOn() {
	d.sendCommand(0xAF)
}

// PowerOff 关闭显示
func (d *SSD1306) PowerOff() {
	d.sendCommand(0xAE)
}
