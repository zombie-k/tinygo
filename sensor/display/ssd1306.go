package display

import (
	"image/color"
	"machine"
	"time"
)

// SSD1306 OLED显示驱动
type SSD1306 struct {
	i2c    machine.I2C
	addr   uint8
	width  int16
	height int16

	// 显示缓冲区（128x64 = 1024字节）
	buffer [1024]byte

	// 双缓冲（可选，提升性能）
	doubleBuf  bool
	backBuffer [1024]byte
	backBufIdx bool // false=使用buffer, true=使用backBuffer

	initialized bool
}

// NewSSD1306 创建OLED实例
func NewSSD1306(i2c machine.I2C, addr uint8) *SSD1306 {
	return &SSD1306{
		i2c:    i2c,
		addr:   addr,
		width:  128,
		height: 64,
	}
}

// Configure 配置OLED（可选，用于启用双缓冲等）
func (d *SSD1306) Configure(doubleBuffer bool) error {
	d.doubleBuf = doubleBuffer

	// 初始化I2C
	err := d.i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	if err != nil {
		return err
	}

	// 初始化OLED
	return d.initOLED()
}

// initOLED 初始化OLED硬件
func (d *SSD1306) initOLED() error {
	if d.initialized {
		return nil
	}

	// 等待OLED上电稳定
	time.Sleep(100 * time.Millisecond)

	// SSD1306初始化命令（经过验证的可靠序列）
	initCmds := [][]byte{
		{0xAE},       // 关闭显示
		{0xD5, 0x80}, // 设置显示时钟分频
		{0xA8, 0x3F}, // 设置复用率
		{0xD3, 0x00}, // 设置显示偏移
		{0x40},       // 设置显示起始行
		{0x8D, 0x14}, // 启用电荷泵
		{0x20, 0x00}, // 设置内存地址模式：水平寻址
		{0xA1},       // 段重映射
		{0xC8},       // COM扫描方向
		{0xDA, 0x12}, // COM引脚硬件配置
		{0x81, 0xCF}, // 设置对比度
		{0xD9, 0xF1}, // 设置预充电周期
		{0xDB, 0x40}, // 设置VCOMH
		{0xA4},       // 显示从RAM内容
		{0xA6},       // 正常显示
		{0xAF},       // 打开显示
	}

	// 发送初始化命令
	for _, cmd := range initCmds {
		if err := d.sendCommand(cmd); err != nil {
			return err
		}
		time.Sleep(1 * time.Millisecond)
	}

	// 清屏
	d.Clear()
	d.Display()

	d.initialized = true
	return nil
}

// sendCommand 发送命令
func (d *SSD1306) sendCommand(cmd []byte) error {
	// 控制字节0x00 + 命令数据
	data := make([]byte, len(cmd)+1)
	data[0] = 0x00
	copy(data[1:], cmd)

	return d.i2c.Tx(uint16(d.addr), data, nil)
}

// sendData 发送显示数据（高性能版本，一次发送所有数据）
func (d *SSD1306) sendData(data []byte) error {
	// 设置显示区域（整个屏幕）
	if err := d.sendCommand([]byte{0x21, 0, 127}); err != nil {
		return err
	}
	if err := d.sendCommand([]byte{0x22, 0, 7}); err != nil {
		return err
	}

	// 发送控制字节0x40 + 显示数据
	txData := make([]byte, len(data)+1)
	txData[0] = 0x40
	copy(txData[1:], data)

	return d.i2c.Tx(uint16(d.addr), txData, nil)
}

// Clear 清屏
func (d *SSD1306) Clear() {
	if d.doubleBuf && d.backBufIdx {
		for i := range d.backBuffer {
			d.backBuffer[i] = 0x00
		}
	} else {
		for i := range d.buffer {
			d.buffer[i] = 0x00
		}
	}
}

// ClearAll 清空所有缓冲区
func (d *SSD1306) ClearAll() {
	for i := range d.buffer {
		d.buffer[i] = 0x00
	}
	for i := range d.backBuffer {
		d.backBuffer[i] = 0x00
	}
}

// Fill 填充整个屏幕
func (d *SSD1306) Fill(value byte) {
	buf := d.getActiveBuffer()
	for i := range buf {
		buf[i] = value
	}
}

// getActiveBuffer 获取当前活动缓冲区
func (d *SSD1306) getActiveBuffer() []byte {
	if d.doubleBuf && d.backBufIdx {
		return d.backBuffer[:]
	}
	return d.buffer[:]
}

// Display 更新显示
func (d *SSD1306) Display() error {
	return d.sendData(d.buffer[:])
}

// SwapBuffers 交换缓冲区（如果启用双缓冲）
func (d *SSD1306) SwapBuffers() error {
	if !d.doubleBuf {
		return d.Display()
	}

	// 交换缓冲区
	d.backBufIdx = !d.backBufIdx

	// 显示当前前台缓冲区
	var displayBuf []byte
	if d.backBufIdx {
		// 后台是backBuffer，前台是buffer
		displayBuf = d.buffer[:]
	} else {
		// 后台是buffer，前台是backBuffer
		displayBuf = d.backBuffer[:]
	}

	return d.sendData(displayBuf)
}

// CopyToBackBuffer 将前台缓冲区复制到后台缓冲区
func (d *SSD1306) CopyToBackBuffer() {
	if !d.doubleBuf {
		return
	}

	if d.backBufIdx {
		// 前台是buffer，复制到backBuffer
		copy(d.backBuffer[:], d.buffer[:])
	} else {
		// 前台是backBuffer，复制到buffer
		copy(d.buffer[:], d.backBuffer[:])
	}
}

// SetPixel 设置像素
func (d *SSD1306) SetPixel(x, y int16, c color.Color) {
	if x < 0 || x >= d.width || y < 0 || y >= d.height {
		return
	}

	page := y / 8
	bit := uint8(y % 8)
	idx := int(x) + int(page)*128

	buf := d.getActiveBuffer()

	// 判断颜色
	r, g, b, _ := c.RGBA()
	if (r + g + b) > 0 {
		buf[idx] |= (1 << bit)
	} else {
		buf[idx] &^= (1 << bit)
	}
}

// GetPixel 获取像素状态
func (d *SSD1306) GetPixel(x, y int16) bool {
	if x < 0 || x >= d.width || y < 0 || y >= d.height {
		return false
	}

	page := y / 8
	bit := uint8(y % 8)
	idx := int(x) + int(page)*128

	buf := d.getActiveBuffer()
	return (buf[idx] & (1 << bit)) != 0
}

// Buffer 获取当前活动缓冲区
func (d *SSD1306) Buffer() []byte {
	return d.getActiveBuffer()
}

// Size 获取屏幕尺寸
func (d *SSD1306) Size() (width, height int16) {
	return d.width, d.height
}

// SetContrast 设置对比度
func (d *SSD1306) SetContrast(contrast uint8) error {
	return d.sendCommand([]byte{0x81, contrast})
}

// Invert 反色显示
func (d *SSD1306) Invert(invert bool) error {
	if invert {
		return d.sendCommand([]byte{0xA7})
	}
	return d.sendCommand([]byte{0xA6})
}

// PowerOn 打开显示
func (d *SSD1306) PowerOn() error {
	return d.sendCommand([]byte{0xAF})
}

// PowerOff 关闭显示
func (d *SSD1306) PowerOff() error {
	return d.sendCommand([]byte{0xAE})
}

// TestPattern 显示测试图案
func (d *SSD1306) TestPattern() {
	d.Clear()

	// 绘制边框
	for x := int16(0); x < d.width; x++ {
		d.SetPixel(x, 0, color.White)
		d.SetPixel(x, d.height-1, color.White)
	}
	for y := int16(0); y < d.height; y++ {
		d.SetPixel(0, y, color.White)
		d.SetPixel(d.width-1, y, color.White)
	}

	// 绘制网格
	for x := int16(16); x < d.width; x += 16 {
		for y := int16(0); y < d.height; y++ {
			d.SetPixel(x, y, color.White)
		}
	}
	for y := int16(16); y < d.height; y += 16 {
		for x := int16(0); x < d.width; x++ {
			d.SetPixel(x, y, color.White)
		}
	}

	// 绘制文字
	d.DrawText(20, 20, "OLED TEST")
	d.DrawText(10, 35, "128x64 Display")
}
