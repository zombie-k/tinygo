package oleddma

import (
	"machine"
	"runtime/volatile"
)

const (
	Width  = 128
	Height = 64
	Pages  = Height / 8
	BufLen = Width * Pages // 1024
)

// frame 一帧 DMA 源：首字节固定为数据流控制字 0x40，后接显存。
type frame struct {
	ctrl byte
	pix  [BufLen]byte
}

// Device SSD1306 I2C + 双缓冲 +（F103 上）DMA 刷屏。
type Device struct {
	i2c  *machine.I2C
	addr uint16

	frames  [2]frame
	drawIdx uint8 // 当前绘制帧
	busy    volatile.Register8

	width, height int16
}

// New 创建设备。调用方须先 Configure 好 I2C（建议 400kHz，SCL/SDA=PB6/PB7）。
func New(i2c *machine.I2C, addr uint8) *Device {
	d := &Device{
		i2c:    i2c,
		addr:   uint16(addr),
		width:  Width,
		height: Height,
	}
	d.frames[0].ctrl = 0x40
	d.frames[1].ctrl = 0x40
	return d
}

// Init 发送 SSD1306 初始化序列并清屏（阻塞）。
func (d *Device) Init() {
	d.writeCmd(
		0xAE,
		0xD5, 0x80,
		0xA8, 0x3F,
		0xD3, 0x00,
		0x40,
		0x8D, 0x14,
		0x20, 0x00, // 水平寻址
		0xA1,
		0xC8,
		0xDA, 0x12,
		0x81, 0xCF,
		0xD9, 0xF1,
		0xDB, 0x40,
		0xA4,
		0xA6,
		0xAF,
	)
	d.Clear()
	d.Flush() // 阻塞刷一帧，确保有画面
}

// Busy 是否正在 DMA 传输。
func (d *Device) Busy() bool {
	return d.busy.Get() != 0
}

// WaitIdle 等待上次 FlushAsync 结束（忙等，带上限防止永久卡住）。
func (d *Device) WaitIdle() {
	for i := 0; i < 2_000_000 && d.Busy(); i++ {
	}
}

// Clear 清空当前绘制缓冲。
func (d *Device) Clear() {
	pix := d.frames[d.drawIdx].pix[:]
	for i := range pix {
		pix[i] = 0
	}
}

// SetPixel 写当前绘制缓冲。
func (d *Device) SetPixel(x, y int16, on bool) {
	if x < 0 || x >= d.width || y < 0 || y >= d.height {
		return
	}
	page := y >> 3
	bit := uint8(y & 7)
	i := int(page)*Width + int(x)
	if on {
		d.frames[d.drawIdx].pix[i] |= 1 << bit
	} else {
		d.frames[d.drawIdx].pix[i] &^= 1 << bit
	}
}

// ShowLine 在行 0..7 画 ASCII 字符串（5×7 字体，兼容车载调试布局）。
func (d *Device) ShowLine(row int, text string) {
	if row < 0 || row > 7 {
		return
	}
	y := int16(row * 8)
	d.drawString(0, y, text)
}

func (d *Device) drawString(x, y int16, s string) {
	cx := x
	for i := 0; i < len(s); i++ {
		d.drawChar(cx, y, s[i])
		cx += 6
		if cx > Width-6 {
			break
		}
	}
}

func (d *Device) drawChar(x, y int16, ch byte) {
	if ch < 32 || ch > 126 {
		ch = '?'
	}
	g := font5x7[ch-32]
	for col := int16(0); col < 5; col++ {
		line := g[col]
		for row := int16(0); row < 7; row++ {
			on := (line>>uint8(row))&1 != 0
			d.SetPixel(x+col, y+row, on)
		}
	}
}

// writeCmd 阻塞发送命令（控制字节 0x00）。
func (d *Device) writeCmd(cmd ...byte) {
	d.WaitIdle()
	tmp := make([]byte, 1+len(cmd))
	tmp[0] = 0x00
	copy(tmp[1:], cmd)
	_ = d.i2c.Tx(d.addr, tmp, nil)
}

// setFullWindow 设置整屏窗口（每次刷屏前调用）。
func (d *Device) setFullWindow() {
	d.writeCmd(0x21, 0, 127, 0x22, 0, 7)
}

// Flush 阻塞刷屏：等 DMA 空闲 → 交换缓冲 → 传完再返回。
func (d *Device) Flush() {
	d.WaitIdle()
	if !d.beginFlush() {
		return
	}
	d.WaitIdle()
}

// FlushAsync 非阻塞刷屏。
// 成功：交换缓冲并启动 DMA，立即返回 true，可继续往新绘制缓冲写。
// 失败：上次 DMA 未完成，返回 false（跳过本帧）。
func (d *Device) FlushAsync() bool {
	if d.Busy() {
		return false
	}
	return d.beginFlush()
}

// beginFlush 交换 draw/display，启动底层传输。
func (d *Device) beginFlush() bool {
	// 交换：旧 draw 变为 DMA 源，另一帧供继续绘制
	flushIdx := d.drawIdx
	d.drawIdx ^= 1

	d.setFullWindow()
	return d.startDMA(flushIdx)
}
