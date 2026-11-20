package oleddma

import (
	"github.com/zombie-k/tinygo/pkg/i2cbus"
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
// 同时向 i2cbus 注册「控制可抢占显示」回调。
func New(i2c *machine.I2C, addr uint8) *Device {
	d := &Device{
		i2c:    i2c,
		addr:   uint16(addr),
		width:  Width,
		height: Height,
	}
	d.frames[0].ctrl = 0x40
	d.frames[1].ctrl = 0x40
	i2cbus.SetDisplayPreempt(AbortDMA)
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

// writeCmdLocked 已持 i2cbus 锁时发送命令（控制字节 0x00）。
func (d *Device) writeCmdLocked(cmd ...byte) {
	tmp := make([]byte, 1+len(cmd))
	tmp[0] = 0x00
	copy(tmp[1:], cmd)
	_ = d.i2c.Tx(d.addr, tmp, nil)
}

// writeCmd 短命令（初始化）：等总线，不抢占控制。
func (d *Device) writeCmd(cmd ...byte) {
	d.WaitIdle()
	if !i2cbus.Lock() {
		return
	}
	d.writeCmdLocked(cmd...)
	i2cbus.Unlock()
}

// Flush 阻塞刷完一帧（Init 用）。
func (d *Device) Flush() {
	d.WaitIdle()
	if !d.beginFlush(true) {
		return
	}
	d.WaitIdle()
}

// FlushAsync 低优先级：控制占总线或上帧 DMA 未完则跳过。
// 已启动的 DMA 可被 i2cbus.RunControl → AbortDMA 随时抢占。
func (d *Device) FlushAsync() bool {
	if d.Busy() {
		return false
	}
	return d.beginFlush(false)
}

func (d *Device) beginFlush(block bool) bool {
	if block {
		if !i2cbus.Lock() {
			return false
		}
	} else if !i2cbus.TryLock() {
		return false // 控制优先：显示让路
	}

	flushIdx := d.drawIdx
	d.drawIdx ^= 1

	d.writeCmdLocked(0x21, 0, 127, 0x22, 0, 7)
	if !d.startDMA(flushIdx) {
		i2cbus.Unlock()
		return false
	}
	return true
}
