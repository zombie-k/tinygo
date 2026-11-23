//go:build tinygo

package oled

import (
	"image/color"
	"machine"
	"time"

	"tinygo.org/x/tinyfont"
	"tinygo.org/x/tinyfont/proggy"
)

/*
================================================================================
SSD1306 帧缓冲与 I2C 数据格式
================================================================================
帧缓冲每帧 1025 字节：
  [0]      0x40        数据流控制字节（后续全部是 GDDRAM 数据）
  [1..]    1024 字节   8 页 × 128 列，每字节一列 8 个像素
--------------------------------------------------------------------------------
列/页地址范围在初始化命令中一次性设置：
  0x21 0 127（列 0..127）+ 0x22 0 7（页 0..7）
之后每次刷屏只发 0x40 + 1024 字节；水平寻址会自动递增/回绕。
像素 (x,y)：页 = y/8，位 = y%8，索引 = 1 + x + 页×128。
双缓冲：前台正在 DMA 发送，后台绘制；Flush 交换后启动 DMA。
DMA 不可用/关闭时 Flush 回退到 machine.I2C 阻塞发送整帧。
================================================================================
*/

const (
	headerLen = 1
	dataLen   = Width * Height / 8 // 1024
	frameLen  = headerLen + dataLen
)

// 初始化命令（不包含 0x00 控制字节）。
var initCmds = [31]byte{
	0xAE,       // 关闭显示
	0x20, 0x00, // 水平寻址
	0x21, 0x00, 0x7F, // 列地址范围 0..127
	0x22, 0x00, 0x07, // 页地址范围 0..7
	0xD5, 0x80, // 时钟分频
	0xA8, 0x3F, // 复用率 64
	0xD3, 0x00, // 显示偏移
	0x40,       // 起始行
	0x8D, 0x14, // 电荷泵
	0xA1,       // 段重映射
	0xC8,       // COM 扫描方向
	0xDA, 0x12, // COM 引脚配置
	0x81, 0xCF, // 对比度
	0xD9, 0xF1, // 预充电
	0xDB, 0x40, // VCOMH
	0xA4, // 全屏点亮
	0xA6, // 正常显示
	0xAF, // 开启显示
}

// SSD1306 是 128×64 OLED 的硬件实现。
type SSD1306 struct {
	i2c  *machine.I2C
	addr uint8

	bufs  [2][frameLen]byte
	front uint8
	back  uint8

	width, height int16
	useDMA        bool
	dmaOK         bool
	busy          bool
}

// NewSSD1306 初始化屏幕并准备双缓冲/DMA。
func NewSSD1306(i2c *machine.I2C, addr uint8) *SSD1306 {
	o := &SSD1306{
		i2c:    i2c,
		addr:   addr,
		width:  Width,
		height: Height,
		useDMA: true,
	}
	for i := 0; i < 2; i++ {
		o.bufs[i][0] = 0x40
	}
	o.initDisplay()
	o.dmaOK = o.initDMA()
	o.Clear()
	o.Flush()
	return o
}

func (o *SSD1306) initDisplay() {
	var buf [1 + len(initCmds)]byte
	buf[0] = 0x00 // 后续字节为命令
	copy(buf[1:], initCmds[:])
	_ = o.i2c.Tx(uint16(o.addr), buf[:], nil)
}

// Clear 清空后台缓冲区的 1024 字节显存。
func (o *SSD1306) Clear() {
	buf := &o.bufs[o.back]
	for i := headerLen; i < frameLen; i++ {
		buf[i] = 0
	}
}

// ClearLine 清空指定行（8 像素高）对应的 128 字节。
func (o *SSD1306) ClearLine(row int) {
	if row < 0 || row >= Rows {
		return
	}
	buf := &o.bufs[o.back]
	start := headerLen + row*Width
	for i := start; i < start+Width; i++ {
		buf[i] = 0
	}
}

// SetPixel 写入后台缓冲区；实现 tinyfont 的 Displayer 接口。
func (o *SSD1306) SetPixel(x, y int16, c color.RGBA) {
	if x < 0 || x >= o.width || y < 0 || y >= o.height {
		return
	}
	page := y / 8
	bit := uint8(y % 8)
	idx := headerLen + int(x) + int(page)*Width
	buf := &o.bufs[o.back]
	if c.R > 0 || c.G > 0 || c.B > 0 {
		buf[idx] |= 1 << bit
	} else {
		buf[idx] &^= 1 << bit
	}
}

// textDisplayer 适配 tinyfont 需要的 drivers.Displayer 接口：
// 该接口要求 Display() error，而本包对外的 Screen.Display() 是非阻塞无返回值。
type textDisplayer struct{ o *SSD1306 }

func (t textDisplayer) Size() (int16, int16) { return t.o.Size() }
func (t textDisplayer) SetPixel(x, y int16, c color.RGBA) {
	t.o.SetPixel(x, y, c)
}
func (t textDisplayer) Display() error { return nil }

// ShowText 在 (x,y) 处按 tinyfont 基线写文字。
func (o *SSD1306) ShowText(x, y int16, text string) {
	white := color.RGBA{255, 255, 255, 255}
	tinyfont.WriteLine(textDisplayer{o: o}, &proggy.TinySZ8pt7b, x, y, text, white)
}

// ShowLine 在 0..7 行显示文字，自动裁剪到一行字符预算。
func (o *SSD1306) ShowLine(row int, text string) {
	o.ShowText(0, LineY(row), Fit(text, DefaultCols))
}

// Flush 交换前后台并启动显示；DMA 忙或启动失败时返回 false/回退阻塞。
func (o *SSD1306) Flush() bool {
	if o.busy && !o.pollDMA() {
		return false
	}
	o.front, o.back = o.back, o.front
	if o.useDMA && o.dmaOK {
		if o.startDMA(o.front) {
			return true
		}
	}
	o.flushBlocking(o.front)
	return true
}

// Display 兼容旧 API：等价于 Flush（非阻塞）。
func (o *SSD1306) Display() { o.Flush() }

// Wait 等待当前 DMA/阻塞传输完成。
func (o *SSD1306) Wait() {
	for o.busy {
		o.pollDMA()
	}
}

// SetDMA 开/关 DMA 刷新；关闭时等待当前传输完成。
func (o *SSD1306) SetDMA(enabled bool) {
	if !enabled {
		o.Wait()
	}
	o.useDMA = enabled
}

// Size 返回屏幕尺寸。
func (o *SSD1306) Size() (int16, int16) { return o.width, o.height }

func (o *SSD1306) flushBlocking(index uint8) {
	_ = o.i2c.Tx(uint16(o.addr), o.bufs[index][:], nil)
}

// RecoverI2C 用 9 个时钟脉冲 + STOP 解除从机拉死（通用 I2C 恢复）。
func RecoverI2C(scl, sda machine.Pin) {
	scl.Configure(machine.PinConfig{Mode: machine.PinOutput})
	sda.Configure(machine.PinConfig{Mode: machine.PinInput})
	for i := 0; i < 9; i++ {
		if sda.Get() {
			break
		}
		scl.Low()
		time.Sleep(10 * time.Microsecond)
		scl.High()
		time.Sleep(10 * time.Microsecond)
	}
	scl.Low()
	time.Sleep(10 * time.Microsecond)
	sda.Configure(machine.PinConfig{Mode: machine.PinOutput})
	sda.Low()
	time.Sleep(10 * time.Microsecond)
	scl.High()
	time.Sleep(10 * time.Microsecond)
	sda.High()
	time.Sleep(10 * time.Microsecond)
}
