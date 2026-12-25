package oled

import (
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"machine"
	"runtime/volatile"
)

// ---------------------------------------------------------------------------
// 显存尺寸：128 列 × 8 个 Page（每 Page 8 像素高）= 1024 字节。
// 单页 DMA 长度：1 字节数据控制头（0x40）+ 128 字节像素 = 129 字节（400 kHz 下 ~2.90 ms）。
// ---------------------------------------------------------------------------
const (
	WIDTH        = 128
	HEIGHT       = 64
	PAGES        = HEIGHT / 8 // 8
	BUF_LEN      = WIDTH * PAGES
	PAGE_DMA_LEN = 1 + WIDTH // 129 = 1×0x40 + 128×pix
)

// pageFrame 是「可直接给 DMA 当源」的单页显存块（129 字节连续布局，无结构体填充）：
//
//	[0]     = 0x40  ← I2C 控制字节：D/C#=1，后续为 GDDRAM 像素数据
//	[1..128] = 128B ← 本页 128 列像素（每字节对应 8 行垂直像素，LSB 在上）
type pageFrame struct {
	ctrl byte        // 必须保持 0x40
	pix  [WIDTH]byte // 按列索引 0..127
}

// Device 表示挂在 I2C1 上的 SSD1306（128×64）。
// addr 为 7 位 I2C 地址（常见 0x3C）；手写寄存器发地址时使用 addr<<1。
type Device struct {
	i2c  *machine.I2C
	addr uint16

	pages    [PAGES]pageFrame // 单缓冲 8 页连续显存（1,032 B，较双缓冲省 1,018 B）
	nextPage uint8            // FlushAsync 轮询刷新的下一页索引（0..7）
	busy     volatile.Register8

	width, height int16
}

// New 创建 SSD1306 设备对象，不访问总线。
// 调用方须已配置好 i2c（通常 400 kHz，PB6/PB7）；此处注册 AbortDMA 到 i2cbus 以便控制事务抢占。
func New(i2c *machine.I2C, addr uint8) *Device {
	d := &Device{
		i2c:    i2c,
		addr:   uint16(addr),
		width:  WIDTH,
		height: HEIGHT,
	}
	for p := 0; p < PAGES; p++ {
		d.pages[p].ctrl = 0x40
	}
	i2cbus.SetDisplayPreempt(AbortDMA)
	return d
}

// Init 发送 SSD1306 上电初始化序列并阻塞刷黑屏以确认总线链路正常。
func (d *Device) Init() {
	d.writeCmd(
		0xAE,
		0xD5, 0x80,
		0xA8, 0x3F,
		0xD3, 0x00,
		0x40,
		0x8D, 0x14,
		0x20, 0x00,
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
	d.Flush()
}

// Busy 返回当前是否仍有 DMA（或非 F103 阻塞桩）正在占用 I2C 总线。
func (d *Device) Busy() bool {
	return d.busy.Get() != 0
}

// WaitIdle 有界忙等 busy 清零；若因 EMI/总线异常超时则主动 AbortDMA 释放总线锁。
func (d *Device) WaitIdle() {
	for i := 0; i < 2_000_000 && d.Busy(); i++ {
	}
	if d.Busy() {
		AbortDMA()
	}
}

// Clear 清空全部 8 页显存像素（保留每页 ctrl=0x40），不触发 I2C 传输。
func (d *Device) Clear() {
	for p := 0; p < PAGES; p++ {
		pix := d.pages[p].pix[:]
		for i := range pix {
			pix[i] = 0
		}
	}
}

// ClearPage 清空指定页（0..7）显存像素，便于单行增量重绘。
func (d *Device) ClearPage(page uint8) {
	if page >= PAGES {
		return
	}
	pix := d.pages[page].pix[:]
	for i := range pix {
		pix[i] = 0
	}
}

// SetPixel 写入单缓冲显存像素（page = y>>3，bit = y&7）。
func (d *Device) SetPixel(x, y int16, on bool) {
	if x < 0 || x >= d.width || y < 0 || y >= d.height {
		return
	}
	page := y >> 3
	bit := uint8(y & 7)
	if on {
		d.pages[page].pix[x] |= 1 << bit
	} else {
		d.pages[page].pix[x] &^= 1 << bit
	}
}

// ShowLine 在第 row（0..7）页绘制一行 5×7 ASCII 文本。
func (d *Device) ShowLine(row int, text string) {
	d.ShowLineBytes(row, []byte(text))
}

// ShowLineBytes 与 ShowLine 相同，但接受 []byte，用于主循环零分配拼行。
func (d *Device) ShowLineBytes(row int, text []byte) {
	if row < 0 || row >= PAGES {
		return
	}
	d.drawBytes(0, int16(row*8), text)
}

func (d *Device) drawBytes(x, y int16, s []byte) {
	cx := x
	for i := 0; i < len(s); i++ {
		d.drawChar(cx, y, s[i])
		cx += 6 // 5 像素字宽 + 1 列空隙
		if cx > WIDTH-6 {
			break
		}
	}
}

func (d *Device) drawChar(x, y int16, ch byte) {
	for col := int16(0); col < 5; col++ {
		line := fontGlyphByte(ch, int(col))
		for row := int16(0); row < 7; row++ {
			on := (line>>uint8(row))&1 != 0
			d.SetPixel(x+col, y+row, on)
		}
	}
}

// writeCmdLocked 在已持 i2cbus 锁时发送 SSD1306 命令序列（零堆分配）。
func (d *Device) writeCmdLocked(cmd ...byte) bool {
	var tmp [32]byte
	if 1+len(cmd) > len(tmp) {
		return false
	}
	tmp[0] = 0x00 // Co=0, D/C#=0 -> Command
	copy(tmp[1:], cmd)
	return d.i2c.Tx(d.addr, tmp[:1+len(cmd)], nil) == nil
}

// writeCmd 等待空闲并持锁发送初始化命令，不抢占控制事务。
func (d *Device) writeCmd(cmd ...byte) {
	d.WaitIdle()
	if !i2cbus.Lock() {
		return
	}
	d.writeCmdLocked(cmd...)
	i2cbus.Unlock()
}

// FlushPage 阻塞刷新单个 Page（0..7），用于启动首帧或带板冒烟示例。
func (d *Device) FlushPage(page uint8) {
	if page >= PAGES {
		return
	}
	d.WaitIdle()
	if !d.beginPageFlush(page, true) {
		return
	}
	d.WaitIdle()
}

// Flush 阻塞顺序刷完 8 个 Page（整屏刷新，Init 使用）。
func (d *Device) Flush() {
	for p := uint8(0); p < PAGES; p++ {
		d.FlushPage(p)
	}
}

// FlushPageAsync 以非阻塞 129B DMA 刷新指定页（0..7，400 kHz 下 ~2.90 ms）。
//   - page 越界或上一笔 DMA 未完成 -> 返回 false；
//   - I2C 总线正被舵机/MPU 占用（TryLock 失败）-> 返回 false；
//   - 成功启动 DMA 后立即返回，完成后由 DMA1_Ch6 ISR 自动 Unlock i2cbus。
func (d *Device) FlushPageAsync(page uint8) bool {
	if page >= PAGES || d.Busy() {
		return false
	}
	return d.beginPageFlush(page, false)
}

// FlushAsync 兼容旧调用方的非阻塞刷新入口：每次轮询刷新 1 个 Page（129B DMA），
// 连续调用 8 次即完成一整屏刷新，避免全屏 23.06 ms DMA 遭 20 ms MPU 抢占饥饿。
func (d *Device) FlushAsync() bool {
	if !d.FlushPageAsync(d.nextPage) {
		return false
	}
	d.nextPage = (d.nextPage + 1) & (PAGES - 1)
	return true
}

// beginPageFlush：
//  1. 获取/尝试获取 i2cbus 锁；
//  2. 发送单页窗口命令：列 0..127，页 page..page；
//  3. 启动 129B 单页 DMA（持锁至 TC ISR 或 AbortDMA）。
func (d *Device) beginPageFlush(page uint8, block bool) bool {
	if block {
		if !i2cbus.Lock() {
			return false
		}
	} else if !i2cbus.TryLock() {
		return false
	}

	if !d.writeCmdLocked(0x21, 0, WIDTH-1, 0x22, page, page) {
		i2cbus.Unlock()
		return false
	}

	if !d.startPageDMA(page) {
		i2cbus.Unlock()
		return false
	}
	return true
}
