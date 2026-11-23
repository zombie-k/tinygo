package dev

import (
	"machine"
)

// 简化版 SSD1306 I2C 驱动（128x64）。
// 第 1 步：使用 FlushBlocking() 正常显示文字。
// 第 2 步：使用 FlushDMA() 通过 DMA1 通道 6 + 中断 发送缓冲区。

type SSD1306I2C struct {
	i2c  *machine.I2C
	addr uint16

	buf [128 * 64 / 8]byte

	// txDMA 是稳定的 DMA 源缓冲区：[0] 为 0x40 控制字节，后面是 1024 字节的数据
	txDMA [1 + 128*64/8]byte
	busy  volatileBool
}

func NewSSD1306I2C(i2c *machine.I2C, addr uint8) *SSD1306I2C {
	d := &SSD1306I2C{i2c: i2c, addr: uint16(addr)}
	return d
}

func (d *SSD1306I2C) Init() {
	// 常见且经过验证的 SSD1306 128x64 I2C 初始化序列。
	// 初始化过程尽量简单，方便调试。
	d.writeCmd(
		0xAE,       // 关闭显示
		0xD5, 0x80, // 时钟分频
		0xA8, 0x3F, // 多路复用比
		0xD3, 0x00, // 显示偏移
		0x40,       // 起始行 = 0
		0x8D, 0x14, // 打开电荷泵
		0x20, 0x00, // 内存模式 = 水平寻址
		0xA1,       // 段重映射
		0xC8,       // COM 扫描方向重映射
		0xDA, 0x12, // COM 引脚设置
		0x81, 0x7F, // 对比度
		0xD9, 0xF1, // 预充电设置
		0xDB, 0x40, // vcomh 电压
		0xA4, // 恢复显示 RAM 内容
		0xA6, // 正常显示（非反相）
		0xAF, // 打开显示
	)
}

func (d *SSD1306I2C) Clear(on bool) {
	var b byte
	if on {
		b = 0xFF
	}
	for i := range d.buf {
		d.buf[i] = b
	}
}

func (d *SSD1306I2C) SetPixel(x, y int16, on bool) {
	if x < 0 || x >= 128 || y < 0 || y >= 64 {
		return
	}
	page := y >> 3
	bit := uint8(y & 7)
	i := int(page)*128 + int(x)
	if on {
		d.buf[i] |= (1 << bit)
	} else {
		d.buf[i] &^= (1 << bit)
	}
}

func (d *SSD1306I2C) DrawChar(x, y int16, ch byte) {
	if ch < 32 || ch > 126 {
		ch = '?'
	}
	g := font5x7[ch-32]
	// 5 columns + 1 blank column
	for col := int16(0); col < 5; col++ {
		line := g[col]
		for row := int16(0); row < 7; row++ {
			on := (line>>uint8(row))&1 != 0
			d.SetPixel(x+col, y+row, on)
		}
	}
	// spacing column
	for row := int16(0); row < 7; row++ {
		d.SetPixel(x+5, y+row, false)
	}
}

func (d *SSD1306I2C) DrawString(x, y int16, s string) {
	cx := x
	for i := 0; i < len(s); i++ {
		d.DrawChar(cx, y, s[i])
		cx += 6
		if cx > 127-6 {
			break
		}
	}
}

func (d *SSD1306I2C) FlushBlocking() {
	// 设置完整窗口（页 0..7，列 0..127），然后一次性发送所有字节
	d.writeCmd(0x21, 0, 127, 0x22, 0, 7)

	// 在数据前加上 0x40（数据流控制字节）
	d.txDMA[0] = 0x40
	copy(d.txDMA[1:], d.buf[:])
	_ = d.i2c.Tx(d.addr, d.txDMA[:], nil)
}

// writeCmd 发送一个或多个命令字节。
func (d *SSD1306I2C) writeCmd(cmd ...byte) {
	// 控制字节 0x00 表示后面是命令。
	tmp := make([]byte, 1+len(cmd))
	tmp[0] = 0x00
	copy(tmp[1:], cmd)
	_ = d.i2c.Tx(d.addr, tmp, nil)
}

type volatileBool struct{ v uint8 }

func (b *volatileBool) Set(x bool) {
	if x {
		b.v = 1
	} else {
		b.v = 0
	}
}

func (b *volatileBool) Get() bool { return b.v != 0 }
