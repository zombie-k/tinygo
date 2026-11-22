package main

import (
	"image/color"
	"machine"
	"strconv"
	"time"

	"tinygo.org/x/tinyfont"
	"tinygo.org/x/tinyfont/proggy"
)

// OLED 自定义高性能驱动
// 我们自己管理 buffer，以便实现局部刷新
type OLED struct {
	i2c    machine.I2C
	addr   uint8
	width  int16
	height int16
	buffer [1024]byte // 本地显存：128 * 64 / 8
}

// RecoverI2C 尝试解除 I2C 总线死锁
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

// NewOLED 初始化
func NewOLED(i2c machine.I2C, addr uint8) *OLED {
	o := &OLED{
		i2c:    i2c,
		addr:   addr,
		width:  128,
		height: 64,
	}
	o.Init()
	o.Clear()
	o.Display() // 初始全屏刷新
	return o
}

// Init 发送初始化序列
func (o *OLED) Init() {
	// 标准 SSD1306 初始化命令
	cmds := []byte{
		0xAE,       // Display Off
		0xD5, 0x80, // Clock Div
		0xA8, 0x3F, // Multiplex
		0xD3, 0x00, // Display Offset
		0x40,       // Start Line
		0x8D, 0x14, // Charge Pump
		0x20, 0x00, // Addressing Mode: Horizontal (自动换行)
		0xA1,       // Segment Remap
		0xC8,       // COM Scan Direction
		0xDA, 0x12, // COM Pins
		0x81, 0xCF, // Contrast
		0xD9, 0xF1, // Precharge
		0xDB, 0x40, // VCOM Detect
		0xA4, // Display All On Resume
		0xA6, // Normal Display
		0xAF, // Display On
	}
	for _, c := range cmds {
		o.writeCmd(c)
	}
}

// writeCmd 发送单字节命令
func (o *OLED) writeCmd(c byte) {
	o.i2c.Tx(uint16(o.addr), []byte{0x00, c}, nil)
}

// Clear 清空本地 buffer
func (o *OLED) Clear() {
	for i := range o.buffer {
		o.buffer[i] = 0
	}
}

// ClearLine 清空指定行的内存 (0-7)
func (o *OLED) ClearLine(row int) {
	if row < 0 || row > 7 {
		return
	}
	start := row * 128
	end := start + 128
	for i := start; i < end; i++ {
		o.buffer[i] = 0
	}
}

// SetPixel 实现 tinyfont 需要的接口
func (o *OLED) SetPixel(x, y int16, c color.RGBA) {
	if x < 0 || x >= o.width || y < 0 || y >= o.height {
		return
	}
	// SSD1306 显存排列：垂直 8 像素为一个 Byte (Page)
	page := y / 8
	bit := uint8(y % 8)
	idx := int(x) + int(page)*128

	if c.R > 0 || c.G > 0 || c.B > 0 {
		o.buffer[idx] |= (1 << bit)
	} else {
		o.buffer[idx] &^= (1 << bit)
	}
}

// Size 实现 tinyfont 需要的接口
func (o *OLED) Size() (int16, int16) {
	return o.width, o.height
}

// Display 全屏刷新 (慢，1024 字节)
func (o *OLED) Display() {
	o.writeCmd(0x21) // Column Addr
	o.writeCmd(0)
	o.writeCmd(127)
	o.writeCmd(0x22) // Page Addr
	o.writeCmd(0)
	o.writeCmd(7)

	// 发送数据
	o.sendDataBuffer(o.buffer[:])
}

// DisplayRow [核心优化] 仅刷新指定行 (快，128 字节)
// I2C 带宽消耗减少 87.5%
func (o *OLED) DisplayRow(row int) {
	if row < 0 || row > 7 {
		return
	}

	// 1. 设置 Page Address 仅指向当前行
	o.writeCmd(0x22)      // Set Page Address
	o.writeCmd(byte(row)) // Start Page
	o.writeCmd(byte(row)) // End Page

	// 2. 设置 Column Address (整行)
	o.writeCmd(0x21)
	o.writeCmd(0)
	o.writeCmd(127)

	// 3. 仅发送该行的 128 字节数据
	start := row * 128
	end := start + 128
	o.sendDataBuffer(o.buffer[start:end])
}

// sendDataBuffer 发送数据块
func (o *OLED) sendDataBuffer(data []byte) {
	// 构建带 Control Byte 的临时切片
	// 0x40 表示后续全是数据
	// 为了节省内存，我们分块发送，或者直接拼接
	// TinyGo 的 I2C Tx 实现通常可以处理大切片，但加上 0x40 需要一次拷贝
	// 这里使用分块发送以适应小内存设备

	chunkSize := 128 // 一次发一行
	buf := make([]byte, chunkSize+1)
	buf[0] = 0x40

	for i := 0; i < len(data); i += chunkSize {
		end := i + chunkSize
		if end > len(data) {
			end = len(data)
		}
		copy(buf[1:], data[i:end])
		o.i2c.Tx(uint16(o.addr), buf[:end-i+1], nil)
	}
}

// ShowText 通用文字显示
func (o *OLED) ShowText(x, y int16, text string) {
	white := color.RGBA{255, 255, 255, 255}
	tinyfont.WriteLine(o, &proggy.TinySZ8pt7b, x, y, text, white)

}

// ShowLine 显示某行并自动局部刷新
// 这是一个原子操作：清空内存 -> 绘字 -> 局部上传
func (o *OLED) ShowLine(row int, text string) {
	o.ClearLine(row)
	y := int16(row*8 + 7)
	o.ShowText(0, y, text)
	o.DisplayRow(row) // <--- 关键：只上传这一行
}

// ShowMarquee 跑马灯局部刷新
func (o *OLED) ShowMarquee(row int, text string, tick int) {
	o.ClearLine(row)
	y := int16(row*8 + 7)
	white := color.RGBA{255, 255, 255, 255}

	w32, _ := tinyfont.LineWidth(&proggy.TinySZ8pt7b, text)
	textWidth := int(w32)

	if textWidth <= 128 {
		tinyfont.WriteLine(o, &proggy.TinySZ8pt7b, 0, y, text, white)
	} else {
		gap := 30
		totalCycle := textWidth + gap
		offset := (tick * 4) % totalCycle
		x1 := int16(-offset)
		tinyfont.WriteLine(o, &proggy.TinySZ8pt7b, x1, y, text, white)
		x2 := x1 + int16(textWidth) + int16(gap)
		if x2 < 128 {
			tinyfont.WriteLine(o, &proggy.TinySZ8pt7b, x2, y, text, white)
		}
	}

	o.DisplayRow(row) // <--- 关键：只上传这一行
}

func main() {
	RecoverI2C(machine.PB6, machine.PB7)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	// 使用自定义的高性能 OLED 驱动
	oled := NewOLED(machine.I2C1, 0x3C)

	counter := 0
	longText := "High Performance: Partial refresh updates only 128 bytes per line!"

	// 1. 静态区域 (一次性绘制)
	oled.ClearLine(0)
	oled.ShowText(0, 7, "--- PERFORMANCE ---")
	oled.ClearLine(1)
	oled.ShowText(0, 15, "Mode: Optimized I2C")
	oled.ClearLine(6)
	oled.ShowText(0, 63, "Status: Ultra Fast")

	// 这里必须调用全屏刷新，因为我们手动操作了内存
	oled.Display()

	for {
		// 2. 动态区域 (使用 ShowLine 自动局部刷新)
		// 这些函数内部只会发送 128 字节，极快

		oled.ShowLine(2, "Count: "+strconv.Itoa(counter))

		oled.ShowMarquee(3, longText, counter)

		if counter%2 == 0 {
			oled.ShowLine(5, "Tick: (*)")
		} else {
			oled.ShowLine(5, "Tick: ( )")
		}

		oled.ShowLine(7, "BW: Saved 87%")

		// 注意：这里不需要再调用 oled.Display() 了
		// 因为上面的 ShowLine/ShowMarquee 已经完成了局部上传

		counter++
		// 由于 I2C 传输极快，我们可以大大减少等待时间，或者让动画更流畅
		time.Sleep(30 * time.Millisecond)
	}
}
