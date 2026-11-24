package display

import (
	"image/color"
	"machine"
	"time"
	"tinygo.org/x/drivers/ssd1306"
	"tinygo.org/x/tinyfont"
	"tinygo.org/x/tinyfont/proggy"
)

/****
SSD1306 的显存结构 (Page Addressing)
SSD1306 将屏幕垂直方向分成了 8 个页 (PAGES)，每个页的高度是 8 个像素。
屏幕尺寸：128 (宽) x 64 (高)
页数：64 / 8 = 8 PAGES (Page 0 ~ Page 7)
每一页：包含 128 个列（Column），每一列对应 1 个字节（8 bits）。
关键点： 一个字节代表的是 竖着的一列 8 个像素，而不是横着的一行。
Bit 0：对应这一列的最上面一个像素。
Bit 7：对应这一列的最下面一个像素。

x=0   x=1   x=2   ...   x=127
      +-----+-----+-----+     +-----+
y=0   | Bit0| Bit0|     |     |     |  -> Page 0 的字节
y=1   | Bit1| Bit1| ... |     |     |     (Index: 0 ~ 127)
...   | ... | ... |     |     |     |
y=7   | Bit7| Bit7|     |     |     |
      +-----+-----+-----+     +-----+
y=8   | Bit0|     |     |     |     |  -> Page 1 的字节
...   | ... |     | ... |     |     |     (Index: 128 ~ 255)
y=15  | Bit7|     |     |     |     |
      +-----+-----+-----+     +-----+
...
*/

// OLED 极简封装
type OLED struct {
	device *ssd1306.Device
	width  int16
	height int16
}

// RecoverI2C 尝试解除 I2C 总线死锁 (通用版，使用 time.Sleep)
func RecoverI2C(scl, sda machine.Pin) {
	// 配置为输出手动控制
	scl.Configure(machine.PinConfig{Mode: machine.PinOutput})
	// SDA 先配置为输入，检查是否被拉低
	sda.Configure(machine.PinConfig{Mode: machine.PinInput})

	// 模拟 9 个时钟脉冲，尝试“骗”从机释放 SDA
	for i := 0; i < 9; i++ {
		if sda.Get() {
			break // SDA 已被释放
		}
		scl.Low()
		time.Sleep(10 * time.Microsecond)
		scl.High()
		time.Sleep(10 * time.Microsecond)
	}

	// 发送 STOP 信号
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

// NewOLED 初始化并返回 OLED 对象
func NewOLED(i2c *machine.I2C, addr uint8) *OLED {
	// 1. 初始化驱动
	dev := ssd1306.NewI2C(i2c)
	dev.Configure(ssd1306.Config{
		Width:    128,
		Height:   64,
		Address:  uint16(addr),
		VccState: ssd1306.SWITCHCAPVCC,
	})

	o := &OLED{
		device: dev,
		width:  128,
		height: 64,
	}

	o.Clear()
	return o
}

// Clear 清空缓冲区
func (o *OLED) Clear() {
	o.device.ClearBuffer()
}

func (o *OLED) ClearLine(row int) {
	if row < 0 || row > 7 {
		return
	}

	// 定义黑色 (关闭像素)
	black := color.RGBA{0, 0, 0, 255}

	// 计算该行的 Y 轴范围 (每行 8 像素高)
	startY := int16(row * 8)
	endY := startY + 8

	// 遍历该行的所有像素并设为黑色
	// 注意：这里使用 SetPixel 是因为 buffer 是私有的，这是最安全的做法
	for x := int16(0); x < o.width; x++ {
		for y := startY; y < endY; y++ {
			o.device.SetPixel(x, y, black)
		}
	}
}

// Display 刷新显示
func (o *OLED) Display() {
	o.device.Display()
}

// ShowText 在指定坐标显示文字 (底层方法)
func (o *OLED) ShowText(x, y int16, text string) {
	white := color.RGBA{255, 255, 255, 255}
	// 换回 Proggy Tiny 字体，这是标准库中最小的可用字体
	tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, x, y, text, white)
}

// ShowLine 在指定行 (0-7) 显示调试信息
// 屏幕被垂直分为 8 行，每行高度 8 像素，紧凑排列
func (o *OLED) ShowLine(row int, text string) {
	if row < 0 || row > 7 {
		return
	}
	// 行高 8px (0-7行 占满 64px)
	// 字体基线：y = row * 8 + 7
	y := int16(row*8 + 7)
	o.ShowText(0, y, text)
}

// ShowMarquee 在指定行滚动显示长文本
// row: 行号 (0-7)
// text: 要显示的文本
// tick: 外部传入的计数器 (如 counter)，用于控制滚动位置
func (o *OLED) ShowMarquee(row int, text string, tick int) {
	if row < 0 || row > 7 {
		return
	}
	y := int16(row*8 + 7)
	white := color.RGBA{255, 255, 255, 255}

	// 1. 计算文本总像素宽度
	// tinyfont.LineWidth 返回 uint32，需要转为 int
	w32, _ := tinyfont.LineWidth(&proggy.TinySZ8pt7b, text)
	textWidth := int(w32)

	// 2. 如果文本短于屏幕宽度(128)，直接显示，不滚动
	if textWidth <= 128 {
		tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, 0, y, text, white)
		return
	}

	// 3. 滚动逻辑
	gap := 30                     // 首尾相接时的间距 (像素)
	totalCycle := textWidth + gap // 完整滚动周期的长度

	// 计算当前的位移量
	// tick * 4 表示每帧移动 4 像素 (速度)
	// % totalCycle 保证 offset 永远在 0 到 totalCycle 之间循环
	offset := (tick * 4) % totalCycle

	// 绘制第一部分 (随着 offset 增大，x1 会变成负数，文字向左移)
	x1 := int16(-offset)
	tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, x1, y, text, white)

	// 绘制第二部分 (实现无缝循环)
	// 当第一部分的尾部进入屏幕时，在右侧 gap 处绘制第二份文本
	x2 := x1 + int16(textWidth) + int16(gap)
	if x2 < 128 {
		tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, x2, y, text, white)
	}
}
