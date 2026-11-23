// Package display 封装 SSD1306 128×64 OLED 的常用显示操作（清屏、按行显示、
// 长文本滚动）。
//
// SSD1306 显存采用页寻址（page addressing）：屏幕垂直方向分 8 页，每页 8 像素高；
// 每页 128 列，每列 1 字节，字节的 bit0..bit7 从上到下对应该列的 8 个像素。
// 因此整屏缓冲为 8×128 = 1024 字节，像素 (x,y) 位于第 y/8 页、第 x 列的第 y%8 位。
// 驱动库 ssd1306 在内存中维护这份缓冲：SetPixel/WriteLine 只修改内存，
// 调用 Display() 才通过 I2C 把整屏（1KB）发送到屏幕。
//
// I2C 速率影响刷新耗时：400kHz 快速模式下 1KB 约 25ms，100kHz 标准模式约 100ms。
// 刷新过于频繁会长时间占用总线并拖慢主循环，按需刷新即可。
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
SSD1306 将屏幕垂直方向分成了 8 个页 (Pages)，每个页的高度是 8 个像素。
屏幕尺寸：128 (宽) x 64 (高)
页数：64 / 8 = 8 Pages (Page 0 ~ Page 7)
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

显存总大小 = 8 页 × 128 列 × 1 字节 = 1024 字节。按行（row 0..7）组织的
ShowLine/ClearLine 正好每次操作一个页（8 像素高），与显存结构一一对应。
*/

// OLED 极简封装：持有 SSD1306 驱动、屏幕尺寸，所有绘图先写入驱动内部缓冲区，
// 最后统一 Display 刷新。
type OLED struct {
	device *ssd1306.Device
	width  int16
	height int16
}

// RecoverI2C 尝试解除 I2C 总线死锁 (通用版，使用 time.Sleep)。
//
// 死锁场景：从机（OLED）在传输中途复位或掉电，可能把 SDA 一直拉低，主机无法
// 发起新的 START。恢复方法是手工模拟时钟，让从机把尚未移出的字节（最多 8 位
// 数据 + 1 位 ACK）发完并释放 SDA：
//  1. SCL 配置为输出、SDA 配置为输入（只监听不驱动），先检查 SDA 是否已被释放；
//  2. 最多输出 9 个时钟脉冲（10µs 半周期 ≈ 50kHz），每个脉冲后若发现 SDA 变高
//     说明从机已释放，立即停止；
//  3. 手工产生 STOP 条件（SCL 高电平期间 SDA 由低变高），把总线恢复到空闲态。
//
// 结束后 SCL/SDA 均为高电平；调用方应重新初始化 I2C 外设再访问设备。
// 若 SDA 始终为低，可能是硬件短路或从机未供电，需要检查接线。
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

	// 发送 STOP 信号：SCL 高电平期间 SDA 由低变高。
	// 先把 SCL 拉低、SDA 拉低准备好电平，再抬高 SCL，最后抬高 SDA。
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

// NewOLED 初始化并返回 OLED 对象。
//
// i2c 为已配置好的总线（如 machine.I2C0）；addr 为 7 位从机地址，常见模块
// 背面跳线选择 0x3C 或 0x3D。VccState=SWITCHCAPVCC 表示使用模块内部电荷泵
// 从 3.3V 产生 OLED 所需的高压，无需外部 VCC。初始化最后清空内存缓冲；
// 若初始化时总线异常，可先调用 RecoverI2C 再重试。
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

// Clear 清空缓冲区（只改内存，需再调用 Display 才会真正清屏）。
// 整块缓冲清零即所有页所有像素熄灭。
func (o *OLED) Clear() {
	o.device.ClearBuffer()
}

// ClearLine 清除指定行（row 0..7）对应的一个页。
// 每行高 8 像素，Y 范围是 [row*8, row*8+8)；行的概念与 SSD1306 的页一一对应。
// 由于驱动库的缓冲区不对外暴露，这里逐像素 SetPixel 置黑（每行 128×8 次），
// 只修改内存，仍需 Display 才会刷新到屏幕。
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

// Display 把内存缓冲通过 I2C 整屏刷新到 OLED。
// 一次传输 1024 字节：400kHz 下约 25ms，100kHz 下约 100ms，调用不宜过于频繁。
func (o *OLED) Display() {
	o.device.Display()
}

// ShowText 在指定坐标显示文字 (底层方法)。
// (x, y) 中 x 为起始列，y 为字体基线（baseline）所在行：字形的下沿在 y，
// 主体位于 y 上方约 7 个像素内。使用 proggy.TinySZ8pt7b 点阵字体，字符高 8 像素、
// 宽约 6 像素（含字间距），只写入缓冲区，需 Display 刷新。
func (o *OLED) ShowText(x, y int16, text string) {
	white := color.RGBA{255, 255, 255, 255}
	// 换回 Proggy Tiny 字体，这是标准库中最小的可用字体
	tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, x, y, text, white)
}

// ShowLine 在指定行 (0-7) 显示调试信息
// 屏幕被垂直分为 8 行，每行高度 8 像素，紧凑排列。
// 行内只显示单行文本，不做滚动；超宽部分会被裁剪，需要滚动请用 ShowMarquee。
// 本方法不会清除旧内容，更新一行前应调用 ClearLine(row) 再重绘，避免残留字符。
func (o *OLED) ShowLine(row int, text string) {
	if row < 0 || row > 7 {
		return
	}
	// 行高 8px (0-7行 占满 64px)
	// 字体基线：y = row * 8 + 7
	// 这样字形（高 8px）恰好落在本行 8 像素内，不会侵入相邻行。
	y := int16(row*8 + 7)
	o.ShowText(0, y, text)
}

// ShowMarquee 在指定行滚动显示长文本
// row: 行号 (0-7)
// text: 要显示的文本
// tick: 外部传入的计数器 (如 counter)，用于控制滚动位置
//
// 滚动模型：文本占 textWidth 像素，尾部再加 gap 像素的空白，构成一个长度
// totalCycle = textWidth + gap 的循环单元。每帧位移 offset = (tick*4) % totalCycle，
// 即 tick 每增加 1 文字左移 4 像素；绘制两份文本——第一份从 x=-offset 开始，
// 第二份接在第一份尾部（相隔 gap）。当第一份移出屏幕时，第二份正好从右侧进入，
// 循环往复即形成无缝滚动。
//
// 使用方式：在刷新循环中递增 tick，并在每次绘制前 Clear（或 ClearLine）清掉
// 上一帧，最后调用 Display。文本宽度不超过 128 像素时直接静态显示。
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
	totalCycle := textWidth + gap // 完整滚动周期的长度：text 宽 + 尾部间隔

	// 计算当前的位移量
	// tick * 4 表示每帧移动 4 像素 (速度)
	// % totalCycle 保证 offset 永远在 0 到 totalCycle 之间循环
	offset := (tick * 4) % totalCycle

	// 绘制第一部分 (随着 offset 增大，x1 会变成负数，文字向左移)
	x1 := int16(-offset)
	tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, x1, y, text, white)

	// 绘制第二部分 (实现无缝循环)
	// 当第一部分的尾部进入屏幕时，在右侧 gap 处绘制第二份文本
	// 第二份的起点 = 第一份起点 + 文本宽 + 间隔；只有它进入屏幕 (x2<128) 才绘制，
	// 这样循环单元首尾相接，屏幕上始终有连续的文字流。
	x2 := x1 + int16(textWidth) + int16(gap)
	if x2 < 128 {
		tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, x2, y, text, white)
	}
}
