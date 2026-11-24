package main

import (
	"image/color"
	"machine"
	"strconv"
	"time"

	"tinygo.org/x/drivers/ssd1306"
	"tinygo.org/x/tinyfont"
	"tinygo.org/x/tinyfont/proggy"
)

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

// Display 刷新显示
func (o *OLED) Display() {
	o.device.Display()
}

// ShowText 在指定坐标显示文字 (底层方法)
func (o *OLED) ShowText(x, y int16, text string) {
	white := color.RGBA{255, 255, 255, 255}
	tinyfont.WriteLine(o.device, &proggy.TinySZ8pt7b, x, y, text, white)
}

// ShowLine 在指定行 (0-7) 显示调试信息
// 屏幕被垂直分为 8 行，每行高度 8 像素
func (o *OLED) ShowLine(row int, text string) {
	if row < 0 || row > 7 {
		return
	}
	// TinySZ8pt7b 字体较小，适合 8px 行高
	// 计算基线位置: 第0行 y=7, 第1行 y=15 ... 第7行 y=63
	y := int16(row*8 + 7)
	o.ShowText(0, y, text)
}

func init() {
	RecoverI2C(machine.PB6, machine.PB7)

}

func main() {
	// 1. 执行总线恢复 (防止上一次断电导致的 I2C 死锁)

	// 2. 初始化 I2C 硬件
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	// 3. 初始化 OLED
	oled := NewOLED(machine.I2C1, 0x3C)

	counter := 0

	// 4. 主循环
	for {
		oled.Clear()

		// --- DEBUG 信息展示区 ---
		// 方便调试：直接指定行号显示不同参数
		oled.ShowLine(0, "--- SYSTEM DEBUG ---")
		oled.ShowLine(1, "I2C Init: OK")
		oled.ShowLine(2, "Mode: Active")
		oled.ShowLine(3, "Counter: "+strconv.Itoa(counter))
		oled.ShowLine(4, "What FUCK?")

		// 可以在不同行显示更复杂的参数
		if counter%2 == 0 {
			oled.ShowLine(5, "State: EVEN")
		} else {
			oled.ShowLine(5, "State: ODD")
		}

		oled.ShowLine(6, "sha?")
		oled.ShowLine(7, "Uptime: "+strconv.Itoa(counter*100)+"ms")

		// 刷新到屏幕
		oled.Display()

		counter++
		time.Sleep(100 * time.Millisecond)
	}
}
