package main

import (
	"github.com/zombie-k/tinygo/legacy/pkg/oled-display/display"
	"github.com/zombie-k/tinygo/legacy/pkg/oled-display/hardware"
	"image/color"
	"machine"
	"strconv"
	"time"
)

var led = machine.LED
var uart = machine.UART1

func main() {
	// 初始化LED（调试用）
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	// 初始化I2C
	i2c := hardware.NewI2CDevice(machine.I2C1)
	err := i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	if err != nil {
		// 错误处理：闪烁LED
		for {
			led.High()
			time.Sleep(100 * time.Millisecond)
			led.Low()
			time.Sleep(100 * time.Millisecond)
		}
	}

	// 初始化OLED

	//oled := display.NewSSD1306(i2c, 0x3C, led)
	oled := display.NewSSD1306(i2c, 0x3C, uart)
	if oled == nil {
		// 错误处理：快速闪烁LED
		for {
			led.High()
			time.Sleep(100 * time.Millisecond)
			led.Low()
			time.Sleep(100 * time.Millisecond)
		}
	}
	uart.Write([]byte("Hello \r\n"))
	// 显示启动画面
	showSplashScreen(oled)
	uart.Write([]byte("Hello 2\r\n"))
	//for i := 20; i > 0; i-- {
	//	machine.LED.Set(!machine.LED.Get())
	//	time.Sleep(100 * time.Millisecond)
	//}

	// 主循环
	counter := 0
	fps := 0
	lastFPSTime := time.Now()
	frameCount := 0

	for {
		// 计算FPS
		frameCount++
		if time.Since(lastFPSTime) >= time.Second {
			fps = frameCount
			frameCount = 0
			lastFPSTime = time.Now()
		}
		//uart.Write([]byte("counter: " + strconv.Itoa(int(counter)) + " start\r\n"))

		// 更新显示内容
		updateDisplay(oled, counter, fps)

		// 非阻塞交换缓冲区
		if !oled.SwapBuffers() {
			// DMA忙，跳过本次更新
			// 可以在这里统计跳过的帧数
			uart.Write([]byte("SwapBuffers\r\n"))
		}
		//uart.Write([]byte("counter: " + strconv.Itoa(int(counter)) + "\r\n"))

		led.Set(!led.Get())
		// 增加计数器
		counter++

		// 控制更新频率（~30FPS）
		time.Sleep(35 * time.Millisecond)
	}
}

// showSplashScreen 显示启动画面
func showSplashScreen(oled display.Display) {
	oled.Clear()

	// 绘制边框
	width, height := oled.Size()
	oled.DrawRect(0, 0, width, height, color.White, false)

	// 绘制标题
	oled.DrawText(20, 10, "STM32 OLED")
	oled.DrawText(15, 25, "Display Driver")

	// 绘制版本信息
	oled.DrawText(30, 45, "v1.0.0")

	oled.Display()
	return
}

// updateDisplay 更新显示内容
func updateDisplay(oled display.Display, counter, fps int) {
	oled.Clear()

	// 绘制状态栏
	drawStatusBar(oled, counter, fps)

	// 绘制内容区域
	drawContentArea(oled, counter)

	// 绘制页脚
	drawFooter(oled)
}

// drawStatusBar 绘制状态栏
func drawStatusBar(oled display.Display, counter, fps int) {
	// 状态栏背景
	oled.DrawRect(0, 0, 128, 10, color.White, true)

	// 状态栏文字（反色）
	//oled.Invert(true)
	oled.DrawText(2, 2, "STM32F103")
	oled.DrawText(85, 2, "FPS:"+strconv.Itoa(fps))
	oled.Invert(false)
}

// drawContentArea 绘制内容区域
func drawContentArea(oled display.Display, counter int) {
	// 绘制计数器
	oled.DrawText(10, 15, "Counter: "+strconv.Itoa(counter))

	// 绘制进度条
	drawProgressBar(oled, 10, 25, 108, 6, counter%100)

	// 绘制波形
	drawWaveform(oled, 10, 35, 108, 20, counter)

	// 绘制系统信息
	oled.DrawText(10, 60, "Mem: 32KB")
	oled.DrawText(70, 60, "I2C: 400kHz")
}

// drawFooter 绘制页脚
func drawFooter(oled display.Display) {
	// 页脚背景
	oled.DrawRect(0, 54, 128, 10, color.White, false)

	// 页脚文字
	oled.DrawText(40, 56, "TinyGo")
}

// drawProgressBar 绘制进度条
func drawProgressBar(oled display.Display, x, y, w, h int16, percent int) {
	// 进度条边框
	oled.DrawRect(x, y, w, h, color.White, false)

	// 进度条填充
	fillWidth := int16(float32(w-2) * float32(percent) / 100.0)
	if fillWidth > 0 {
		oled.DrawRect(x+1, y+1, fillWidth, h-2, color.White, true)
	}
}

// drawWaveform 绘制波形
func drawWaveform(oled display.Display, x, y, w, h int16, counter int) {
	// 波形背景
	oled.DrawRect(x, y, w, h, color.White, false)

	// 绘制正弦波
	prevY := int16(0)
	for i := int16(0); i < w; i++ {
		value := float32(counter)*0.1 + float32(i)*0.2
		sinValue := float32(sin(value))

		pixelY := y + h/2 + int16(sinValue*float32(h/2-1))

		if i > 0 {
			oled.DrawLine(x+i-1, prevY, x+i, pixelY, color.White)
		}

		prevY = pixelY
	}
}

// sin 正弦函数近似
func sin(x float32) float32 {
	// 简单的正弦近似
	x = x - float32(int(x/(2*3.14159)))*2*3.14159

	if x < -3.14159 {
		x += 2 * 3.14159
	} else if x > 3.14159 {
		x -= 2 * 3.14159
	}

	if x < 0 {
		return 1.27323954*x + 0.405284735*x*x
	} else {
		return 1.27323954*x - 0.405284735*x*x
	}
}
