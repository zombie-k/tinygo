package main

import (
	"fmt"
	"image/color"
	"machine"
	"time"

	"tinygo.org/x/drivers/ssd1306"
	"tinygo.org/x/tinyfont"
	"tinygo.org/x/tinyfont/freemono"
)

var (
	uart = machine.UART1
	led  = machine.LED
)

func main() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	time.Sleep(2 * time.Second)
	uart.Write([]byte("\r\n=== OLED Auto-Scan Diagnostic ===\r\n"))

	// 定义要扫描的 I2C 总线
	// I2C0 -> PB6 (SCL), PB7 (SDA)
	// I2C1 -> PB10 (SCL), PB11 (SDA)
	busses := []struct {
		name string
		bus  *machine.I2C
	}{
		{"I2C0 (PB6/PB7)", machine.I2C0},
		{"I2C1 (PB10/PB11)", machine.I2C1},
	}

	var oledDevice *ssd1306.Device
	var foundAddr uint8

	// --- 1. 扫描总线 ---
	for _, b := range busses {
		uart.Write([]byte(fmt.Sprintf("Scanning %s...\r\n", b.name)))

		err := b.bus.Configure(machine.I2CConfig{Frequency: 400 * 1000})
		if err != nil {
			uart.Write([]byte("  Config Error: " + err.Error() + "\r\n"))
			continue
		}

		// OLED 常见地址只有 0x3C 和 0x3D
		for _, addr := range []uint8{0x3C, 0x3D} {
			err := b.bus.Tx(uint16(addr), []byte{0x00}, nil)
			if err == nil {
				msg := fmt.Sprintf("  [FOUND] Device at 0x%02X on %s!\r\n", addr, b.name)
				uart.Write([]byte(msg))

				// 尝试初始化
				dev := ssd1306.NewI2C(b.bus)
				dev.Configure(ssd1306.Config{
					Width:    128,
					Height:   64,
					Address:  uint16(addr),
					VccState: ssd1306.SWITCHCAPVCC, // 关键：开启内部升压泵
				})

				oledDevice = dev
				foundAddr = addr
				_ = foundAddr
				goto Found
			}
		}
	}

Found:
	if oledDevice == nil {
		uart.Write([]byte("\r\n[ERROR] No OLED found.\r\n"))
		uart.Write([]byte("Check wiring: VCC=3.3V/5V, GND, SDA, SCL.\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(100 * time.Millisecond)
		}
	}

	// --- 2. 显示测试 ---
	uart.Write([]byte("[TEST] Attempting to draw pixels...\r\n"))

	oledDevice.ClearBuffer()

	// 画一个边框
	for x := int16(0); x < 128; x++ {
		oledDevice.SetPixel(x, 0, color.RGBA{255, 255, 255, 255})
		oledDevice.SetPixel(x, 63, color.RGBA{255, 255, 255, 255})
	}
	for y := int16(0); y < 64; y++ {
		oledDevice.SetPixel(0, y, color.RGBA{255, 255, 255, 255})
		oledDevice.SetPixel(127, y, color.RGBA{255, 255, 255, 255})
	}

	// 写字
	white := color.RGBA{255, 255, 255, 255}
	tinyfont.WriteLine(oledDevice, &freemono.Bold9pt7b, 10, 30, "OLED OK!", white)

	// 刷新显存 (如果不调用这个，屏幕永远是黑的)
	oledDevice.Display()

	uart.Write([]byte("[SUCCESS] Display command sent.\r\n"))

	// 动态闪烁测试
	for {
		led.Set(!led.Get())
		time.Sleep(1 * time.Second)
	}
}
