// Command oled 是 SSD1306 128x64 OLED 的实机示例。
//
// 接线（PCB V2）：I2C1 SCL=PB6、SDA=PB7，地址 0x3C，400kHz。
// 数据流：
//
//	Draw（只改 fb.Buffer）
//	  → dev.Flush()：拷贝 0x40+1024B 到发送缓冲
//	  → DMA1_Channel6/I2C1_TX 整帧发送（不可用时阻塞回退）
//
// 本示例每 250ms 更新一次计数并重绘，展示：
//   - 初始化/清屏；
//   - 8 行文本（ShowLine）；
//   - 固定缓冲 + textfmt 的数值行；
//   - Flush 非阻塞与 Busy 收尾。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/oled_example.elf ./firmware/examples/oled
//	tinygo flash -target=bluepill ./firmware/examples/oled
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[oled] boot")

	// PCB V2 的 I2C1：OLED/PCA9685/MPU6050 共用；400kHz 是公共上限。
	// 先做 9 时钟恢复：上次传输中途复位时 OLED 可能拉住 SDA，导致 Init 失败。
	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	dev := oled.New(machine.I2C1, 0x3C)
	if err := dev.Init(); err != nil {
		demo.WriteLine("[oled] Init failed; recover bus and retry")
		// 重新烧录后常见：从机停在上一帧中途，SDA 被拉低。先 GPIO 恢复，
		// 再重配 I2C；重试一次仍失败才进入 LED 提示循环。
		oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
		machine.I2C1.Configure(machine.I2CConfig{
			Frequency: 400_000,
			SCL:       pins.I2CSCL,
			SDA:       pins.I2CSDA,
		})
		dev = oled.New(machine.I2C1, 0x3C)
		if err = dev.Init(); err != nil {
			demo.WriteLine("[oled] Init still failed; check 0x3C/PB6/PB7/pull-ups")
			for {
				pins.LED.Set(!pins.LED.Get())
				time.Sleep(500 * time.Millisecond)
			}
		}
	}
	demo.WriteLine("[oled] Init ok")
	if dev.DMAReady() {
		demo.WriteLine("[oled] DMA ready")
	} else {
		demo.WriteLine("[oled] DMA unavailable; blocking I2C")
	}

	var tick int
	var line [32]byte
	dmaReady := dev.DMAReady()
	for {
		b := dev.Buffer()
		b.Clear()
		b.ShowLine(0, "OLED demo1")
		b.ShowLine(1, "SSD1306 128x64")
		b.ShowLine(2, "I2C1 PB6/PB7")
		b.ShowLine(3, "full-frame DMA")
		b.ShowLine(4, "Flush nonblocking")
		b.ShowLine(5, "frame counter:")

		l := line[:0]
		l = append(l, "  t="...)
		l = textfmt.AppendItoa(l, tick)
		b.ShowLineBytes(6, l)
		b.ShowLine(7, "tinygo-claude")

		if !dev.Flush() {
			// DMA 仍在途/总线异常：本帧丢弃，下一轮重试；不要 Wait()。
			demo.WriteLine("[oled] Flush busy/drop")
			b.ShowLine(7, "[oled] Flush busy/drop")
		}
		if dmaReady && !dev.DMAReady() {
			demo.WriteLine("[oled] DMA fell back to blocking I2C")
			dmaReady = false
		}
		tick++
		demo.SleepMS(250)
	}
}
