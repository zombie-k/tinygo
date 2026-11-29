// Command watchdog_dma 验证 STM32F103 IWDG 硬件看门狗 + apprun.DisplayRunner（100ms
// DMA 超时强断）+ apprun.SonarFilter（三点中值滤波）的联合行为。
//
// 实机判据：
//
//  1. 正常运行时 LED 每 500ms 翻转，OLED 实时显示 tick、中值距离 mm 与 DMA 刷新次数；
//
//  2. 串口每秒打印一行状态，且 1s IWDG 持续被主循环喂狗不复位；
//
//  3. 将下方的 simulateHang 改为 true 后，故意卡死主循环 1.5s，应在约 1s 时观察到
//     MCU 被 IWDG 自动硬件复位并重新打印 "[watchdog_dma] boot"。
//
//     tinygo flash -target=bluepill ./firmware/examples/watchdog_dma
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// 改为 true 可验证 IWDG 在主循环卡死 ~1s 后自动触发硬件复位。
const simulateHang = false

func main() {
	pins := board.Akeman
	board.DisableJTAG()

	uart := pins.UART
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	apprun.BootSequence(uart, led, "\r\n[watchdog_dma] boot\r\n")
	if !dwt.IsEnabled() {
		uart.Write([]byte("[watchdog_dma] WARN: DWT disabled\r\n"))
	}

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	dev := oled.New(machine.I2C1, 0x3C)
	dev.Init()

	var disp apprun.DisplayRunner
	disp.Init(dev, 250, 50)
	var flt apprun.SonarFilter

	// 启动初始化全部完成后开启 1000ms 硬件看门狗。
	board.EnableWatchdog(1000)

	grid := apprun.NewTickGrid(10 * time.Millisecond)
	var tick uint32
	var lastMM int32 = -1
	var valid bool

	for {
		nowMs := grid.Next()
		board.FeedWatchdog()

		if tick%5 == 0 {
			if mm := sonar.TryRead(); mm >= 0 {
				flt.Push(mm, nowMs)
			}
			sonar.Trigger()
		}
		lastMM, valid = flt.Reading(nowMs, 150)

		disp.Service(nowMs, 250, 50, 100, func(d *oled.Device) {
			d.Clear()
			var buf [64]byte
			line := append(buf[:0], "IWDG+DMA OK"...)
			d.ShowLineBytes(0, line)

			line = append(buf[:0], "Tick:"...)
			line = textfmt.AppendItoa(line, int(tick))
			d.ShowLineBytes(1, line)

			line = append(buf[:0], "Sonar:"...)
			if valid {
				line = textfmt.AppendItoa(line, int(lastMM))
				line = append(line, "mm"...)
			} else {
				line = append(line, "--"...)
			}
			d.ShowLineBytes(2, line)
		})

		if tick%50 == 0 {
			led.Set(!led.Get())
		}
		if tick%100 == 0 {
			uart.Write([]byte("[watchdog_dma] alive\r\n"))
		}
		if simulateHang && tick == 300 {
			uart.Write([]byte("[watchdog_dma] simulating hang -> expect IWDG reset in ~1s\r\n"))
			for {
			}
		}
		tick++
	}
}
