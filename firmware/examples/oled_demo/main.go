// 板级调用测试：firmware/drivers/oled（DMA + 双缓冲）+ i2cbus 控制优先。
// 对齐主仓 examples/oled 的三阶段流程（轻量冒烟，非全面回归）。
//
// 接线：I2C1 PB6/PB7，SSD1306 0x3C，UART1@115200，LED=PC13
//
//	./firmware/examples/oled_demo/flash.sh
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/drivers/i2cbus"
	"github.com/zombie-k/tinygo/firmware/drivers/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})

	disp := oled.New(i2c, 0x3C)
	disp.Init()
	uart.Write([]byte("oled: I2C1+DMA+dblbuf; control>display\r\n"))

	// ---- 阶段 1：纯显示，等 DMA 完成，屏上数字应跳动 ----
	for n := 0; n < 20; n++ {
		draw(disp, "phase1 count", "n="+itoa(n), "dblbuf+DMA", "")
		ok := flushWait(disp)
		led.Set(!led.Get())
		uart.Write([]byte("p1 n=" + itoa(n) + " flush=" + yn(ok) + "\r\n"))
		time.Sleep(80 * time.Millisecond)
	}

	// ---- 阶段 2：持续刷新（仍不抢占），确认离开 phase1 ----
	for n := 0; n < 40; n++ {
		draw(disp, "phase2 live", "n="+itoa(n), "no preempt", "OK")
		ok := flushWait(disp)
		led.Set(!led.Get())
		uart.Write([]byte("p2 n=" + itoa(n) + " flush=" + yn(ok) + "\r\n"))
		time.Sleep(80 * time.Millisecond)
	}

	// ---- 阶段 3：多数帧完整刷完；每 8 帧才 RunControl 抢一次 ----
	// 旧 bug：每帧 FlushAsync 后立刻 Abort → 屏永远停在 phase1 最后一帧。
	preempts := 0
	for n := 0; ; n++ {
		draw(disp, "phase3 preempt", "n="+itoa(n), "preempts="+itoa(preempts), "ctrl>oled")
		flushed := disp.FlushAsync()

		if n%8 == 0 {
			wasBusy := disp.Busy()
			i2cbus.RunControl(func() {
				time.Sleep(100 * time.Microsecond)
			})
			if wasBusy {
				preempts++
			}
			// 抢占后阻塞刷一帧干净画面，避免屏卡在残帧/旧帧
			disp.Clear()
			draw(disp, "phase3 preempt", "n="+itoa(n), "preempts="+itoa(preempts), "recovered")
			disp.Flush()
		} else {
			disp.WaitIdle()
		}

		led.Set(!led.Get())
		uart.Write([]byte(
			"p3 n=" + itoa(n) +
				" flush=" + yn(flushed) +
				" preempts=" + itoa(preempts) + "\r\n",
		))
		time.Sleep(50 * time.Millisecond)
	}
}

func draw(disp *oled.Device, l0, l1, l2, l3 string) {
	disp.Clear()
	disp.ShowLine(0, l0)
	disp.ShowLine(1, l1)
	if l2 != "" {
		disp.ShowLine(2, l2)
	}
	if l3 != "" {
		disp.ShowLine(3, l3)
	}
}

func flushWait(disp *oled.Device) bool {
	ok := disp.FlushAsync()
	disp.WaitIdle()
	return ok
}

func itoa(v int) string { return textfmt.Itoa(v) }

func yn(v bool) string {
	if v {
		return "true"
	}
	return "false"
}
