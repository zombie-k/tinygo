// 板级调用测试：firmware/driver/oled（DMA + 双缓冲）+ i2cbus 控制优先。
// 对齐主仓 examples/oled 的三阶段流程（轻量冒烟，非全面回归）。
//
// 接线：I2C1 PB6/PB7，SSD1306 0x3C，UART1@115200，LED=PC13
//
//	./scripts/flash.sh ./firmware/examples/oled_demo
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exoled"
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

	_, disp := exoled.InitI2C(pins.I2CSCL, pins.I2CSDA)
	uart.Write([]byte("oled: I2C1+DMA+dblbuf; control>display\r\n"))

	// ---- 阶段 1：纯显示，等 DMA 完成，屏上数字应跳动 ----
	for n := 0; n < 20; n++ {
		exoled.Show(disp, "phase1 count", "n="+textfmt.Itoa(n), "dblbuf+DMA", "")
		ok := exoled.FlushWait(disp)
		led.Set(!led.Get())
		uart.Write([]byte("p1 n=" + textfmt.Itoa(n) + " flush=" + yn(ok) + "\r\n"))
		time.Sleep(80 * time.Millisecond)
	}

	// ---- 阶段 2：持续刷新（仍不抢占），确认离开 phase1 ----
	for n := 0; n < 40; n++ {
		exoled.Show(disp, "phase2 live", "n="+textfmt.Itoa(n), "no preempt", "OK")
		ok := exoled.FlushWait(disp)
		led.Set(!led.Get())
		uart.Write([]byte("p2 n=" + textfmt.Itoa(n) + " flush=" + yn(ok) + "\r\n"))
		time.Sleep(80 * time.Millisecond)
	}

	// ---- 阶段 3：多数帧完整刷完；每 8 帧才 RunControl 抢一次 ----
	// 旧 bug：每帧 FlushAsync 后立刻 Abort → 屏永远停在 phase1 最后一帧。
	preempts := 0
	for n := 0; ; n++ {
		exoled.Show(disp, "phase3 preempt", "n="+textfmt.Itoa(n), "preempts="+textfmt.Itoa(preempts), "ctrl>oled")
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
			exoled.Banner(disp, "phase3 preempt", "n="+textfmt.Itoa(n), "preempts="+textfmt.Itoa(preempts), "recovered")
		} else {
			disp.WaitIdle()
		}

		led.Set(!led.Get())
		uart.Write([]byte(
			"p3 n=" + textfmt.Itoa(n) +
				" flush=" + yn(flushed) +
				" preempts=" + textfmt.Itoa(preempts) + "\r\n",
		))
		time.Sleep(50 * time.Millisecond)
	}
}

func yn(v bool) string {
	if v {
		return "true"
	}
	return "false"
}
