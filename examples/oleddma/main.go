// 板级调用测试：pkg/oleddma（DMA + 双缓冲）+ pkg/i2cbus 控制优先。
//
// 接线：I2C1 PB6/PB7，SSD1306 0x3C，UART1@115200，LED=PC13
//
//	./examples/oleddma/flash.sh
package main

import (
	"machine"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"github.com/zombie-k/tinygo/pkg/oleddma"
)

func main() {
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	oled := oleddma.New(i2c, 0x3C)
	oled.Init()
	uart.Write([]byte("oleddma: I2C1+DMA+dblbuf; control>display\r\n"))

	// ---- 阶段 1：纯显示，等 DMA 完成，屏上数字应跳动 ----
	for n := 0; n < 20; n++ {
		draw(oled, "phase1 count", "n="+itoa(n), "dblbuf+DMA", "")
		ok := flushWait(oled)
		led.Set(!led.Get())
		uart.Write([]byte("p1 n=" + itoa(n) + " flush=" + strconv.FormatBool(ok) + "\r\n"))
		time.Sleep(80 * time.Millisecond)
	}

	// ---- 阶段 2：持续刷新（仍不抢占），确认离开 phase1 ----
	for n := 0; n < 40; n++ {
		draw(oled, "phase2 live", "n="+itoa(n), "no preempt", "OK")
		ok := flushWait(oled)
		led.Set(!led.Get())
		uart.Write([]byte("p2 n=" + itoa(n) + " flush=" + strconv.FormatBool(ok) + "\r\n"))
		time.Sleep(80 * time.Millisecond)
	}

	// ---- 阶段 3：多数帧完整刷完；每 8 帧才 RunControl 抢一次 ----
	// 旧 bug：每帧 FlushAsync 后立刻 Abort → 屏永远停在 phase1 最后一帧。
	preempts := 0
	for n := 0; ; n++ {
		draw(oled, "phase3 preempt", "n="+itoa(n), "preempts="+itoa(preempts), "ctrl>oled")
		flushed := oled.FlushAsync()

		if n%8 == 0 {
			wasBusy := oled.Busy()
			i2cbus.RunControl(func() {
				time.Sleep(100 * time.Microsecond)
			})
			if wasBusy {
				preempts++
			}
			// 抢占后阻塞刷一帧干净画面，避免屏卡在残帧/旧帧
			oled.Clear()
			draw(oled, "phase3 preempt", "n="+itoa(n), "preempts="+itoa(preempts), "recovered")
			oled.Flush()
		} else {
			oled.WaitIdle()
		}

		led.Set(!led.Get())
		uart.Write([]byte(
			"p3 n=" + itoa(n) +
				" flush=" + strconv.FormatBool(flushed) +
				" preempts=" + itoa(preempts) + "\r\n",
		))
		time.Sleep(50 * time.Millisecond)
	}
}

func draw(oled *oleddma.Device, l0, l1, l2, l3 string) {
	oled.Clear()
	oled.ShowLine(0, l0)
	oled.ShowLine(1, l1)
	if l2 != "" {
		oled.ShowLine(2, l2)
	}
	if l3 != "" {
		oled.ShowLine(3, l3)
	}
}

func flushWait(oled *oleddma.Device) bool {
	ok := oled.FlushAsync()
	oled.WaitIdle()
	return ok
}

func itoa(v int) string {
	if v == 0 {
		return "0"
	}
	neg := v < 0
	if neg {
		v = -v
	}
	var b [12]byte
	i := len(b)
	for v > 0 {
		i--
		b[i] = byte('0' + v%10)
		v /= 10
	}
	if neg {
		i--
		b[i] = '-'
	}
	return string(b[i:])
}
