// OLED DMA + 双缓冲演示（STM32F103 / bluepill）。
//
//	tinygo flash -target=bluepill ./examples/oleddma
//
// UART1 115200 打印每帧 FlushAsync 耗时（应远小于整帧阻塞 I2C）。
package main

import (
	"github.com/zombie-k/tinygo/pkg/oleddma"
	"machine"
	"strconv"
	"time"
)

func main() {
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})

	i2c := machine.I2C1
	_ = i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	oled := oleddma.New(i2c, 0x3C)
	oled.Init()

	uart.Write([]byte("oleddma: init ok\r\n"))

	// 先阻塞刷一帧确认接线
	oled.Clear()
	oled.ShowLine(0, "oleddma blocking")
	oled.ShowLine(1, "I2C1 PB6/PB7")
	oled.Flush()
	time.Sleep(2 * time.Second)

	n := 0
	skipped := 0
	for {
		start := time.Now()
		oled.Clear()
		oled.ShowLine(0, "DMA+dblbuf")
		oled.ShowLine(1, "frame="+itoa(n))
		oled.ShowLine(2, "skip="+itoa(skipped))
		if !oled.FlushAsync() {
			skipped++
		}
		us := time.Since(start).Microseconds()
		uart.Write([]byte("kick=" + strconv.FormatInt(us, 10) + "us busy=" + strconv.FormatBool(oled.Busy()) + "\r\n"))

		// 模拟主循环其它工作；DMA 在后台送完 1025 字节
		time.Sleep(30 * time.Millisecond)
		oled.WaitIdle()
		n++
	}
}

func itoa(v int) string {
	if v < 0 {
		return "-" + itoa(-v)
	}
	if v == 0 {
		return "0"
	}
	var b [12]byte
	i := len(b)
	for v > 0 {
		i--
		b[i] = byte('0' + v%10)
		v /= 10
	}
	return string(b[i:])
}
