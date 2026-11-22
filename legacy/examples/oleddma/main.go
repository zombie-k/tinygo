// 演示：OLED DMA 为最低优先级；舵机/MPU 类控制可抢占刷屏。
//
//	tinygo flash -target=bluepill ./examples/oleddma
package main

import (
	"github.com/zombie-k/tinygo/legacy/pkg/i2cbus"
	"github.com/zombie-k/tinygo/legacy/pkg/oleddma"
	"machine"
	"strconv"
	"time"
)

func main() {
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	i2c := machine.I2C1
	_ = i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	oled := oleddma.New(i2c, 0x3C)
	oled.Init()
	uart.Write([]byte("priority: control > OLED\r\n"))

	n := 0
	preempts := 0
	for {
		// 先踢一帧 DMA（低优先级）
		oled.Clear()
		oled.ShowLine(0, "OLED low prio")
		oled.ShowLine(1, "n="+itoa(n))
		oled.ShowLine(2, "preempts="+itoa(preempts))
		flushed := oled.FlushAsync()

		wasBusy := oled.Busy()
		// 立即做高优先级控制（模拟舵机/MPU）——若 DMA 刚启动会被 Abort
		ctrlStart := time.Now()
		i2cbus.RunControl(func() {
			time.Sleep(100 * time.Microsecond) // 占位：真实代码写 PCA9685/MPU
		})
		ctrlUs := time.Since(ctrlStart).Microseconds()
		if wasBusy && ctrlUs < 2000 {
			preempts++ // DMA 被打断后控制很快完成（非傻等整帧）
		}

		led.Set(!led.Get())
		busyWork(300)

		uart.Write([]byte(
			"n=" + itoa(n) +
				" flush=" + strconv.FormatBool(flushed) +
				" ctrlUs=" + strconv.FormatInt(ctrlUs, 10) +
				" preempts=" + itoa(preempts) + "\r\n",
		))

		time.Sleep(25 * time.Millisecond)
		n++
	}
}

func busyWork(iters int) {
	x := 0
	for i := 0; i < iters; i++ {
		x += i
	}
	_ = x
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
