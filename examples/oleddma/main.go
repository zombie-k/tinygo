// OLED DMA + 双缓冲 + I2C 总线仲裁演示。
//
// 模拟小车主循环：短 I2C（假「舵机/MPU」）与非 I2C 工作在 OLED DMA 期间重叠。
//
//	tinygo flash -target=bluepill ./examples/oleddma
package main

import (
	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"github.com/zombie-k/tinygo/pkg/oleddma"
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
	uart.Write([]byte("oleddma+i2cbus demo\r\n"))

	n := 0
	for {
		// --- 1) 短 I2C（对应舵机/MPU）：与 OLED 串行，可能短等 DMA 收尾 ---
		i2cStart := time.Now()
		i2cbus.Run(func() {
			// 这里写 PCA9685 / MPU；demo 用空临界区表示「已安全持锁」
			time.Sleep(200 * time.Microsecond)
		})
		i2cUs := time.Since(i2cStart).Microseconds()

		// --- 2) 非 I2C（电机/PS2/超声）：可与上一帧或本帧 DMA 重叠 ---
		led.Set(!led.Get())
		busyWork(500) // 模拟控制计算

		// --- 3) 踢 OLED DMA，CPU 立刻返回 ---
		oled.Clear()
		oled.ShowLine(0, "DMA+i2cbus")
		oled.ShowLine(1, "n="+itoa(n))
		oled.ShowLine(2, "i2cWait~"+strconv.FormatInt(i2cUs, 10)+"us")
		kickStart := time.Now()
		ok := oled.FlushAsync()
		kickUs := time.Since(kickStart).Microseconds()

		uart.Write([]byte(
			"n=" + itoa(n) +
				" kick=" + strconv.FormatInt(kickUs, 10) + "us" +
				" i2cCrit=" + strconv.FormatInt(i2cUs, 10) + "us" +
				" flushOK=" + strconv.FormatBool(ok) +
				" dmaBusy=" + strconv.FormatBool(oled.Busy()) + "\r\n",
		))

		// 主循环其余时间：DMA 仍可能在后台送屏
		time.Sleep(20 * time.Millisecond)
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
