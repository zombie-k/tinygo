// 板级调用测试：pkg/oleddma（DMA + 双缓冲）+ pkg/i2cbus 控制优先。
//
// 接线（AkeMan / BluePill）：
//
//	I2C1 SCL=PB6 SDA=PB7，SSD1306 地址 0x3C，UART1@115200，LED=PC13
//
// 构建 / 烧录：
//
//	# 若本机有 OpenCV CGO 污染，先清掉再编：
//	env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH \
//	  tinygo build -target=bluepill -o /tmp/oleddma.elf ./examples/oleddma
//	tinygo flash -target=bluepill ./examples/oleddma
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

	oled := oleddma.New(i2c, 0x3C) // 注册 i2cbus.SetDisplayPreempt(AbortDMA)
	oled.Init()                    // 阻塞 Flush 首帧黑屏，确认 I2C

	uart.Write([]byte("oleddma: I2C1+DMA+dblbuf; control>display\r\n"))

	// ---- 阶段 1：纯显示（无抢占），验证 FlushAsync / 文字 / 计数 ----
	for n := 0; n < 40; n++ {
		oled.Clear()
		oled.ShowLine(0, "oleddma demo")
		oled.ShowLine(1, "phase1 count")
		oled.ShowLine(2, "n="+itoa(n))
		oled.ShowLine(3, "dblbuf+DMA")
		ok := oled.FlushAsync()
		// 双缓冲：Flush 启动后 CPU 可立刻画下一帧；Busy 时跳过等待
		for oled.Busy() {
			busyWork(50)
		}
		led.Set(!led.Get())
		uart.Write([]byte("p1 n=" + itoa(n) + " flush=" + strconv.FormatBool(ok) + "\r\n"))
		time.Sleep(50 * time.Millisecond)
	}

	// ---- 阶段 2：控制优先 —— FlushAsync 后立刻 RunControl 抢占 DMA ----
	preempts := 0
	for n := 0; ; n++ {
		oled.Clear()
		oled.ShowLine(0, "OLED low prio")
		oled.ShowLine(1, "n="+itoa(n))
		oled.ShowLine(2, "preempts="+itoa(preempts))
		oled.ShowLine(3, "i2cbus ctrl")
		flushed := oled.FlushAsync()

		wasBusy := oled.Busy()
		ctrlStart := time.Now()
		i2cbus.RunControl(func() {
			// 占位：真实车里这里写 PCA9685 / MPU6050
			time.Sleep(100 * time.Microsecond)
		})
		ctrlUs := time.Since(ctrlStart).Microseconds()
		if wasBusy && ctrlUs < 2000 {
			preempts++
		}

		led.Set(!led.Get())
		busyWork(300)
		uart.Write([]byte(
			"p2 n=" + itoa(n) +
				" flush=" + strconv.FormatBool(flushed) +
				" ctrlUs=" + strconv.FormatInt(ctrlUs, 10) +
				" preempts=" + itoa(preempts) + "\r\n",
		))
		time.Sleep(25 * time.Millisecond)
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
