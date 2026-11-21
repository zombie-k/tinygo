// MPU6050 官方 DMP（MotionApps v2）板级测试：OLED 水平仪。
//
//	I2C1 PB6/PB7 @ 100kHz，MPU 0x68，OLED 0x3C
//	./examples/mpu-dmp/flash.sh
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/pkg/oleddma"
	"github.com/zombie-k/tinygo/sensor/mpudmp"
)

func main() {
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High() // off (active-low)

	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 100_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	oled := oleddma.New(i2c, 0x3C)
	oled.Init()
	oled.Clear()
	oled.ShowLine(0, "MPU DMP v2")
	oled.ShowLine(1, "loading FW...")
	oled.Flush()
	uart.Write([]byte("mpudmp: configure (load firmware)...\r\n"))

	dmp := mpudmp.New(i2c, mpudmp.DefaultAddress)
	if err := dmp.Configure(); err != nil {
		oled.Clear()
		oled.ShowLine(0, "DMP FAIL")
		oled.ShowLine(1, err.Error())
		oled.Flush()
		uart.Write([]byte("mpudmp: configure failed\r\n"))
		for {
			led.Low()
			time.Sleep(100 * time.Millisecond)
			led.High()
			time.Sleep(100 * time.Millisecond)
		}
	}

	oled.Clear()
	oled.ShowLine(0, "DMP OK")
	oled.ShowLine(1, "wait packets")
	oled.ShowLine(2, "then ResetYaw")
	oled.Flush()

	// 等几包让融合稳定，再把当前朝向记为零
	n := 0
	for n < 50 {
		if ok, _ := dmp.Update(); ok {
			n++
		}
		time.Sleep(10 * time.Millisecond)
	}
	dmp.ResetYaw()
	uart.Write([]byte("mpudmp: ready, yaw zeroed\r\n"))

	blink := 0
	for {
		ok, err := dmp.Update()
		if err != nil {
			uart.Write([]byte("mpudmp: update err\r\n"))
			time.Sleep(50 * time.Millisecond)
			continue
		}
		if !ok {
			time.Sleep(5 * time.Millisecond)
			continue
		}

		yaw := dmp.GetYawDegrees()
		pitch, roll := dmp.GetPitchRollCentiDeg()
		drawAttitude(oled, pitch, roll, yaw, "DMP")
		_ = oled.FlushAsync()
		oled.WaitIdle()

		blink++
		if blink%8 == 0 {
			if led.Get() {
				led.Low()
			} else {
				led.High()
			}
		}
		if blink%40 == 0 {
			uart.Write([]byte(
				"Y=" + itoa(int(yaw)) +
					" P=" + itoa(int(pitch/100)) +
					" R=" + itoa(int(roll/100)) +
					"\r\n",
			))
		}
	}
}

func itoa(v int) string {
	if v == 0 {
		return "0"
	}
	neg := v < 0
	if neg {
		v = -v
	}
	var b [16]byte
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
