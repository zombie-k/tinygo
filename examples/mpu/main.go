// MPU6050 板级测试：校准 + 偏航积分；调试信息走 oleddma。
//
//	I2C1 PB6/PB7，MPU 0x68，OLED 0x3C
//	./examples/mpu/flash.sh
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/pkg/oleddma"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
)

func main() {
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 100_000, // 与 AkeMan 一致，挂 MPU 时偏低更稳
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	oled := oleddma.New(i2c, 0x3C)
	oled.Init()
	show(oled, "MPU6050", "configure...", "", "")
	oled.Flush()

	mpu := mpu6050.New(i2c)
	if err := mpu.Configure(); err != nil {
		show(oled, "MPU FAIL", "not found", "check 0x68", "")
		oled.Flush()
		uart.Write([]byte("mpu: configure failed\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	show(oled, "MPU OK", "hold still", "auto axis", "")
	oled.Flush()
	uart.Write([]byte("mpu: hold still, auto yaw axis + calibrate...\r\n"))
	time.Sleep(1 * time.Second)
	axis, rax, ray, raz := mpu.AutoSetYawAxis()
	if err := mpu.Calibrate(); err != nil {
		uart.Write([]byte("mpu: calibrate warn\r\n"))
	}
	axisName := "Z"
	switch axis {
	case mpu6050.YawAxisX:
		axisName = "X"
	case mpu6050.YawAxisY:
		axisName = "Y"
	}
	ox, oy, oz := mpu.GetGyroOffset()
	uart.Write([]byte("mpu: yawAxis=" + axisName +
		" a_ug=" + itoa(int(rax)) + "," + itoa(int(ray)) + "," + itoa(int(raz)) +
		" bias X=" + itoa(int(ox)) + " Y=" + itoa(int(oy)) + " Z=" + itoa(int(oz)) + "\r\n"))
	show(oled, "yawAxis="+axisName, "calibrated", "turn L/R", "pitch=ignore")
	oled.Flush()
	time.Sleep(800 * time.Millisecond)

	n := 0
	for {
		yaw, ax, ay, az, gx, gy, gz := mpu.Update()
		n++
		led.Set(!led.Get())

		show(oled,
			"Yaw "+itoa(int(yaw))+" "+axisName,
			"A "+itoa(int(ax))+" "+itoa(int(ay))+" "+itoa(int(az)),
			"G "+itoa(int(gx))+" "+itoa(int(gy))+" "+itoa(int(gz)),
			"n="+itoa(n)+" centi="+itoa(int(mpu.GetYawCentiDeg())),
		)
		_ = oled.FlushAsync()
		oled.WaitIdle()

		if n%20 == 0 {
			uart.Write([]byte(
				"yaw=" + itoa(int(yaw)) +
					" a=" + itoa(int(ax)) + "," + itoa(int(ay)) + "," + itoa(int(az)) +
					" g=" + itoa(int(gx)) + "," + itoa(int(gy)) + "," + itoa(int(gz)) +
					"\r\n",
			))
		}
		time.Sleep(50 * time.Millisecond)
	}
}

func show(o *oleddma.Device, a, b, c, d string) {
	o.Clear()
	o.ShowLine(0, a)
	o.ShowLine(1, b)
	o.ShowLine(2, c)
	o.ShowLine(3, d)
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
