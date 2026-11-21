// MPU6050 板级测试：校准 + 偏航积分；OLED + 板载 LED 可视化。
//
//	I2C1 PB6/PB7，MPU 0x68，OLED 0x3C
//	LED（Blue Pill PC13，低电平亮）：
//	  - 校准后：闪 N 次 = 自动选中轴（1=X, 2=Y, 3=Z）
//	  - 运行中：偏航每变约 5° 闪一下；静止慢闪心跳；
//	            左转常亮、右转快闪（看陀螺符号）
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
	ledOff(led)

	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 100_000,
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
			ledOn(led)
			time.Sleep(100 * time.Millisecond)
			ledOff(led)
			time.Sleep(100 * time.Millisecond)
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
	axisFlashes := 3
	switch axis {
	case mpu6050.YawAxisX:
		axisName = "X"
		axisFlashes = 1
	case mpu6050.YawAxisY:
		axisName = "Y"
		axisFlashes = 2
	}
	ox, oy, oz := mpu.GetGyroOffset()
	uart.Write([]byte("mpu: yawAxis=" + axisName +
		" a_ug=" + itoa(int(rax)) + "," + itoa(int(ray)) + "," + itoa(int(raz)) +
		" bias X=" + itoa(int(ox)) + " Y=" + itoa(int(oy)) + " Z=" + itoa(int(oz)) + "\r\n"))
	show(oled, "yawAxis="+axisName, "LED blink "+itoa(axisFlashes), "turn L/R", "watch LED")
	oled.Flush()

	// 开机用 LED 报轴：闪 1/2/3 次
	blinkN(led, axisFlashes, 180*time.Millisecond)
	time.Sleep(400 * time.Millisecond)

	lastYawCenti := mpu.GetYawCentiDeg()
	heartbeatAt := time.Now()
	n := 0
	for {
		yaw, ax, ay, az, gx, gy, gz := mpu.Update()
		n++
		omega := gyroOnAxis(axis, gx, gy, gz)
		centi := mpu.GetYawCentiDeg()

		// 偏航累计每过约 5° → 短闪（水平转向应不断闪；纯俯仰应几乎不闪）
		dy := centi - lastYawCenti
		if dy < 0 {
			dy = -dy
		}
		if dy >= 500 {
			flash(led, 40*time.Millisecond)
			lastYawCenti = centi
		} else if abs32(omega) >= 8 {
			// 正在转：左转常亮，右转快闪
			if omega > 0 {
				ledOn(led)
			} else if n%2 == 0 {
				ledOn(led)
			} else {
				ledOff(led)
			}
		} else if time.Since(heartbeatAt) >= time.Second {
			// 静止心跳
			flash(led, 30*time.Millisecond)
			heartbeatAt = time.Now()
		}

		show(oled,
			"Yaw "+itoa(int(yaw))+" "+axisName,
			"A "+itoa(int(ax))+" "+itoa(int(ay))+" "+itoa(int(az)),
			"G "+itoa(int(gx))+" "+itoa(int(gy))+" "+itoa(int(gz)),
			"w="+itoa(int(omega))+" c="+itoa(int(centi)),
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

// Blue Pill PC13：低电平点亮。
func ledOn(led machine.Pin)  { led.Low() }
func ledOff(led machine.Pin) { led.High() }

func flash(led machine.Pin, on time.Duration) {
	ledOn(led)
	time.Sleep(on)
	ledOff(led)
}

func blinkN(led machine.Pin, n int, half time.Duration) {
	for i := 0; i < n; i++ {
		ledOn(led)
		time.Sleep(half)
		ledOff(led)
		time.Sleep(half)
	}
}

func gyroOnAxis(axis uint8, gx, gy, gz int32) int32 {
	switch axis {
	case mpu6050.YawAxisX:
		return gx
	case mpu6050.YawAxisY:
		return gy
	default:
		return gz
	}
}

func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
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
