// MPU6050 板级测试：OLED 水平仪（俯仰/横滚/偏航）+ LED 报轴。
//
//	I2C1 PB6/PB7，MPU 0x68，OLED 0x3C
//	LED：校准后闪 1/2/3 = 重力轴 X/Y/Z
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
	oled.Clear()
	oled.ShowLine(0, "MPU6050 horizon")
	oled.ShowLine(1, "configure...")
	oled.Flush()

	mpu := mpu6050.New(i2c)
	if err := mpu.Configure(); err != nil {
		oled.Clear()
		oled.ShowLine(0, "MPU FAIL")
		oled.ShowLine(1, "check 0x68")
		oled.Flush()
		uart.Write([]byte("mpu: configure failed\r\n"))
		for {
			ledOn(led)
			time.Sleep(100 * time.Millisecond)
			ledOff(led)
			time.Sleep(100 * time.Millisecond)
		}
	}

	oled.Clear()
	oled.ShowLine(0, "hold still")
	oled.ShowLine(1, "auto axis+")
	oled.ShowLine(2, "calibrate")
	oled.Flush()
	uart.Write([]byte("mpu: hold still, auto yaw axis + calibrate...\r\n"))
	time.Sleep(1 * time.Second)

	axis, rax, ray, raz := mpu.AutoSetYawAxis()
	if err := mpu.Calibrate(); err != nil {
		uart.Write([]byte("mpu: calibrate warn\r\n"))
	}
	axisName := "Z"
	flashes := 3
	switch axis {
	case mpu6050.YawAxisX:
		axisName = "X"
		flashes = 1
	case mpu6050.YawAxisY:
		axisName = "Y"
		flashes = 2
	}
	ox, oy, oz := mpu.GetGyroOffset()
	uart.Write([]byte("mpu: yawAxis=" + axisName +
		" a_ug=" + itoa(int(rax)) + "," + itoa(int(ray)) + "," + itoa(int(raz)) +
		" bias X=" + itoa(int(ox)) + " Y=" + itoa(int(oy)) + " Z=" + itoa(int(oz)) + "\r\n"))

	blinkN(led, flashes, 180*time.Millisecond)

	n := 0
	for {
		yawDeg, ax, ay, az, gx, gy, gz := mpu.Update()
		n++
		pitch, roll := tiltFromAccel(axis, ax, ay, az)
		drawAttitude(oled, pitch, roll, yawDeg, axisName)
		_ = oled.FlushAsync()
		oled.WaitIdle()

		// LED：水平转向时闪（偏航角速度），纯俯仰几乎不闪
		omega := gyroOnAxis(axis, gx, gy, gz)
		if abs32(omega) >= 8 {
			if n%2 == 0 {
				ledOn(led)
			} else {
				ledOff(led)
			}
		} else {
			ledOff(led)
		}

		if n%20 == 0 {
			uart.Write([]byte(
				"Y=" + itoa(int(yawDeg)) +
					" P=" + itoa(int(pitch/100)) +
					" R=" + itoa(int(roll/100)) +
					" a=" + itoa(int(ax)) + "," + itoa(int(ay)) + "," + itoa(int(az)) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}

// tiltFromAccel：相对「重力轴」估俯仰/横滚（0.01°）。
// 车平放时 bubble 应在圆心；抬头/侧倾气泡偏移。
func tiltFromAccel(axis uint8, ax, ay, az int32) (pitchCenti, rollCenti int32) {
	// Update 返回 mg；TiltFromAccel 只看比值，单位无所谓
	switch axis {
	case mpu6050.YawAxisX: // 重力≈X，YZ 为水平面
		pitchCenti = mpu6050.TiltFromAccel(az, ax)
		rollCenti = mpu6050.TiltFromAccel(ay, ax)
	case mpu6050.YawAxisY:
		pitchCenti = mpu6050.TiltFromAccel(az, ay)
		rollCenti = mpu6050.TiltFromAccel(ax, ay)
	default: // Z：平放
		pitchCenti = mpu6050.TiltFromAccel(ax, az)
		rollCenti = mpu6050.TiltFromAccel(ay, az)
	}
	return
}

func ledOn(led machine.Pin)  { led.Low() }
func ledOff(led machine.Pin) { led.High() }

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
