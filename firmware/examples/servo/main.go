//go:build tinygo

// Command servo 是 PCA9685 50 Hz 四路舵机（ch0 转向 / ch1 声呐 / ch2 Yaw / ch3 Pitch=75° 中位）带板冒烟示例。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/pkg/textfmt"
	"tinygo.org/x/drivers/pca9685"
)

func main() {
	pins := board.PCB
	board.DisableJTAG()

	pins.UART.Configure(machine.UARTConfig{BaudRate: 115200})
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	pca := pca9685.New(machine.I2C1, 0x40)
	pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	ctrl := servo.New(&pca)

	// 先将全部四路置为安全中位（AkeMan 云台 Pitch 中位统一 75° = 1333 µs）。
	ctrl.SetPulse(pins.SteerServoChan, servo.MID_PULSE_US)
	ctrl.SetAngle(pins.SonarServoChan, 90)
	ctrl.SetAngle(pins.GimbalYawChan, 90)
	ctrl.SetPulse(pins.GimbalPitchChan, servo.AngleToPulseUs(75))
	_, _ = pins.UART.Write([]byte("[smoke/servo] centered (steer=90 sonar=90 yaw=90 pitch=75)\r\n"))
	time.Sleep(time.Second)

	angles := [3]int16{60, 90, 120}
	var buf [64]byte
	for idx := uint32(0); ; idx++ {
		deg := angles[idx%3]
		us := servo.AngleToPulseUs(deg)
		ctrl.SetPulse(pins.SonarServoChan, us)
		ctrl.SetPulse(pins.GimbalYawChan, us)

		line := append(buf[:0], "[smoke/servo] deg="...)
		line = textfmt.AppendInt32(line, int32(deg))
		line = append(line, " us="...)
		line = textfmt.AppendUint32(line, uint32(us))
		line = append(line, '\r', '\n')
		_, _ = pins.UART.Write(line)
		pins.LED.Set(!pins.LED.Get())
		time.Sleep(800 * time.Millisecond)
	}
}
