package main

import (
	"github.com/zombie-k/tinygo/legacy/pkg/display"
	"github.com/zombie-k/tinygo/legacy/pkg/dwt"
	"github.com/zombie-k/tinygo/legacy/pkg/pid"
	"github.com/zombie-k/tinygo/legacy/pkg/tool"
	"github.com/zombie-k/tinygo/legacy/sensor/tracking"
	"machine"
	"strconv"
	"time"
)

var (
	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC14

	uart = machine.UART1
	led  = machine.LED

	oled *display.OLED
)

func init() {
	tool.DisableJTAG()

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

}

func main() {
	time.Sleep(time.Second * 1)

	dwt.Enable()

	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	oled = display.NewOLED(machine.I2C1, 0x3C)
	oled.ShowLine(0, "System Init...")
	oled.Display()

	tracker := tracking.NewTracker(tracking1, tracking2, tracking3, tracking4, tracking5)
	trackerPID := pid.New(200, 0, 0)
	trackerPID.SetMaxIntegral(100000)

	tricker := time.NewTicker(100 * time.Millisecond)

	for {
		oled.Clear()
		<-tricker.C
		tracker.GetErrors()
		oled.ShowLine(2, strconv.FormatBool(tracking1.Get()))
		oled.ShowLine(3, strconv.FormatBool(tracking2.Get()))
		oled.ShowLine(4, strconv.FormatBool(tracking3.Get()))
		oled.ShowLine(5, strconv.FormatBool(tracking4.Get()))
		oled.ShowLine(6, strconv.FormatBool(tracking5.Get()))
		oled.Display()
	}
}
