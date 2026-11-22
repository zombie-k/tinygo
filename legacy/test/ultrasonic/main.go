package main

import (
	"github.com/zombie-k/tinygo/legacy/pkg/display"
	"github.com/zombie-k/tinygo/legacy/pkg/dwt"
	"github.com/zombie-k/tinygo/legacy/sensor/ultrasonic"
	"machine"
	"strconv"
	"time"
)

// 超声波
var (
	uart = machine.UART1
	led  = machine.LED

	trig = machine.PB10
	echo = machine.PB11

	oled *display.OLED
)

func main() {
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	trig.Configure(machine.PinConfig{Mode: machine.PinOutput})
	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})

	time.Sleep(time.Second * 1)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}

	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	oled = display.NewOLED(machine.I2C1, 0x3C)
	oled.ShowLine(0, "DEBUG ULTRASONIC")
	oled.Display()

	//dev := hcsr04.New(trig, echo)
	//dev.ReadPulse()
	//dev.Configure()
	dwt.Enable()
	ultrasonic.Register(trig, echo)

	ticker := time.NewTicker(100 * time.Millisecond)

	//oled.ShowLine(2, "counter:"+strconv.Itoa(int(ultrasonic.Counter)))
	oled.ShowLine(4, "dwt:"+strconv.FormatBool(dwt.IsEnabled()))
	oled.Display()
	loop := 0
	for {
		<-ticker.C
		ultrasonic.Trigger()
		dist := ultrasonic.GetDistance()
		oled.ClearLine(1)
		oled.ClearLine(2)
		oled.ClearLine(3)
		oled.ClearLine(5)
		//dist := dev.ReadPulse()
		//dev.Configure()
		oled.ShowLine(5, strconv.Itoa(int(dwt.Get())))
		//oled.ShowLine(2, "counter:"+strconv.Itoa(int(ultrasonic.Counter)))
		oled.ShowLine(1, "dist: "+strconv.Itoa(int(dist)))
		oled.ShowLine(3, "loop:"+strconv.Itoa(loop))
		loop++
		oled.Display()

	}

}
