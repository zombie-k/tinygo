package main

import (
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/tracking"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"strconv"
	"time"
)

const (
	UIInterval      = 100 * time.Millisecond
	PS2Interval     = 50 * time.Millisecond
	TrackerInterval = 10 * time.Millisecond
	MPUInterval     = 100 * time.Millisecond
)

func init() {
	tool.DisableJTAG()
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	time.Sleep(time.Second)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n[STM32] AkeMan rewrite booting...\r\n"))

	if dwt.Enable() {
		uart.Write([]byte("[STM32] [Module] DWT Enabled.\r\n"))
	}

	go uartReceiverTask()
	uart.Write([]byte("[STM32] [Module] UART Job Loaded.\r\n"))

	bootPeripherals()

	ultrasonic.Register(pins.Trig, pins.Echo)
	ultrasonic.Trigger()
	uart.Write([]byte("[STM32] [Module] Ultrasonic Loaded.\r\n"))

	tracker := tracking.NewTracker(pins.Tracking1, pins.Tracking2, pins.Tracking3, pins.Tracking4, pins.Tracking5)
	trackerPID := pid.New(300, 0, 800)
	trackerPID.SetMaxIntegral(100000)

	ps2 := remote.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	uart.Write([]byte("PS2: CLK->PA5 SEL->PA4 CMD->PA3 DAT->PA2\r\n"))
	initJoyStack(ps2)

	rt := newRuntime()
	stopDrive(rt)
	setUltrasonicStick(rt, 0)

	uiTick := time.NewTicker(UIInterval)
	defer uiTick.Stop()
	avoidTick := time.NewTicker(AvoidLoopInterval)
	defer avoidTick.Stop()
	ps2Tick := time.NewTicker(PS2Interval)
	defer ps2Tick.Stop()
	trkTick := time.NewTicker(TrackerInterval)
	defer trkTick.Stop()
	mpuTick := time.NewTicker(MPUInterval)
	defer mpuTick.Stop()

	const preTrig = (35 + 12) * time.Millisecond
	lastTrigger := time.Now()
	mpuCnt := 0

	for {
		nextTrig := lastTrigger.Add(AvoidLoopInterval)
		if !rt.USTriggered && time.Until(nextTrig) <= preTrig {
			ultrasonic.Trigger()
			rt.USTriggered = true
		}

		select {
		case <-uiTick.C:
			refreshUI(rt, tracker)
			drainUARTCommands()

		case tAvoid := <-avoidTick.C:
			lastTrigger = tAvoid
			rt.USTriggered = false
			rt.Dist = ultrasonic.GetDistance()
			rt.Mask = hub.SensorMask()
			handleAuto(rt, tAvoid)
			drainUARTCommands()

		case <-ps2Tick.C:
			handlePS2(rt, ps2)
			rt.Mask = hub.SensorMask()
			handleManual(rt, ps2)
			drainUARTCommands()

		case <-trkTick.C:
			handleTracker(rt, tracker, trackerPID)

		case <-mpuTick.C:
			if mpu != nil {
				i2cbus.RunControl(func() {
					yaw, ax, ay, az, gx, gy, gz := mpu.Update()
					rt.YawDeg = yaw
					if mpuCnt%20 == 0 {
						println("Yaw:" + strconv.Itoa(int(yaw)) +
							" Acc[mg] X:" + strconv.Itoa(int(ax)) +
							" Y:" + strconv.Itoa(int(ay)) +
							" Z:" + strconv.Itoa(int(az)) +
							" G:" + strconv.Itoa(int(gx)) +
							"," + strconv.Itoa(int(gy)) +
							"," + strconv.Itoa(int(gz)))
					}
					mpuCnt++
				})
			}
		}
	}
}
