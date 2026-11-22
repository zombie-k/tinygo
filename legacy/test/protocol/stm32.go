package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/legacy/pkg/device"
	"github.com/zombie-k/tinygo/legacy/pkg/ioctrl"
	"github.com/zombie-k/tinygo/protocol"
	"machine"
	"runtime"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

const (
	BaudRate          = 115200
	ReportInterval    = 100 * time.Millisecond
	Timeout           = 23324 // max sensing distance (4m)
	MaxRxBytesPerLoop = 64

	MinPulseNs = 500000
	MaxPulseNs = 2500000
	PeriodNs   = 20000000
	PeriodUs   = 20000
	MaxTop     = 4095
)

var (
	uart    = machine.UART1
	led     = machine.LED
	i2c     = machine.I2C1
	trigger = machine.PB12
	echo    = machine.PB13
	ir      = machine.PB14
	hub     *device.SensorHub
	dev     pca9685.Dev
)

var (
	ultrasonicRead = false
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: BaudRate})
	i2c.Configure(machine.I2CConfig{Frequency: 400 * 1000})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})
	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
}

func main() {
	time.Sleep(100 * time.Millisecond)
	uart.Write([]byte("STM32 Command & Telemetry Mode...\r\n"))

	dev = pca9685.New(i2c, 0x40)
	dev.Configure(pca9685.PWMConfig{Period: PeriodNs})

	hub = device.NewSensorHub()
	hub.RegisterDigital(ir, protocol.BitIrFrontLeft, 1)

	go ultrasonicTask()

	parser := ioctrl.NewParser()

	ticker := time.NewTicker(ReportInterval)
	defer ticker.Stop()

	var gcCounter = 0
	for {
		if uart.Buffered() > 0 {
			for i := 0; i < MaxRxBytesPerLoop; i++ {
				b, _ := uart.ReadByte()
				ok, pkt := parser.Feed(b)
				if ok {
					led.Low()
					cmdDispatch(pkt)
					led.High()
				}
			}
		}
		<-ticker.C
		hub.ScanDigital()
		pkt := ioctrl.NewTelemetryPacket(hub.Snapshot())
		uart.Write(pkt.Serialize())
		// --- 维护工作 ---
		gcCounter++
		if gcCounter >= 10 { // 每秒一次 GC (10 * 100ms)
			runtime.GC()
			gcCounter = 0
			// 心跳灯
			//led.Set(!led.Get())
		}
	}
}

func ultrasonicTask() {
	ticker := time.NewTicker(100 * time.Millisecond)
	defer ticker.Stop()

	for {
		<-ticker.C
		if !ultrasonicRead {
			continue
		}
		dist := ReadDistance()
		hub.UpdateMeasures(dist, -1, -1, -1)
	}
}

func telemetryTask() {
	ticker := time.NewTicker(ReportInterval)
	defer ticker.Stop()
	for {
		<-ticker.C
		pkt := ioctrl.NewTelemetryPacket(hub.Snapshot())
		uart.Write(pkt.Serialize())
	}
}

func cmdDispatch(pkt *ioctrl.Packet) {
	switch pkt.Type {
	case ioctrl.DevServo:
		handleServo(pkt.Cmd, pkt.Payload[:])
	case ioctrl.DevUltrasonic:
		handleUltrasonic(pkt.Cmd, pkt.Payload[:])
	}
}

func handleServo(cmd uint8, arg []byte) {
	channel := binary.BigEndian.Uint32(arg[0:4])
	val := binary.BigEndian.Uint16(arg[4:8])
	switch cmd {
	case ioctrl.ServoCmdSetPulse:
		setServoPulse(uint8(channel), int(val))
	case ioctrl.ServoCmdSetAngle:
		setServoAngle(uint8(channel), int(val))
	}
}

func handleUltrasonic(cmd uint8, arg []byte) {
	if cmd == ioctrl.SensorUltraCmdRead {
		nr := binary.BigEndian.Uint32(arg[:4])
		if nr == ioctrl.ArgSensorDirRead {
			ultrasonicRead = true
		} else if nr == ioctrl.ArgSensorDirRst {
			ultrasonicRead = false
		}
	}
}

func setServoPulse(channel uint8, pulseNs int) {
	if pulseNs > MaxPulseNs {
		pulseNs = MaxPulseNs
	}
	if pulseNs < MinPulseNs {
		pulseNs = MinPulseNs
	}
	val := uint32(pulseNs/1000) * 4096 / PeriodUs
	if val > MaxTop {
		val = MaxTop
	}
	dev.SetPhased(channel, 0, val)
}

func setServoAngle(channel uint8, angle int) {
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	target := int64(MinPulseNs) + int64(MaxPulseNs-MinPulseNs)*int64(angle)/180
	setServoPulse(channel, int(target))
}

func ReadPulse() int32 {
	t := time.Now()
	trigger.Low()
	time.Sleep(2 * time.Microsecond)
	trigger.High()
	time.Sleep(10 * time.Microsecond)
	trigger.Low()
	i := uint8(0)
	for {
		if echo.Get() {
			t = time.Now()
			break
		}
		i++
		if i > 10 {
			if time.Since(t).Microseconds() > Timeout {
				return 0
			}
			i = 0
		}
	}
	i = 0
	for {
		if !echo.Get() {
			return int32(time.Since(t).Microseconds())
		}
		i++
		if i > 10 {
			if time.Since(t).Microseconds() > Timeout {
				return 0
			}
			i = 0
		}
	}
	return 0
}

func ReadDistance() int32 {
	pulse := ReadPulse()
	return (pulse * 1715) / 10000
}
