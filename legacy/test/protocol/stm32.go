package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/protocol"
	"machine"
	"runtime"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

const (
	BAUD_RATE             = 115200
	REPORT_INTERVAL       = 100 * time.Millisecond
	TIMEOUT               = 23324 // max sensing distance (4m)
	MAX_RX_BYTES_PER_LOOP = 64

	MIN_PULSE_NS = 500000
	MAX_PULSE_NS = 2500000
	PERIOD_NS    = 20000000
	PERIOD_US    = 20000
	MAX_TOP      = 4095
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
	uart.Configure(machine.UARTConfig{BaudRate: BAUD_RATE})
	i2c.Configure(machine.I2CConfig{Frequency: 400 * 1000})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})
	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
}

func main() {
	time.Sleep(100 * time.Millisecond)
	uart.Write([]byte("STM32 Command & Telemetry Mode...\r\n"))

	dev = pca9685.New(i2c, 0x40)
	dev.Configure(pca9685.PWMConfig{Period: PERIOD_NS})

	hub = device.NewSensorHub()
	hub.RegisterDigital(ir, protocol.BIT_IR_FRONT_LEFT, 1)

	go ultrasonicTask()

	parser := ioctrl.NewParser()

	ticker := time.NewTicker(REPORT_INTERVAL)
	defer ticker.Stop()

	var gcCounter = 0
	for {
		if uart.Buffered() > 0 {
			for i := 0; i < MAX_RX_BYTES_PER_LOOP; i++ {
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
	ticker := time.NewTicker(REPORT_INTERVAL)
	defer ticker.Stop()
	for {
		<-ticker.C
		pkt := ioctrl.NewTelemetryPacket(hub.Snapshot())
		uart.Write(pkt.Serialize())
	}
}

func cmdDispatch(pkt *ioctrl.Packet) {
	switch pkt.Type {
	case ioctrl.DEV_SERVO:
		handleServo(pkt.Cmd, pkt.Payload[:])
	case ioctrl.DEV_ULTRASONIC:
		handleUltrasonic(pkt.Cmd, pkt.Payload[:])
	}
}

func handleServo(cmd uint8, arg []byte) {
	channel := binary.BigEndian.Uint32(arg[0:4])
	val := binary.BigEndian.Uint16(arg[4:8])
	switch cmd {
	case ioctrl.SERVO_CMD_SET_PULSE:
		setServoPulse(uint8(channel), int(val))
	case ioctrl.SERVO_CMD_SET_ANGLE:
		setServoAngle(uint8(channel), int(val))
	}
}

func handleUltrasonic(cmd uint8, arg []byte) {
	if cmd == ioctrl.SENSOR_ULTRA_CMD_READ {
		nr := binary.BigEndian.Uint32(arg[:4])
		if nr == ioctrl.ARG_SENSOR_DIR_READ {
			ultrasonicRead = true
		} else if nr == ioctrl.ARG_SENSOR_DIR_RST {
			ultrasonicRead = false
		}
	}
}

func setServoPulse(channel uint8, pulseNs int) {
	if pulseNs > MAX_PULSE_NS {
		pulseNs = MAX_PULSE_NS
	}
	if pulseNs < MIN_PULSE_NS {
		pulseNs = MIN_PULSE_NS
	}
	val := uint32(pulseNs/1000) * 4096 / PERIOD_US
	if val > MAX_TOP {
		val = MAX_TOP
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
	target := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(angle)/180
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
			if time.Since(t).Microseconds() > TIMEOUT {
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
			if time.Since(t).Microseconds() > TIMEOUT {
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
