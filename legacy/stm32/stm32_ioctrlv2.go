package main

/* ***********************
   ------终极引脚规划------
   UART1:  PA9/PA10    	(串口通信)
   TIM2:   PA0-PA5		(电机驱动)

   I2C1:PB6/PB7			(LCD1602, PCA9685舵机)
   I2C2:PB10/PB11       --预留

   --- 传感器 ---
   Trig:   		PB12
   Echo:   		PB13
   IR1:    		PB14
   IR2:    		PB15
   EncoderA:  	PB8
   EncoderB:  	PB9

*********************** */
/* ***********************
STM32引脚		树莓派 (RPi) 				引脚说明
PA9 (TX)		物理引脚 10 (GPIO 15 RXD)	STM32 发 -> 树莓派 收
PA10 (RX)		物理引脚 8 (GPIO 14 TXD)		STM32 收 <- 树莓派 发
GND				物理引脚 6 (GND)				必须共地，否则无法通信
*********************** */

/*
const (
	BAUD_RATE          = 115200
	REPORT_INTERVAL    = 100 * time.Millisecond
	MOTOR_INTERVAL     = 20 * time.Millisecond
	TIMEOUT           = 23324 // max sensing distance (4m)
	MAX_RX_BYTES_PER_LOOP = 64

	MIN_PULSE_NS = 500000
	MAX_PULSE_NS = 2500000
	PERIOD_NS   = 20000000
	PERIOD_US   = 20000
	MAX_TOP     = 4095
)

var (
	uart = machine.UART1
	led  = machine.LED
	// -------------------------TB6612/L298N电机模块 PCA9685模块 IIC通信 引脚
	i2c = machine.I2C1

	// 传感器引脚
	trigger = machine.PB12
	echo    = machine.PB13
	ir1     = machine.PB14
	ir2     = machine.PB15

	// L298N 电机引脚定义 (TIM2 PWM)
	motorEnA = machine.PA0
	motorEnB = machine.PA1
	motorIn1 = machine.PA2
	motorIn2 = machine.PA3
	motorIn3 = machine.PA4
	motorIn4 = machine.PA5
	// 码表光耦测速传感器
	EncoderA = machine.PB8
	EncoderB = machine.PB9

	hub       *device.SensorHub
	dev       pca9685.Dev
	motorCtrl *motor.Controller
)

var (
	ultrasonicRead = true
	lcd            *display.LCDDisplay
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
	uart.Write([]byte("STM32 DWT System Booting...\r\n"))

	// 1. [核心] 全局开启 DWT
	if dwt.Enable() {
		uart.Write([]byte("[STM32] [DWT] Enabled (Precision Timing Available).\r\n"))
	}

	dev = pca9685.New(i2c, 0x40)
	dev.Configure(pca9685.PWMConfig{Period: PERIOD_NS})
	uart.Write([]byte("[STM32] [PCA9685] Register Successful.r\n"))

	motorCtrl = motor.NewMotorController(
		motor.NewL298N(machine.TIM2, motorEnA, motorEnB, motorIn1, motorIn2, motorIn3, motorIn4),
		encoder.NewOpticalEncoder(EncoderA), encoder.NewOpticalEncoder(EncoderB))
	uart.Write([]byte("[STM32] [Motor](OPTICAL OpticalEncoder) Load Successful.r\n"))

	hub = device.NewSensorHub()
	hub.RegisterDigital(ir1, protocol.BIT_IR_FRONT_LEFT, 1)
	hub.RegisterDigital(ir2, protocol.BIT_IR_FRONT_RIGHT, 1)
	hub.EnableDigitalInterrupts()
	uart.Write([]byte("[STM32] [IR] Mode: Interrupt (DWT Debounce).r\n"))

	lcd, _ = display.NewLCD(i2c, 0x27)
	uart.Write([]byte("[STM32] [LCD] Register Successful.r\n"))

	ultrasonic.Register(trigger, echo)
	uart.Write([]byte("[STM32] [Ultrasonic] Job Start. Mode: Interrupt.r\n"))

	go uartReceiverTask()

	ticker := time.NewTicker(REPORT_INTERVAL)
	defer ticker.Stop()

	for {
		select {
		case <-ticker.C:
			ultrasonic.Trigger()
			time.Sleep(30 * time.Millisecond)
			dist := ultrasonic.GetDistance()
			if dist != -1 {
				hub.UpdateMeasures(dist, -1, -1, -1)
			}
			pkt := ioctrl.NewTelemetryPacket(hub.Snapshot())
			uart.Write(pkt.Serialize())
		}
	}
}

func uartReceiverTask() {
	parser := ioctrl.NewParser()
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				time.Sleep(time.Millisecond * 1)
				continue
			}
			ok, pkt := parser.Feed(b)
			if ok {
				led.Low()
				lcd.Print("Hello TinyGo!", "Receive CMD")
				cmdDispatch(pkt)
				led.High()
			}
		} else {
			time.Sleep(time.Millisecond * 1)
		}
	}
}

func cmdDispatch(pkt *ioctrl.Packet) {
	switch pkt.Type {
	case ioctrl.DEV_SERVO:
		handleServo(pkt.Cmd, pkt.Payload[:])
	case ioctrl.DEV_ULTRASONIC:
		handleUltrasonic(pkt.Cmd, pkt.Payload[:])
	case ioctrl.DEV_MOTOR:
		handleMotor(pkt.Cmd, pkt.Payload[:])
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

func handleMotor(cmd uint8, arg []byte) {
	switch cmd {
	case ioctrl.MOTOR_CMD_SET_SPEED:
		left := binary.BigEndian.Uint16(arg[:2])
		right := binary.BigEndian.Uint16(arg[2:4])
		motorCtrl.SetTarget(int16(left), int16(right))
		lcd.Print("Motor Set", "L:"+itoa(int(left))+", R:"+itoa(int(right)))
	case ioctrl.MOTOR_CMD_STOP:
		lcd.Print("Motor Reset", "L:0, R:0")
		motorCtrl.SetTarget(0, 0)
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

func itoa(val int) string {
	if val == 0 {
		return "0"
	}
	s := ""
	for val > 0 {
		digit := val % 10
		s = string('0'+byte(digit)) + s
		val = val / 10
	}
	return s
}
*/
