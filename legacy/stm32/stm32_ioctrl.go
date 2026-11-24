package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"runtime"
	"strconv"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

/* ***********************
   ------终极引脚规划------
   UART1:  PA9/PA10    	(串口通信)
   Motor:   PA2-PA5
   PWMA:   PB8 (TIM4)(电机驱动)
   PWMB:   PB9 (TIM4)(电机驱动)

   I2C1:PB6/PB7			(LCD1602, PCA9685舵机)
   I2C2:PB10/PB11       --预留

   --- 传感器 ---
   Trig:   		PB12
   Echo:   		PB13
   IR1:    		PB14
   IR2:    		PB15
   Motor1-4     PA2-PA5
   EncoderA:  	--
   EncoderB:  	--

*********************** */
/* ***********************
STM32引脚		树莓派 (RPi) 				引脚说明
PA9 (TX)		物理引脚 10 (GPIO 15 RXD)	STM32 发 -> 树莓派 收
PA10 (RX)		物理引脚 8 (GPIO 14 TXD)		STM32 收 <- 树莓派 发
GND				物理引脚 6 (GND)				必须共地，否则无法通信
*********************** */

const (
	BAUD_RATE             = 115200
	REPORT_INTERVAL       = 100 * time.Millisecond
	MOTOR_INTERVAL        = 20 * time.Millisecond
	TIMEOUT               = 23324 // max sensing distance (4m)
	MAX_RX_BYTES_PER_LOOP = 64

	MIN_PULSE_NS = 500000
	MAX_PULSE_NS = 2500000
	PERIOD_NS    = 20000000
	PERIOD_US    = 20000
	MAX_TOP      = 4095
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

	// L298N 电机引脚定义 (TIM4 PWM)
	motorEnA = machine.PB8
	motorEnB = machine.PB9
	motorIn1 = machine.PA2
	motorIn2 = machine.PA3
	motorIn3 = machine.PA4
	motorIn4 = machine.PA5
	// 码表光耦测速传感器
	EncoderA = machine.PB12
	EncoderB = machine.PB13

	// PS2
	clk = machine.PB11
	sel = machine.PB10
	cmd = machine.PA7
	dat = machine.PA6

	servo    = machine.PA8
	servoPwm = machine.TIM1
)

var (
	hub       *device.SensorHub
	dev       pca9685.Dev
	motorCtrl *motor.Controller
	driver    *motor.L298N
	//lcd       *display.Lcd
	oled *display.OLED

	ps2            *remote.PS2
	ultrasonicRead = true
	servoCh        uint8
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: BAUD_RATE})
	i2c.Configure(machine.I2CConfig{Frequency: 400 * 1000})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	trigger.Configure(machine.PinConfig{Mode: machine.PinOutput})
	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	//display.RecoverI2C(machine.PB6, machine.PB7)
	servo.Configure(machine.PinConfig{Mode: machine.PinOutput})
	servoPwm.Configure(machine.PWMConfig{Period: PERIOD_NS})
	servoCh, _ = servoPwm.Channel(servo)
}

func main() {
	time.Sleep(100 * time.Millisecond)
	uart.Write([]byte("STM32 System Booting...\r\n"))

	// 1. [核心] 全局开启 DWT
	if dwt.Enable() {
		uart.Write([]byte("[STM32] [DWT] Enabled (Precision Timing Available).\r\n"))
	}

	ps2 = remote.NewPS2(clk, cmd, sel, dat)
	uart.Write([]byte("[STM32] [PS2] Register Successful.r\n"))

	dev = pca9685.New(i2c, 0x40)
	dev.Configure(pca9685.PWMConfig{Period: PERIOD_NS})
	uart.Write([]byte("[STM32] [PCA9685] Register Successful.r\n"))

	driver = motor.NewL298N(machine.TIM2, motorEnA, motorEnB, motorIn1, motorIn2, motorIn3, motorIn4)
	encoderA := encoder.NewOpticalEncoder(EncoderA)
	encoderB := encoder.NewOpticalEncoder(EncoderB)
	motorCtrl = motor.NewMotorController(driver, encoderA, encoderB, motor.SpecTTMotor)
	motorCtrl.SetPIDEnable(false)
	uart.Write([]byte("[STM32] [Motor](OPTICAL OpticalEncoder) Load Successful.r\n"))

	hub = device.NewSensorHub()
	hub.RegisterDigital(ir1, ioctrl.BIT_IR_FRONT_LEFT, 1)
	hub.RegisterDigital(ir2, ioctrl.BIT_IR_FRONT_RIGHT, 1)
	hub.EnableDigitalInterrupts()
	uart.Write([]byte("[STM32] [IR] Mode: Interrupt (DWT Debounce).r\n"))

	ultrasonic.Register(trigger, echo)
	ultrasonic.Trigger()
	uart.Write([]byte("[STM32] [Ultrasonic] Register Successful. Mode: Interrupt.\r\n"))

	go uartReceiverTask()
	uart.Write([]byte("[STM32] [UART] Job Start.\r\n"))

	//lcd, _ = display.NewLCD(i2c, 0x27)
	oled = display.NewOLED(i2c, 0x3C)

	uart.Write([]byte("[STM32] [OLED] Register Successful.\r\n"))
	//oled.ShowMarquee(0, "[STM32]ss Hello TinyGo", 0)
	oled.ShowLine(0, "[STM32]ss Hello TinyGo")
	oled.Display()

	ticker := time.NewTicker(REPORT_INTERVAL)
	motorTick := time.NewTicker(50 * time.Millisecond)
	defer ticker.Stop()

	// 预触发控制Trigger
	// 35ms 提前量
	const preTriggerDuration = 35 * time.Millisecond
	lastTelemetryTime := time.Now()
	isTriggered := false
	counter := 0

	for {
		nextTelemetryTime := lastTelemetryTime.Add(REPORT_INTERVAL)
		timeRemaining := time.Until(nextTelemetryTime)
		if !isTriggered && timeRemaining <= preTriggerDuration {
			// 65ms + 12ms -> 77ms
			ultrasonic.Trigger()
			isTriggered = true
		}
		select {
		case <-motorTick.C:
			// motor update
			motorCtrl.UpdateOptical(uart)
		case t := <-ticker.C:
			//oled.Clear()
			//oled.ShowMarquee(0, "[STM32] Hello TinyGo 1234567890abcdefghigklmnopqrstuvwxyz", counter)
			counter++
			lastTelemetryTime = t
			isTriggered = false

			dist := ultrasonic.GetDistance()
			if dist != -1 {
				hub.UpdateMeasures(dist, -1, -1, -1)
			}

			d1, d2, d3, d4, mask, res := hub.Snapshot()
			pkt := ioctrl.NewTelemetryPacket(d1, d2, d3, d4, mask, res)
			_ = pkt
			maskIR1 := mask & (1 << ioctrl.BIT_IR_FRONT_LEFT)
			maskIR2 := mask & (1 << ioctrl.BIT_IR_FRONT_RIGHT)
			show := "IR-L:" + tool.Itoa(int(maskIR1)) + "|IR-R:" + tool.Itoa(int(maskIR2)) + "|D:" + tool.Itoa(int(d1))
			_ = show
			//oled.ShowLine(2, show)
			// 更新显示内容
			//oled.Display()

			uart.Write(pkt.Serialize())
		default:
			time.Sleep(1 * time.Millisecond)
		}
	}
}

func uartReceiverTask() {
	parser := ioctrl.NewParser()
	ps2Ticker := time.NewTicker(50 * time.Millisecond)
	busy := false
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				//time.Sleep(time.Millisecond * 1)
				//continue
			}
			ok, pkt := parser.Feed(b)
			if ok {
				led.Low()
				oled.Clear()
				cmdDispatch(pkt)
				oled.Display()
				led.High()
			}
			busy = true
		}

		select {
		case <-ps2Ticker.C:
			busy = true
			oled.Clear()
			oled.ShowLine(0, "--- SYSTEM DEBUG ---")
			if !ps2.Poll() {
				oled.ShowLine(1, "-- PS2 Disconnected --")
				oled.Display()
			} else {
				lx := int(ps2.LX)
				ly := int(ps2.LY)
				rx := int(ps2.RX)
				ry := int(ps2.RY)

				//turn := ps2.GetStick(uint8(lx))
				//throttle := ps2.GetStick(uint8(ly))
				target := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(255-rx)/255
				turn := int16(-100 + (200*lx)/255)
				throttle := int16(-100 + (200*ly)/255)

				if ps2.IsPressed(remote.Group2, remote.BtnL1) {
					throttle = 0
					turn = 0
				}
				setServo(servoCh, int(target))
				dwt.DelayUs(10)
				motorCtrl.SetArcadeDrive(throttle, turn)
				oled.ShowLine(1, "--- PS2 Connected ---")
				oled.ShowLine(2, "throttle: "+strconv.Itoa(int(throttle))+", turn: "+strconv.Itoa(int(turn)))
				oled.ShowLine(4, "Joy-Left("+tool.Itoa(lx)+", "+tool.Itoa(ly)+")")
				oled.ShowLine(5, "Joy-Right("+tool.Itoa(rx)+", "+tool.Itoa(ry)+")")
				oled.Display()
			}
		default:
			if busy {
				runtime.Gosched()
			} else {
				time.Sleep(1 * time.Millisecond)
			}
		}
	}
}

func cmdDispatch(pkt *ioctrl.Packet) {
	oled.ShowLine(0, "Recv uart type:"+tool.Itoa(int(pkt.Type))+"cmd:"+tool.Itoa(int(pkt.Cmd)))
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
	oled.ShowLine(5, "SER "+tool.Itoa(int(cmd))+" CH:"+tool.Itoa(int(channel))+" V:"+tool.Itoa(int(val)))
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
		oled.ShowLine(3, "MOT "+tool.Itoa(int(cmd))+" L:"+tool.Itoa(int(left))+" R:"+tool.Itoa(int(right)))
	case ioctrl.MOTOR_CMD_SET_ARCADE_DRIVE:
		throttle := int16(binary.BigEndian.Uint16(arg[:2]))
		turn := int16(binary.BigEndian.Uint16(arg[2:4]))
		motorCtrl.SetArcadeDrive(throttle, turn)
		oled.ShowLine(3, "MOT"+tool.Itoa(int(cmd))+" T:"+tool.Itoa(int(throttle))+"Turn:"+tool.Itoa(int(turn)))
	case ioctrl.MOTOR_CMD_STOP:
		//lcd.Print("Motor Reset", "L:0, R:0")
		motorCtrl.SetTarget(0, 0)
		oled.ShowLine(3, "MOT "+tool.Itoa(int(cmd))+" L:"+tool.Itoa(int(0))+" R:"+tool.Itoa(int(0)))
	case ioctrl.MOTOR_CMD_SET_PID:
		// 解析 12 字节的 PID 参数
		// [0-3] Kp, [4-7] Ki, [8-11] Kd
		kp := int32(binary.BigEndian.Uint32(arg[:4]))
		ki := int32(binary.BigEndian.Uint32(arg[4:8]))
		kd := int32(binary.BigEndian.Uint32(arg[8:12]))
		oled.ShowLine(7, "MOT "+tool.Itoa(int(cmd))+" KP:"+tool.Itoa(int(kp))+" KI:"+tool.Itoa(int(ki))+" KD:"+tool.Itoa(int(kd)))
		motorCtrl.SetPID(kp, ki, kd)
	case ioctrl.MOTOR_CMD_RESET:
		oled.ShowLine(3, "MOT "+tool.Itoa(int(cmd))+" L:"+tool.Itoa(int(0))+" R:"+tool.Itoa(int(0)))
		driver.Stop()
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

func setServo(channel uint8, pulseNs int) {
	if pulseNs > MAX_PULSE_NS {
		pulseNs = MAX_PULSE_NS
	}
	if pulseNs < MIN_PULSE_NS {
		pulseNs = MIN_PULSE_NS
	}
	top := servoPwm.Top()
	val := uint32(pulseNs/1000) * top / PERIOD_US
	if val > top {
		val = top
	}
	servoPwm.Set(servoCh, val)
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
