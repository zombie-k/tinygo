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

var (
	uart = machine.UART1 // Tx:PA9 Rx:PA10
	i2c  = machine.I2C1  // SCL:PB6 SDA:PB7
	led  = machine.LED

	// L298N 电机引脚定义 (TIM1 PWM)
	PWMA = machine.PB9
	PWMB = machine.PB8
	AIN1 = machine.PB13
	AIN2 = machine.PB12
	BIN1 = machine.PB14
	BIN2 = machine.PB15

	// 正交（霍尔）编码器
	EncPinLA = machine.PA6 // 电机左（TIM3_CH1）
	EncPinLB = machine.PA7 // 电机左（TIM3_CH2）
	EncPinRA = machine.PA1 // 电机右（TIM2_CH2）
	EncPinRB = machine.PA0 // 电机右（TIM2_CH1）

	// PS2
	clk = machine.PA2 // clock
	sel = machine.PA3 // select
	cmd = machine.PB4 // command
	dat = machine.PB5 // data

	// 超声波舵机转向
	servoUltra = machine.PA8 // TIM1

	// 超声波
	trig = machine.PB10
	echo = machine.PB11

	// 红外避障（2路）
	irLeft  = machine.PC15
	irRight = machine.PB1

	// 红外接收头
	//irReceiver = machine.PA12

	// 5路循迹模块
	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC14

	// 电池电压检测
	battery = machine.PB0
)

const (
	BAUD_RATE = 115200

	MIN_PULSE_NS = 500_000
	MAX_PULSE_NS = 2_500_000
	PERIOD_NS    = 20_000_000
	PERIOD_US    = 20_000

	TELEMETRY_INTERVAL = 100 * time.Millisecond
)

var (
	servoPWM = machine.TIM1
	servoCh  uint8

	hub         *device.SensorHub
	dev         pca9685.Dev
	motorCtrl   *motor.Controller
	motorDriver *motor.L298N
	oled        *display.OLED
	ps2         *remote.PS2
)

func init() {
	uart.Configure(machine.UARTConfig{BaudRate: BAUD_RATE})
	i2c.Configure(machine.I2CConfig{Frequency: 400_000})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	trig.Configure(machine.PinConfig{Mode: machine.PinOutput})
	echo.Configure(machine.PinConfig{Mode: machine.PinInputPulldown})
	//display.RecoverI2C(machine.PB6, machine.PB7)
	servoUltra.Configure(machine.PinConfig{Mode: machine.PinOutput})
	servoPWM.Configure(machine.PWMConfig{Period: PERIOD_NS})
	servoCh, _ = servoPWM.Channel(servoUltra)
}

func main() {
	time.Sleep(100 * time.Millisecond)
	uart.Write([]byte("[STM32] TinyGo Car System Booting...\r\n"))

	if dwt.Enable() {
		uart.Write([]byte("[STM32] [Module] DWT Enabled.r\n"))
	}

	go UARTReceiverTask()
	uart.Write([]byte("[STM32] [Module] UART Job Loaded.\r\n"))

	oled = display.NewOLED(i2c, 0x3C)
	oled.ShowLine(0, "[STM32] TinyGo System")
	oled.Display()
	uart.Write([]byte("[STM32] [Module] OLED Loaded.\r\n"))

	ultrasonic.Register(trig, echo)
	ultrasonic.Trigger()
	uart.Write([]byte("[STM32] [Module] Ultrasonic Loaded.\r\n"))

	ps2 = remote.NewPS2(clk, cmd, sel, dat)
	uart.Write([]byte("[STM32] [Module] PS2 Loaded.\r\n"))

	dev = pca9685.New(i2c, 0x40)
	dev.Configure(pca9685.PWMConfig{Period: PERIOD_NS})
	uart.Write([]byte("[STM32] [Module] PCA9685 Loaded.\r\n"))

	motorDriver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	encoderA := encoder.NewHardwareEncoder(3, EncPinLA, EncPinLB)
	encoderB := encoder.NewHardwareEncoder(2, EncPinRA, EncPinRB)
	motorCtrl = motor.NewMotorController(motorDriver, encoderA, encoderB, motor.SpecJBG520R19L11RPM530)
	motorCtrl.SetPIDEnable(false)
	uart.Write([]byte("[STM32] [Module] TB6612FNG Loaded.\r\n"))

	hub = device.NewSensorHub()
	hub.RegisterDigital(irLeft, ioctrl.BIT_IR_FRONT_LEFT, 1)
	hub.RegisterDigital(irRight, ioctrl.BIT_IR_FRONT_RIGHT, 1)
	hub.EnableDigitalInterrupts()
	uart.Write([]byte("[STM32] [Module] IR Loaded.\r\n"))

	tickTelemetry := time.NewTicker(TELEMETRY_INTERVAL)
	tickMotor := time.NewTicker(50 * time.Millisecond)

	// 预触发控制Trigger
	// 35ms 提前量
	const preTrig = 35 * time.Millisecond
	lastTelemetry := time.Now()
	isTriggered := false

	for {
		nextTelemetry := lastTelemetry.Add(TELEMETRY_INTERVAL)
		remaining := time.Until(nextTelemetry)
		if !isTriggered && remaining <= preTrig {
			// 65ms + 12ms -> 77ms
			ultrasonic.Trigger()
			isTriggered = true
		}
		select {
		case <-tickMotor.C:
			motorCtrl.Update()
		case t := <-tickTelemetry.C:
			lastTelemetry = t
			isTriggered = false

			dist := ultrasonic.GetDistance()
			if dist != -1 {
				hub.UpdateMeasures(dist, -1, -1, -1)
			}

			d1, d2, d3, d4, mask, res := hub.Snapshot()
			pkt := ioctrl.NewTelemetryPacket(d1, d2, d3, d4, mask, res)

			uart.Write(pkt.Serialize())
		default:
			time.Sleep(time.Millisecond)
		}
	}
}

func UARTReceiverTask() {
	parser := ioctrl.NewParser()
	tickPS2 := time.NewTicker(50 * time.Millisecond)
	busy := false
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err == nil {
				ok, pkt := parser.Feed(b)
				if ok {
					led.Low()
					oled.Clear()
					dispatch(pkt)
					oled.Display()
					led.High()
				}
				busy = true
			}
		}

		select {
		case <-tickPS2.C:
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

				turn := ps2.GetStick(ps2.LX)
				throttle := ps2.GetStick(ps2.LY)
				target := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(255-ps2.RX)/255

				if ps2.IsPressed(remote.Group2, remote.BtnL1) {
					throttle = 0
					turn = 0
				}
				setSingleServo(int(target))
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

func dispatch(pkt *ioctrl.Packet) {
	switch pkt.Type {
	case ioctrl.DEV_SERVO:
		handleServo(pkt.Cmd, pkt.Payload[:])
	case ioctrl.DEV_ULTRASONIC:
		handleUltrasonic(pkt.Cmd, pkt.Payload[:])
	case ioctrl.DEV_MOTOR:
		handleMotor(pkt.Cmd, pkt.Payload[:])
	}
}

func handleUltrasonic(cmd uint8, arg []byte) {
	if cmd == ioctrl.SENSOR_ULTRA_CMD_READ {
		nr := binary.BigEndian.Uint32(arg[:4])
		if nr == ioctrl.ARG_SENSOR_DIR_READ {
			//ultrasonicRead = true
		} else if nr == ioctrl.ARG_SENSOR_DIR_RST {
			//ultrasonicRead = false
		}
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
		oled.ShowLine(2, "throttle: "+strconv.Itoa(int(throttle))+", turn: "+strconv.Itoa(int(turn)))
	case ioctrl.MOTOR_CMD_STOP:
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
		motorDriver.Stop()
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
	if val > 4095 {
		val = 4095
	}
	dev.Set(channel, val)
}

func setServoAngle(channel uint8, angle int) {
	target := int64(MIN_PULSE_NS) + int64(MAX_PULSE_NS-MIN_PULSE_NS)*int64(angle)/180
	setServoPulse(channel, int(target))
}

func setSingleServo(pulseNs int) {
	if pulseNs > MAX_PULSE_NS {
		pulseNs = MAX_PULSE_NS
	}
	if pulseNs < MIN_PULSE_NS {
		pulseNs = MIN_PULSE_NS
	}
	top := servoPWM.Top()
	val := uint32(pulseNs/1000) * top / PERIOD_US
	if val > top {
		val = top
	}
	servoPWM.Set(servoCh, val)
}
