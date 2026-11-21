package main

import (
	"github.com/zombie-k/tinygo/pkg/board"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/servoctrl"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/tracking"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"strconv"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

const TelemetryInterval = 100 * time.Millisecond
const PS2Interval = 50 * time.Millisecond

const (
	TurnMinPulseNs    = servoctrl.TurnMinPulseNs
	TurnMaxPulseNs    = servoctrl.TurnMaxPulseNs
	MinPulseNs        = servoctrl.MinPulseNs
	MidPulseNs        = servoctrl.MidPulseNs
	MaxPulseNs        = servoctrl.MaxPulseNs
	PeriodNs          = servoctrl.PeriodNs
	PeriodUs          = servoctrl.PeriodUs
	TurnChannel       = servoctrl.TurnChannel
	UltrasonicChannel = servoctrl.UltrasonicChannel
)

// PCB V2 — 引脚表见 pkg/board.Arcade（tracking5=PC14）
var (
	pins = board.Arcade

	uart = pins.UART
	led  = pins.LED

	PWMA = pins.PWMA
	PWMB = pins.PWMB
	AIN1 = pins.AIN1
	AIN2 = pins.AIN2
	BIN1 = pins.BIN1
	BIN2 = pins.BIN2

	EncLA = pins.EncLA
	EncLB = pins.EncLB
	EncRA = pins.EncRA
	EncRB = pins.EncRB

	trig = pins.Trig
	echo = pins.Echo

	irLeft  = pins.IRLeft
	irRight = pins.IRRight

	clk = pins.PS2CLK
	sel = pins.PS2SEL
	cmd = pins.PS2CMD
	dat = pins.PS2DAT

	tracking1 = pins.Tracking1
	tracking2 = pins.Tracking2
	tracking3 = pins.Tracking3
	tracking4 = pins.Tracking4
	tracking5 = pins.Tracking5
)

var (
	driver   *motor.L298N
	oled     *display.OLED
	servos   pca9685.Dev
	servoCtl *servoctrl.Controller
	hub      *device.SensorHub

	level int16 = 0

	ready = false

	bluetooth = false
)

const (
	ModeManual  = 0
	ModeTracker = 1
	ModeAuto    = 2
	ModeConfig  = 3
)

var (
	//operateMode = ModeManual
	operateMode = ModeTracker
)

func init() {
	tool.DisableJTAG()

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

}

func main() {
	time.Sleep(time.Second * 1)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n[STM32] TinyGo Car System Booting...\r\n"))

	if dwt.Enable() {
		uart.Write([]byte("[STM32] [Module] DWT Enabled.\r\n"))
	}

	go uartReceiverTask()
	uart.Write([]byte("[STM32] [Module] UART Job Loaded.\r\n"))

	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	ps2 := remote.NewPlayStation(clk, sel, cmd, dat)
	uart.Write([]byte("PlayStation2 Initialized: CLK->PA5, SEL->PA4, CMD->PA3, DAT->PA2\r\n"))

	servos = pca9685.New(machine.I2C1, 0x40)
	servos.Configure(pca9685.PWMConfig{Period: PeriodNs})
	servoCtl = servoctrl.New(&servos)
	uart.Write([]byte("[STM32] [Module] PCA9685 Loaded.\r\n"))

	oled = display.NewOLED(machine.I2C1, 0x3C)
	oled.ShowLine(0, "System Init...")
	oled.Display()

	driver = motor.NewL298N(board.MotorPWMTimer, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	driver.Stop()
	// 软件抽象为 motor.L298N（PWM+双IN 方向）。若 PCB 丝印为 TB6612，引脚语义通常仍兼容；未实测前不改类型名。
	uart.Write([]byte("[STM32] [Module] L298N motor driver Loaded.\r\n"))

	ultrasonic.Register(trig, echo)
	ultrasonic.Trigger()
	uart.Write([]byte("[STM32] [Module] Ultrasonic Loaded.\r\n"))

	hub = device.NewSensorHub()
	//hub.RegisterDigital(irLeft, ioctrl.BitIrFrontLeft, 1)
	//hub.RegisterDigital(irRight, ioctrl.BitIrFrontRight, 1)
	hub.EnableDigitalInterrupts()
	//uart.Write([]byte("[STM32] [Module] IR Loaded.\r\n"))

	tracker := tracking.NewTracker(tracking1, tracking2, tracking3, tracking4, tracking5)
	trackerPID := pid.New(300, 0, 0)
	trackerPID.SetMaxIntegral(100000)

	UpdateCarState(0, 0)
	setUltrasonicServoPulse(0)

	InitJoyStack(ps2)

	ticker := time.NewTicker(TelemetryInterval)
	defer ticker.Stop()
	ps2Ticker := time.NewTicker(PS2Interval)
	defer ps2Ticker.Stop()
	trackerTicker := time.NewTicker(10 * time.Millisecond)
	defer trackerTicker.Stop()

	// 预触发控制Trigger
	// 35ms 提前量
	const preTrig = 50 * time.Millisecond
	lastTelemetry := time.Now()
	isTriggered := false

	var (
		conn     = 0
		throttle = int16(0)
		turn     = int16(0)
		trkErr   = int32(0)
		raw      = int32(0)
	)

	for {
		nextTelemetry := lastTelemetry.Add(TelemetryInterval)
		remainingTime := time.Until(nextTelemetry)
		if !isTriggered && remainingTime <= preTrig {
			// 65ms + 12ms -> 77ms
			ultrasonic.Trigger()
			isTriggered = true
		}
		select {
		case t := <-ticker.C:
			oled.Clear()
			//oled.ClearLine(0)
			//oled.ClearLine(1)
			//oled.ClearLine(2)
			//oled.ClearLine(3)
			//oled.ClearLine(4)
			//oled.ClearLine(5)
			//oled.ClearLine(6)
			lastTelemetry = t
			isTriggered = false

			dist := ultrasonic.GetDistance()
			mask := hub.SensorMask()
			obs1 := mask & (1 << ioctrl.BitIrFrontLeft)
			obs2 := mask & (1 << ioctrl.BitIrFrontRight)

			flags := device.FlagWithMode(0, uint8(operateMode))
			if ready {
				flags |= device.FlagReady
			}
			hub.SetFlags(flags)
			hub.SetDistance(dist)
			snap := hub.Snapshot()
			pkt := ioctrl.NewTelemetryPacket(ioctrl.Telemetry{
				DistMM: snap.DistMM, YawCenti: snap.YawCenti,
				EncLeft: snap.EncLeft, EncRight: snap.EncRight,
				DigitalMask: snap.DigitalMask, Flags: snap.Flags, Seq: snap.Seq,
			})
			uart.Write(pkt.Serialize())

			oled.ShowLine(0, "ArcadeDrive Mode:"+tool.Itoa(operateMode))
			oled.ShowLine(1, "Conn:"+tool.Itoa(conn)+" Ready:"+strconv.FormatBool(ready))
			oled.ShowLine(2, "Dist:"+strconv.Itoa(int(dist))+" OL:"+strconv.Itoa(int(obs1))+" OR:"+strconv.Itoa(int(obs2)))
			oled.ShowLine(3, "Throttle: "+strconv.Itoa(int(throttle)))
			oled.ShowLine(4, "Turn: "+strconv.Itoa(int(turn)))
			oled.ShowLine(5, "Level: "+strconv.Itoa(int(level))+" T:"+tracker.GetPinState())
			oled.ShowLine(6, "Err: "+strconv.Itoa(int(trkErr))+" Raw: "+strconv.Itoa(int(raw)))

			oled.Display()
		case <-ps2Ticker.C:
			if ps2.ReadGamepad(false, 0) {
				conn = 1
				led.Low()

				if ps2.Button(remote.PSB_L1) {
					operateMode = ModeManual
				}
				if ps2.Button(remote.PSB_L2) {
					operateMode = ModeTracker
				}
				if ps2.Button(remote.PSB_START) {
					ready = true
				}
				if ps2.Button(remote.PSB_SELECT) {
					ready = false
				}
				if ps2.ButtonPressed(remote.PSB_TRIANGLE) {
					level += 10
					if level >= 90 {
						level = 90
					}
				}
				if ps2.ButtonPressed(remote.PSB_CROSS) {
					level -= 10
					if level <= 0 {
						level = 0
					}
				}
				if ps2.Button(remote.PSB_R2) || ps2.Button(remote.PSB_R1) {
					level = 0
				}

				if operateMode == ModeManual {
					rawThrottle := -ps2.GetStick(remote.PSS_RY)
					rawTurn := ps2.GetStick(remote.PSS_LX)

					throttle = int16(int32(rawThrottle) * int32(level) / 100)
					turn = int16(int32(rawTurn) * int32(level) / 100)
					UpdateCarState(throttle, turn)
				}

			} else {
				conn = 0
				UpdateCarState(0, 0)
			}
		case <-trackerTicker.C:
			if operateMode == ModeTracker {
				trkErr = tracker.GetErrors()
				raw = trackerPID.Compute(0, trkErr)
				turn = int16(raw / 1000)
				throttle = level

				// 基于油门的动态防打转限幅
				maxTurn := level * 2
				if maxTurn < 30 {
					maxTurn = 30
				}
				if maxTurn > 100 {
					maxTurn = 100
				}

				if turn > maxTurn {
					turn = maxTurn
				}
				if turn < -maxTurn {
					turn = -maxTurn
				}
				UpdateCarState(throttle, turn)
			}
		}
	}
}

func UpdateCarState(throttle, turn int16) {
	if !ready {
		driver.SetArcadeDrive(0, 0)
		return
	}
	// 前轮转向舵机 ch0：摇杆 -100..100 → TurnMin/Max 脉宽（无 AkeMan 的 +50µs 偏置）
	servoCtl.SetPulse(TurnChannel, servoctrl.TurnPulseFromStick(turn, 0))
	driver.SetArcadeDrive(throttle, turn)
}

func setUltrasonicServoPulse(stick int16) {
	servoCtl.SetFromStick(UltrasonicChannel, stick)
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
				switch pkt.Type {
				case ioctrl.DevServo:
					channel, angle := ioctrl.ParseServoSetAngle(pkt.Payload[:])
					switch pkt.Cmd {
					case ioctrl.ServoCmdSetAngle:
						servoCtl.SetAngle(channel, int(angle))
					}
				}
				led.High()
			}
		} else {
			time.Sleep(time.Millisecond * 1)
		}
	}
}

func InitJoyStack(ps2 *remote.PlayStation) {
	println("正在寻找手柄...")
	oled.ShowLine(1, "正在寻找手柄...")
	oled.Display()
	retry := 0
	for {
		if retry > 5 {
			println("未检测到手柄！")
			break
		}
		// config_gamepad(压力感应, 震动)
		// 返回值 0 代表成功
		if ps2.ConfigGamepad(false, true) == 0 {
			println("手柄已连接，类型:", ps2.GetControllerType())
			break
		}
		retry++
		println("未发现手柄，0.5秒后重试...")
		time.Sleep(500 * time.Millisecond)
	}
}
