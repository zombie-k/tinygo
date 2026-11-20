package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/tracking"

	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"strconv"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

const TelemetryInterval = 100 * time.Millisecond
const PS2Interval = 50 * time.Millisecond
const (
	TurnMinPulseNs = 1_166_666 // 1.167ms -> 约60度
	TurnMaxPulseNs = 1_833_333 // 1.833ms -> 约120度

	MinPulseNs = 500_000
	MidPulseNs = 1500_000
	MaxPulseNs = 2500_000
	PeriodNs   = 20_000_000
	PeriodUs   = 20_000

	TurnChannel       = 0
	UltrasonicChannel = 1
)

// PCB V2
var (
	uart = machine.UART1
	led  = machine.LED

	// L298N 电机引脚定义 (TIM2 PWM)
	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB15
	AIN2 = machine.PB14
	BIN1 = machine.PB13
	BIN2 = machine.PB12
	//AIN1 = machine.PB14
	//AIN2 = machine.PB15
	//BIN1 = machine.PB12
	//BIN2 = machine.PB13
	// 码表红外光耦测速传感器
	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	// 超声波
	trig = machine.PB10
	echo = machine.PB11

	// 红外避障（2路）
	irLeft  = machine.PC15
	irRight = machine.PB1

	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2

	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC14
)

var (
	driver *motor.L298N
	oled   *display.OLED
	servos pca9685.Dev
	hub    *device.SensorHub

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
		uart.Write([]byte("[STM32] [Module] DWT Enabled.r\n"))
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
	uart.Write([]byte("[STM32] [Module] PCA9685 Loaded.\r\n"))

	oled = display.NewOLED(machine.I2C1, 0x3C)
	oled.ShowLine(0, "System Init...")
	oled.Display()

	driver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	driver.Stop()
	uart.Write([]byte("[STM32] [Module] TB6612FNG Loaded.\r\n"))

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
			if dist != -1 {
				hub.UpdateMeasures(dist, -1, -1, -1)
			}

			mask := hub.SensorMask()

			obs1 := mask & (1 << ioctrl.BitIrFrontLeft)
			obs2 := mask & (1 << ioctrl.BitIrFrontRight)
			pkt := ioctrl.NewTelemetryPacket(hub.Snapshot())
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
	pulseNs := int64(MinPulseNs) + int64(MaxPulseNs-MinPulseNs)*int64(turn+100)/200
	if pulseNs > TurnMaxPulseNs {
		pulseNs = TurnMaxPulseNs
	}
	if pulseNs < TurnMinPulseNs {
		pulseNs = TurnMinPulseNs
	}
	val := uint32(pulseNs/1000) * 4096 / PeriodUs
	if val > 4095 {
		val = 4095
	}
	//servos.SetPhased(TurnChannel, 0, val)

	driver.SetArcadeDrive(throttle, turn)
}

func setUltrasonicServoPulse(stick int16) {
	pulseNs := int64(MinPulseNs) + int64(MaxPulseNs-MinPulseNs)*int64(stick+100)/200
	if pulseNs > MaxPulseNs {
		pulseNs = MaxPulseNs
	}
	if pulseNs < MinPulseNs {
		pulseNs = MinPulseNs
	}
	val := uint32(pulseNs/1000) * 4096 / PeriodUs
	if val > 4095 {
		val = 4095
	}
	servos.SetPhased(UltrasonicChannel, 0, val)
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
					channel := binary.BigEndian.Uint32(pkt.Payload[0:4])
					val := binary.BigEndian.Uint16(pkt.Payload[4:8])
					switch pkt.Cmd {
					case ioctrl.ServoCmdSetAngle:
						setServoAngle(uint8(channel), int(val))
					}
				}
				led.High()
			}
		} else {
			time.Sleep(time.Millisecond * 1)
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
	if val > 4095 {
		val = 4095
	}
	servos.SetPhased(channel, 0, val)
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
