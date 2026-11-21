package main

import (
	"github.com/zombie-k/tinygo/pkg/board"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/servoctrl"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
	"github.com/zombie-k/tinygo/sensor/tracking"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"strconv"
	"time"
	"tinygo.org/x/drivers/pca9685"
)

const TelemetryInterval = 100 * time.Millisecond
const PS2Interval = 50 * time.Millisecond

// 舵机/通道常量来自 pkg/servoctrl（与 Arcade 共用）
const (
	TurnMinPulseNs    = servoctrl.TurnMinPulseNs
	TurnMaxPulseNs    = servoctrl.TurnMaxPulseNs
	TurnMidTick       = 0
	MinPulseNs        = servoctrl.MinPulseNs
	MidPulseNs        = servoctrl.MidPulseNs
	MaxPulseNs        = servoctrl.MaxPulseNs
	PeriodNs          = servoctrl.PeriodNs
	PeriodUs          = servoctrl.PeriodUs
	TurnChannel       = servoctrl.TurnChannel
	UltrasonicChannel = servoctrl.UltrasonicChannel
)

// PCB V2 — 引脚表见 pkg/board.Akeman
// 红外安装语义：
//
//	方案A-双前向(当前)：左/右前有障；方案B-侧向：左/右侧有障。选向逻辑统一按左/右处理。
var (
	pins = board.Akeman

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
	mpu      *mpu6050.Dev // 姿态：偏航角用于显示与可选转向闭环

	level int16 = 0
	ready       = false

	mpuYawDeg int32 = 0 // 最近一次 Update 的偏航角(度)，供显示与闭环
)

const (
	ModeManual  = 0
	ModeTracker = 1
	ModeAuto    = 2
	ModeConfig  = 3
)

var operateMode = ModeManual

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

	//display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)

	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 100_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	time.Sleep(200 * time.Millisecond)
	// MPU6050 与 I2C1 同总线 (PB6/PB7)，地址 0x68
	mpu = mpu6050.New(machine.I2C1)
	if err := mpu.Configure(); err != nil {
		uart.Write([]byte("[STM32] MPU6050 Configure failed\r\n"))
	}
	// 静止重力自动选偏航轴；方向反了：mpu.SetYawAxis(mpu.YawAxis(), -1)
	uart.Write([]byte("[STM32] MPU6050: 2s 后校准，请平放静止...\r\n"))
	time.Sleep(2 * time.Second)
	axis, _, _, _ := mpu.AutoSetYawAxis()
	_ = mpu.Calibrate()
	switch axis {
	case mpu6050.YawAxisX:
		uart.Write([]byte("[STM32] [Module] MPU6050 Loaded (yaw=X)\r\n"))
	case mpu6050.YawAxisY:
		uart.Write([]byte("[STM32] [Module] MPU6050 Loaded (yaw=Y)\r\n"))
	default:
		uart.Write([]byte("[STM32] [Module] MPU6050 Loaded (yaw=Z)\r\n"))
	}

	driver = motor.NewL298N(board.MotorPWMTimer, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	driver.Stop()
	encLeft := encoder.NewHardwareEncoder(3, EncLA, EncLB)
	encRight := encoder.NewHardwareEncoder(2, EncRA, EncRB)
	// 软件抽象为 motor.L298N（PWM+双IN 方向）。若 PCB 丝印为 TB6612，引脚语义通常仍兼容；未实测前不改类型名。
	uart.Write([]byte("[STM32] [Module] L298N motor driver Loaded.\r\n"))

	servos = pca9685.New(machine.I2C1, 0x40)
	servos.Configure(pca9685.PWMConfig{Period: PeriodNs})
	servoCtl = servoctrl.New(&servos)
	uart.Write([]byte("[STM32] [Module] PCA9685 Loaded.\r\n"))

	oled = display.NewOLED(machine.I2C1, 0x3C)
	oled.ShowLine(0, "System Init...")
	oled.Display()

	ultrasonic.Register(trig, echo)
	ultrasonic.Trigger()
	uart.Write([]byte("[STM32] [Module] Ultrasonic Loaded.\r\n"))

	hub = device.NewSensorHub()
	hub.RegisterDigital(irLeft, ioctrl.BitIrFrontLeft, 1)
	hub.RegisterDigital(irRight, ioctrl.BitIrFrontRight, 1)
	hub.EnableDigitalInterrupts()
	uart.Write([]byte("[STM32] [Module] IR Loaded.\r\n"))

	tracker := tracking.NewTracker(tracking1, tracking2, tracking3, tracking4, tracking5)
	trackerPID := pid.New(300, 0, 800)
	trackerPID.SetMaxIntegral(100000)

	ps2 := remote.NewPlayStation(clk, sel, cmd, dat)
	uart.Write([]byte("PlayStation2 Initialized: CLK->PA5, SEL->PA4, CMD->PA3, DAT->PA2\r\n"))
	InitJoyStack(ps2)

	UpdateCarState(0, TurnMidTick)
	setUltrasonicServoPulse(0)

	ticker := time.NewTicker(TelemetryInterval)
	defer ticker.Stop()
	avoidTicker := time.NewTicker(AvoidLoopInterval)
	defer avoidTicker.Stop()
	ps2Ticker := time.NewTicker(PS2Interval)
	defer ps2Ticker.Stop()
	trackerTicker := time.NewTicker(10 * time.Millisecond)
	defer trackerTicker.Stop()
	mpuTicker := time.NewTicker(100 * time.Millisecond)
	defer mpuTicker.Stop()

	// 预触发：在 telemetry 前 47ms 发 Trigger（Trigger 约 12ms + 回波往返 35ms，保证读 GetDistance 时已收到）
	const preTrig = (35 + 12) * time.Millisecond
	var (
		lastTriggerTime = time.Now()
		dist            = int32(-1)
		mask            = uint32(0)

		conn     = 0
		throttle = int16(0)
		turn     = int16(0)
		trkErr   = int32(0)
		raw      = int32(0)

		mpuCnt = 0
	)

	for {
		nextTriggerTime := lastTriggerTime.Add(AvoidLoopInterval)
		remainingTime := time.Until(nextTriggerTime)
		if !isTriggered && remainingTime <= preTrig {
			// 65ms + 12ms -> 77ms
			// 35 + 12 = 47
			ultrasonic.Trigger()
			isTriggered = true
		}
		select {
		case <-ticker.C:
			oled.Clear()
			leftRawSpeed := encLeft.Get()
			rightRawSpeed := encRight.Get()
			obs1 := mask & (1 << ioctrl.BitIrFrontLeft)
			obs2 := mask & (1 << ioctrl.BitIrFrontRight)

			// 刷新 SensorHub → 遥测 v1（默认不发 UART；需要上位机时打开 Write）
			flags := device.FlagWithMode(0, uint8(operateMode))
			if ready {
				flags |= device.FlagReady
			}
			hub.SetFlags(flags)
			hub.SetDistance(dist)
			if mpu != nil {
				hub.SetYawCenti(mpu.GetYawCentiDeg())
			}
			hub.SetEncoders(int32(leftRawSpeed), int32(rightRawSpeed))
			snap := hub.Snapshot()
			pkt := ioctrl.NewTelemetryPacket(ioctrl.Telemetry{
				DistMM: snap.DistMM, YawCenti: snap.YawCenti,
				EncLeft: snap.EncLeft, EncRight: snap.EncRight,
				DigitalMask: snap.DigitalMask, Flags: snap.Flags, Seq: snap.Seq,
			})
			_ = pkt
			// uart.Write(pkt.Serialize()) // telemetry TX disabled by design

			modeStr := "M:" + tool.Itoa(operateMode)
			if operateMode == ModeAuto && avoidState != avoidNone {
				modeStr += " Avoid"
			}
			if operateMode == ModeManual {
				modeStr += " Manual"
			}
			oled.ShowLine(0, "AkeMan "+modeStr)
			oled.ShowLine(1, "Conn:"+tool.Itoa(conn)+" Ready:"+strconv.FormatBool(ready))
			oled.ShowLine(2, "Dist:"+strconv.Itoa(int(dist))+" OL:"+strconv.Itoa(int(obs1))+" OR:"+strconv.Itoa(int(obs2)))
			oled.ShowLine(3, "Throttle: "+strconv.Itoa(int(throttle)))
			oled.ShowLine(4, "Turn: "+strconv.Itoa(int(turn))+" Yaw: "+strconv.Itoa(int(mpuYawDeg))+" deg")
			oled.ShowLine(5, "Level: "+strconv.Itoa(int(level))+" T:"+tracker.GetPinState())
			oled.ShowLine(6, "Err: "+strconv.Itoa(int(trkErr))+" Raw: "+strconv.Itoa(int(raw)))
			oled.ShowLine(7, "Speed L:"+strconv.Itoa(int(leftRawSpeed))+" R:"+strconv.Itoa(int(rightRawSpeed)))
			oled.Display()
		case tAvoid := <-avoidTicker.C:
			lastTriggerTime = tAvoid
			isTriggered = false
			dist = ultrasonic.GetDistance()
			mask = hub.SensorMask()
			handleModeAuto(conn, &throttle, mask, dist, tAvoid)
		case <-ps2Ticker.C:
			handlePS2(ps2, &conn)
			mask = hub.SensorMask()
			handModeManual(conn, ps2, &throttle, &turn, mask)
		case <-trackerTicker.C:
			handleModeTracker(tracker, &trkErr, trackerPID, &raw, &throttle, &turn)
		case <-mpuTicker.C:
			if mpu != nil {
				yaw, ax, ay, az, gx, gy, gz := mpu.Update()
				mpuYawDeg = yaw // 供 OLED 显示与航向闭环使用
				if mpuCnt%20 == 0 {
					println("角度[Yaw]: " + strconv.Itoa(int(yaw)) + "° | 加速度[mg]: X:" + strconv.Itoa(int(ax)) +
						" Y:" + strconv.Itoa(int(ay)) + " Z:" + strconv.Itoa(int(az)) + " | 陀螺[°/s]: X:" + strconv.Itoa(int(gx)) +
						" Y:" + strconv.Itoa(int(gy)) + " Z:" + strconv.Itoa(int(gz)))
				}
				mpuCnt++
			}
		}
	}
}

func handlePS2(ps2 *remote.PlayStation, conn *int) {
	if ps2.ReadGamepad(false, 0) {
		*conn = 1
		led.Low()
		if ps2.Button(remote.PSB_L1) {
			operateMode = ModeManual
		}
		if ps2.Button(remote.PSB_L2) {
			operateMode = ModeTracker
		}
		if ps2.Button(remote.PSB_SQUARE) {
			operateMode = ModeAuto
		}
		if ps2.ButtonPressed(remote.PSB_START) {
			ready = !ready
		}
		//if ps2.Button(remote.PSB_SELECT) {
		//	ready = false
		//}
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
	} else {
		*conn = 0
		UpdateCarState(0, TurnMidTick)
	}
}

func handModeManual(conn int, ps2 *remote.PlayStation, throttle *int16, turn *int16, mask uint32) {
	if operateMode != ModeManual {
		return
	}
	if conn != 1 {
		return
	}

	ultrasonicTurn := ps2.GetStick(remote.PSS_LY)
	rawThrottle := -ps2.GetStick(remote.PSS_RY)
	rawTurn := ps2.GetStick(remote.PSS_LX)

	*throttle = int16(int32(rawThrottle) * int32(level) / 100)
	*turn = int16(int32(rawTurn) * int32(level) / 100)

	obs1 := mask & (1 << ioctrl.BitIrFrontLeft)
	obs2 := mask & (1 << ioctrl.BitIrFrontRight)
	if obs1 != 0 || obs2 != 0 {
		if *throttle > 30 {
			*throttle = 30
		}
	}

	UpdateCarState(*throttle, *turn)
	setUltrasonicServoPulse(ultrasonicTurn)
	ultrasonicServoTurn = int(ultrasonicTurn)
}

func handleModeTracker(tracker *tracking.Tracker, trkErr *int32, trackerPID *pid.Controller, raw *int32, throttle *int16, turn *int16) {
	if operateMode == ModeTracker {
		*trkErr = tracker.GetErrors()
		*raw = trackerPID.Compute(0, *trkErr)
		*turn = int16(*raw / 1000)
		*throttle = level

		// 基于油门的动态防打转限幅
		maxTurn := level * 2
		if maxTurn < 30 {
			maxTurn = 30
		}
		if maxTurn > 100 {
			maxTurn = 100
		}

		if *turn > maxTurn {
			*turn = maxTurn
		}
		if *turn < -maxTurn {
			*turn = -maxTurn
		}
		UpdateCarState(*throttle, *turn)
	}
}

// UpdateCarState 应用油门/转向。
// throttle/turn 由调用方按 level 缩放后传入（Manual），或直接给目标值（Tracker/Auto 用 level 作油门）。
// 此处不再二次乘 level，避免 Manual 双重衰减。
func UpdateCarState(throttle, turn int16) {
	if !ready {
		driver.SetArcadeDrive(0, TurnMidTick)
		return
	}
	servoCtl.SetPulse(TurnChannel, servoctrl.TurnPulseFromStick(turn, 50_000))

	baseSpeed := int32(throttle)
	var leftSpeed, rightSpeed int32
	if turn > 0 {
		leftSpeed = baseSpeed
		rightSpeed = baseSpeed * int32(100-turn) / 100
	} else {
		leftSpeed = baseSpeed * int32(100+turn) / 100
		rightSpeed = baseSpeed
	}
	driver.SetSpeed(int16(leftSpeed), int16(rightSpeed))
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

func setServoAngle(channel uint8, angle int) {
	servoCtl.SetAngle(channel, angle)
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
