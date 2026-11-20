package main

import (
	"encoding/binary"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/ioctrl"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/tracking"
	//"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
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
	TurnMidTick    = 0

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

	// L298N 电机引脚定义 (TIM4 PWM, PB8/PB9)
	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB15
	AIN2 = machine.PB14
	BIN1 = machine.PB13
	BIN2 = machine.PB12
	// 码表红外光耦测速传感器
	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	// 超声波
	trig = machine.PB10
	echo = machine.PB11

	// 红外避障（2路）
	// 安装与语义（二选一，代码通用）：
	//  方案A-双前向(当前)：左、右模块均朝正前方，左装在车体左侧、右装在右侧。
	//    语义：irLeft=左前有障，irRight=右前有障。双红外同时触发或超声波过近时进入避障；选向时左前有障则不考虑左转、右前有障则不考虑右转。
	//  方案B-左右侧向(推荐)：左模块朝左约90°、右模块朝右约90°，用于检测车身两侧。
	//    语义：irLeft=左侧有障，irRight=右侧有障。与超声波“左90/右90”方向一致，融合更直观。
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
	tracking5 = machine.PC1
)

var (
	driver *motor.L298N
	oled   *display.OLED
	servos pca9685.Dev
	hub    *device.SensorHub
	mpu    *mpu6050.Dev // 姿态：偏航角用于显示与可选转向闭环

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

// ModeAuto 自动避障：独立模式，手柄设 level 作为基础速度，超声波+红外融合避障
const (
	ObstacleDistThresholdMM = 350 // 距离低于此值(mm)触发避障
	UltrasonicServoSettleMs = 500 // 舵机到位等待(ms)，MG996R 约 0.17s/60°，90° 约 250ms；供电偏低可适当加大
	UltrasonicAngleCenter   = 90  // 超声波舵机正前方
	AutoAvoidAngles         = 4   // 检测方向数：左90/左45/右45/右90

	UltrasonicAngleShift   = 90
	UltrasonicAngleLeft90  = 90 + UltrasonicAngleShift
	UltrasonicAngleLeft45  = 45 + UltrasonicAngleShift
	UltrasonicAngleRight45 = -45 + UltrasonicAngleShift
	UltrasonicAngleRight90 = -90 + UltrasonicAngleShift
	// 弧线转向：前轮打满 + 差速，前轮指向运动方向，不拖胎
	ArcTurnThrottlePct   = 90   // 弧线转向时油门(0~100)
	ArcTurnDuration90Ms  = 3000 // 约 90° 弧线转向时长(ms)
	ArcTurnDuration45Ms  = 2500 // 约 45° 弧线转向时长(ms)
	ArcTurn180DurationMs = 4000 // 调头 180° 时长(ms)
	// 坦克转向：前轮回正，左右轮反向，可对比测试
	TankTurnSpeedPct = 50 // 坦克转向时轮速(0~100)

	// 避障状态机运行周期：比 100ms 更短，转向时长更准、响应更快
	AvoidLoopInterval = 50 * time.Millisecond
)

// AvoidTurnUseTank true=坦克式转向 false=弧线转向，编译时改这里对比测试
var AvoidTurnUseTank = true

// 避障状态机(非阻塞)：4 方向测距 + 红外融合 + 可选 180° 调头
const (
	avoidNone = iota
	avoidStop
	avoidScanServo
	avoidScanWait
	avoidScanTrigger
	avoidScanWaitMeas
	avoidScanMeasure
	avoidChoose
	avoidArcTurn
	avoidTurn180
	avoidDone
)

var (
	operateMode         = ModeManual
	avoidState          = avoidNone
	avoidPhaseStart     = time.Time{}
	avoidAngleIndex     = 0
	avoidDists          = [AutoAvoidAngles]int32{-1, -1, -1, -1}
	avoidTurnLeft       = false // true=左转
	avoidTurnDurationMs = ArcTurnDuration90Ms
	isTriggered         = false    // 预触发已发，由 50ms 环置 true、100ms 或 avoidScanMeasure 置 false
	avoidStartYawCenti  = int32(0) // 进入转弯时的偏航(0.01°)，用于按角度结束转弯

	ultrasonicServoTurn = 0
)

// UseYawToEndAvoidTurn 为 true 时，避障转弯以 MPU 偏航角达到目标结束，否则仅按时间
var UseYawToEndAvoidTurn = true

// 4 个检测方向对应的舵机角度(度)
var avoidScanAngles = [AutoAvoidAngles]int{UltrasonicAngleLeft90, UltrasonicAngleLeft45, UltrasonicAngleRight45, UltrasonicAngleRight90}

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
	// 垂直安装时用 Y 轴积分偏航，方向反了则改为 -1：mpu.SetYawAxis(mpu6050.YawAxisY, -1)
	mpu.SetYawAxis(mpu6050.YawAxisY, 1)
	uart.Write([]byte("[STM32] MPU6050: 2s 后校准陀螺，请保持小车静止...\r\n"))
	time.Sleep(2 * time.Second)
	mpu.Calibrate()
	uart.Write([]byte("[STM32] [Module] MPU6050 Loaded.\r\n"))

	driver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	driver.Stop()
	encLeft := encoder.NewHardwareEncoder(3, EncLA, EncLB)
	encRight := encoder.NewHardwareEncoder(2, EncRA, EncRB)
	uart.Write([]byte("[STM32] [Module] TB6612FNG Loaded.\r\n"))

	servos = pca9685.New(machine.I2C1, 0x40)
	servos.Configure(pca9685.PWMConfig{Period: PeriodNs})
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
			if dist != -1 {
				hub.UpdateMeasures(dist, -1, -1, -1)
			}
			obs1 := mask & (1 << ioctrl.BitIrFrontLeft)
			obs2 := mask & (1 << ioctrl.BitIrFrontRight)
			pkt := ioctrl.NewTelemetryPacket(hub.Snapshot())
			_ = pkt
			//uart.Write(pkt.Serialize())

			leftRawSpeed := encLeft.Get()
			rightRawSpeed := encRight.Get()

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

func handleModeAuto(conn int, throttle *int16, mask uint32, dist int32, tAvoid time.Time) {
	if operateMode != ModeAuto {
		return
	}
	if conn == 0 {
		avoidState = avoidNone
		return
	}

	if avoidState == avoidNone {
		setServoAngle(UltrasonicChannel, UltrasonicAngleCenter)
		*throttle = level
		UpdateCarState(*throttle, TurnMidTick)
		irL := (mask & (1 << ioctrl.BitIrFrontLeft)) != 0
		irR := (mask & (1 << ioctrl.BitIrFrontRight)) != 0
		if (dist < ObstacleDistThresholdMM) || (irL || irR) {
			avoidState = avoidStop
			avoidPhaseStart = tAvoid
			UpdateCarState(0, TurnMidTick)
		}
	} else {
		runAvoidanceStateMachine(dist, tAvoid, mask)
	}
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

// TurnFromYawError 根据偏航误差计算转向量，用于航向保持或按角度转弯。
// errorCentiDeg = 目标偏航(0.01°) - 当前偏航(0.01°)；gainP 放大系数，一般 2～5。
// 返回 turn 范围 -100～100，可直接传给 UpdateCarState(throttle, turn)。
func TurnFromYawError(errorCentiDeg int32, gainP int32) int16 {
	raw := int16(errorCentiDeg * gainP / 100)
	if raw > 100 {
		return 100
	}
	if raw < -100 {
		return -100
	}
	return raw
}

// YawDeltaCentiDeg 当前偏航与某次记录值的差值(0.01°)，用于“转够 90° 就停”等逻辑
func YawDeltaCentiDeg(startCentiDeg int32) int32 {
	if mpu == nil {
		return 0
	}
	return mpu.GetYawCentiDeg() - startCentiDeg
}

func UpdateCarState(throttle, turn int16) {
	if !ready {
		driver.SetArcadeDrive(0, TurnMidTick)
		return
	}
	pulseNs := int64(MinPulseNs) + int64(MaxPulseNs-MinPulseNs)*int64(turn+100)/200
	pulseNs += 50_000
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
	servos.SetPhased(TurnChannel, 0, val)

	baseSpeed := int32(throttle) * int32(level) / 100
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

// setSteeringCenter 前轮转向舵机回正(90°)，坦克转向时使用
func setSteeringCenter() {
	val := uint32(MidPulseNs/1000) * 4096 / PeriodUs
	if val > 4095 {
		val = 4095
	}
	servos.SetPhased(TurnChannel, 0, val)
}

// DoTankTurn 坦克式原地转向：前轮回正，左右轮反向。speed 0~100，turnLeft 为 true 则左转
func DoTankTurn(speed int16, turnLeft bool) {
	//setSteeringCenter()
	if turnLeft {
		setServoPulse(TurnChannel, TurnMaxPulseNs)
		driver.SetSpeed(-speed, speed)
	} else {
		setServoPulse(TurnChannel, TurnMinPulseNs)
		driver.SetSpeed(speed, -speed)
	}
}

func runAvoidanceStateMachine(dist int32, now time.Time, mask uint32) {
	elapsed := now.Sub(avoidPhaseStart)
	obstacleLeft := (mask & (1 << ioctrl.BitIrFrontLeft)) != 0
	obstacleRight := (mask & (1 << ioctrl.BitIrFrontRight)) != 0

	switch avoidState {
	case avoidStop:
		UpdateCarState(0, 0)
		avoidAngleIndex = 0
		avoidState = avoidScanServo
		avoidPhaseStart = now

	case avoidScanServo:
		setServoAngle(UltrasonicChannel, avoidScanAngles[avoidAngleIndex])
		avoidState = avoidScanWait
		avoidPhaseStart = now

	case avoidScanWait:
		if elapsed >= UltrasonicServoSettleMs*time.Millisecond {
			avoidState = avoidScanMeasure
			avoidPhaseStart = now
		}

	case avoidScanTrigger:
		// 不在此处 Trigger，复用 50ms 环里的预触发，节省耗时
		avoidState = avoidScanWaitMeas
		avoidPhaseStart = now

	case avoidScanWaitMeas:
		avoidState = avoidScanMeasure

	case avoidScanMeasure:
		if dist < 0 {
			dist = 999
		}
		avoidDists[avoidAngleIndex] = dist
		avoidAngleIndex++
		if avoidAngleIndex < AutoAvoidAngles {
			avoidState = avoidScanServo
		} else {
			setUltrasonicServoPulse(0)
			avoidState = avoidChoose
		}
		avoidPhaseStart = now

	case avoidChoose:
		// 红外融合：irLeft 有信号则左转方向(左90°、左45°)视为有障；irRight 有信号则右转方向(右45°、右90°)视为有障。
		// 双前向安装时=左前/右前有障；侧向安装时=左侧/右侧有障。代码统一按“左/右侧有障”处理选向。
		if obstacleLeft {
			avoidDists[0] = 0
			avoidDists[1] = 0
		}
		if obstacleRight {
			avoidDists[2] = 0
			avoidDists[3] = 0
		}
		bestIdx := 0
		bestDist := avoidDists[0]
		for i := 1; i < AutoAvoidAngles; i++ {
			if avoidDists[i] > bestDist {
				bestDist = avoidDists[i]
				bestIdx = i
			}
		}
		if bestDist < ObstacleDistThresholdMM {
			// 前方/左/右均不足，调头 180°
			avoidTurnLeft = true
			avoidTurnDurationMs = ArcTurn180DurationMs
			if UseYawToEndAvoidTurn && mpu != nil {
				avoidStartYawCenti = mpu.GetYawCentiDeg()
			}
			avoidState = avoidTurn180
			avoidPhaseStart = now
		} else {
			// 选最优方向：0 左90, 1 左45, 2 右45, 3 右90
			avoidTurnLeft = bestIdx <= 1
			if bestIdx == 1 || bestIdx == 2 {
				avoidTurnDurationMs = ArcTurnDuration45Ms
			} else {
				avoidTurnDurationMs = ArcTurnDuration90Ms
			}
			if UseYawToEndAvoidTurn && mpu != nil {
				avoidStartYawCenti = mpu.GetYawCentiDeg()
			}
			avoidState = avoidArcTurn
			avoidPhaseStart = now
		}

	case avoidArcTurn:
		// 可选：按 MPU 偏航角结束（约 90°=9000 centideg 或 45°=4500）
		targetDelta := int32(9000)
		if avoidTurnDurationMs == ArcTurnDuration45Ms {
			targetDelta = 4500
		}
		yawReached := UseYawToEndAvoidTurn && mpu != nil &&
			(avoidTurnLeft && YawDeltaCentiDeg(avoidStartYawCenti) <= -targetDelta ||
				!avoidTurnLeft && YawDeltaCentiDeg(avoidStartYawCenti) >= targetDelta)
		if AvoidTurnUseTank {
			DoTankTurn(TankTurnSpeedPct, avoidTurnLeft)
			if yawReached || elapsed >= time.Duration(avoidTurnDurationMs)*time.Millisecond {
				UpdateCarState(0, TurnMidTick)
				avoidState = avoidDone
				avoidPhaseStart = now
			}
		} else {
			turnDir := int16(100)
			if avoidTurnLeft {
				turnDir = -100
			}
			UpdateCarState(ArcTurnThrottlePct, turnDir)
			if yawReached || elapsed >= time.Duration(avoidTurnDurationMs)*time.Millisecond {
				UpdateCarState(0, TurnMidTick)
				avoidState = avoidDone
				avoidPhaseStart = now
			}
		}

	case avoidTurn180:
		yaw180Reached := UseYawToEndAvoidTurn && mpu != nil && (avoidTurnLeft && YawDeltaCentiDeg(avoidStartYawCenti) <= -18000 || !avoidTurnLeft && YawDeltaCentiDeg(avoidStartYawCenti) >= 18000)
		if AvoidTurnUseTank {
			DoTankTurn(TankTurnSpeedPct, avoidTurnLeft)
			if yaw180Reached || elapsed >= ArcTurn180DurationMs*time.Millisecond {
				UpdateCarState(0, TurnMidTick)
				avoidState = avoidDone
				avoidPhaseStart = now
			}
		} else {
			turnDir := int16(100)
			if avoidTurnLeft {
				turnDir = -100
			}
			UpdateCarState(ArcTurnThrottlePct, turnDir)
			if yaw180Reached || elapsed >= ArcTurn180DurationMs*time.Millisecond {
				UpdateCarState(0, TurnMidTick)
				avoidState = avoidDone
				avoidPhaseStart = now
			}
		}
	case avoidDone:
		setServoAngle(UltrasonicChannel, UltrasonicAngleCenter)
		avoidState = avoidNone

	default:
		avoidState = avoidNone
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
				switch pkt.Type {
				case ioctrl.DevServo:
					channel := binary.BigEndian.Uint32(pkt.Payload[0:4])
					val := binary.BigEndian.Uint32(pkt.Payload[4:8])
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
