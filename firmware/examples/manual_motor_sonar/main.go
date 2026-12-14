// Command manual_motor_sonar：manual_ps2 + HC-SR04 + 正交编码 + 速度环。
//
// 电机和超声同时开着时主循环没有卡死。这一版只再加 follow 里多出来的两样：
// TIM3/TIM2 四倍频正交解码，以及 follow 同一组 SpeedConfig。没有 follow 的
// 门控、遥测任务和 10ms 状态机。速度环每 50ms 用编码器增量更新一次 PWM。
//
// 映射（与 manual_ps2 一致）：
//
//	↑/↓  油门 → ArcadeMix 左右轮（左摇杆 LY 回落）
//	←/→  转向 → 舵机 ch0 + ArcadeMix（左摇杆 LX 回落）
//	RY   声呐云台 ch15（0..180°，中位 90°）
//	START  解锁（armed）后才出扭矩；舵机始终可动
//	○ / SELECT  上锁并 Stop；云台/转向回中
//	×  按住 Brake
//
// 接线（PCB V2 / AkeMan）：
//
//	电机: PWMA/PWMB=PB8/PB9（TIM4 20kHz），AIN1/2=PB15/14，BIN1/2=PB13/12
//	超声: Trig=PB10、Echo=PB11；Echo 双边沿中断，优先级 0
//	编码: 左轮 TIM3 PA6/PA7，右轮 TIM2 PA1/PA0
//	舵机: PCA9685 I2C1 PB6/PB7 @ 0x40；ch0 转向、ch15 云台
//	PS2:  CLK/SEL/CMD/DAT=PA5/PA4/PA3/PA2（DAT 上拉）；需 DWT
//	OLED: 同总线 0x3C
//
// TinyGo 节拍须 TIM1（scripts/patch-tinygo-f103-tick.sh）。架起车轮！
// 每圈成功读到手柄就翻转 PC13。灯停住时，主循环没有再往下走。
//
//	tinygo flash -target=bluepill ./firmware/examples/manual_motor_sonar
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exoled"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exps2"
	"github.com/zombie-k/tinygo/firmware/examples/internal/hostlink"
	"github.com/zombie-k/tinygo/pkg/textfmt"
	"tinygo.org/x/drivers/pca9685"
)

var calib = motor.Calib{
	InvertLeft:  false,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

var steerCfg = control.ServoConfig{
	MinPulseNs: 500_000,
	MidPulseNs: 1_500_000,
	MaxPulseNs: 2_500_000,
}

const (
	STEERING_CHANNEL uint8 = 0
	SONAR_CHANNEL    uint8 = 15 // 与 servo_ps2 / manual_ps2 一致
	stickDeadzone    int16 = 8
	levelPct         int16 = 60
	flushIntervalMs  int64 = 50
	sonarIntervalMs  int64 = 60 // 与 examples/sonar 相同，模块建议 ≥60ms
	encoderPeriodMs  int64 = 50 // 与 follow 速度环控制周期相同
)

// speedCfg 与 firmware/app/follow/config.go 的 Speed 字段相同。
var speedCfg = control.SpeedConfig{
	Enabled:         true,
	MaxPulsesL:      370,
	MaxPulsesR:      370,
	EncoderSignL:    1,
	EncoderSignR:    1,
	MinPWM:          5,
	Kp:              500,
	Ki:              800,
	Kd:              0,
	SlewLimit:       30,
	StallPWM:        60,
	StallCycles:     20,
	ControlPeriodMs: 50,
}

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	if !dwt.Enable() {
		uart.Write([]byte("manual_motor_sonar: DWT failed; PS2/sonar timing unreliable\r\n"))
	}

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

	i2c, disp := exoled.InitI2C(pins.I2CSCL, pins.I2CSDA)

	m := motor.NewTB6612(motor.Config{
		PWM:      board.MotorPWMTimer,
		PWMA:     pins.PWMA,
		PWMB:     pins.PWMB,
		AIN1:     pins.AIN1,
		AIN2:     pins.AIN2,
		BIN1:     pins.BIN1,
		BIN2:     pins.BIN2,
		STBY:     pins.STBY,
		HasSTBY:  false,
		PeriodNs: motor.PERIOD_20KHZ,
		Calib:    calib,
	})
	m.Stop()

	encLeft := encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
	encRight := encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
	speed := control.NewSpeedState(speedCfg)

	pca := pca9685.New(i2c, 0x40)
	pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	ctrl := servo.New(&pca)
	centerServos(ctrl)

	exoled.Banner(disp, "MOTOR+SONAR+PID", "LIFT WHEELS!", "START=arm", "O/SEL=stop")
	uart.Write([]byte("manual_motor_sonar: TB6612+HC-SR04+encoder PID; LIFT WHEELS; START=arm\r\n"))

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	cfgErr, connected := exps2.Connect(pad, 10, 400*time.Millisecond, true,
		func(try int) { exoled.Banner(disp, "PS2 scan", "try="+textfmt.Itoa(try), "ConfigGamepad", "") },
		func(try, errCode int) {
			uart.Write([]byte("manual_motor_sonar: config err=" + textfmt.Itoa(errCode) + " try=" + textfmt.Itoa(try) + "\r\n"))
		})
	if !connected {
		m.Stop()
		exoled.Banner(disp, "NO PAD", "cfg="+textfmt.Itoa(cfgErr), "check wiring", "ATT CMD DAT")
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	exoled.Banner(disp, "PAD OK", typ, "UD thr LR steer", "RY sonar")
	uart.Write([]byte("manual_motor_sonar: connected type=" + typ + "; D-pad UD/LR drive; RY=sonar\r\n"))

	var (
		armed          bool
		failStreak     int
		n              int
		lastFlushMs    int64
		lastSonarMs    int64
		lastMm         int32 = -1
		lastEncMs      int64
		encPrimed      bool
		encDL, encDR   int32
		stalled        bool
		lastSteerPulse int32 = -1
		lastSonarAngle int16 = -1
	)

	for {
		nowMs := time.Now().UnixMilli()
		ok := pad.ReadGamepad(false, 0)
		n++
		if !ok {
			failStreak++
			m.Stop()
			armed = false
			speed.SetTarget(0, 0)
			sampleEncoders(encLeft, encRight, nowMs, &lastEncMs, &encPrimed, &encDL, &encDR)
			serviceSonar(&lastSonarMs, &lastMm, nowMs)
			exoled.Show(disp, "READ FAIL", "fail="+textfmt.Itoa(failStreak), "motors STOP", distLine(lastMm))
			exoled.TryFlush(disp, &lastFlushMs, nowMs, flushIntervalMs)
			led.Set(!led.Get())
			if failStreak >= 8 {
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("manual_motor_sonar: reconfig OK\r\n"))
				}
			}
			time.Sleep(50 * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		if pad.Pressed(ps2.PSB_START) {
			armed = true
			stalled = false
			uart.Write([]byte("manual_motor_sonar: ARMED\r\n"))
		}
		if pad.Pressed(ps2.PSB_CIRCLE) || pad.Pressed(ps2.PSB_SELECT) {
			armed = false
			stalled = false
			m.Stop()
			speed.SetTarget(0, 0)
			centerServos(ctrl)
			lastSteerPulse = -1
			lastSonarAngle = -1
			uart.Write([]byte("manual_motor_sonar: DISARMED+center\r\n"))
		}

		hostlink.Poll(uart, nowMs)
		if hostlink.State.Armed {
			armed = true
		} else if hostlink.State.Mode == 3 {
			armed = false
		}

		throttle, turn := exps2.LeftDrive(pad, levelPct, stickDeadzone)
		ry := exps2.Deadzone(pad.GetStick(ps2.PSS_RY), stickDeadzone)
		var left, right int16
		if l, r, ok := hostlink.State.WheelFresh(nowMs); ok {
			left, right = l, r
		} else if thr, trn, ok := hostlink.State.DriveFresh(nowMs); ok {
			throttle, turn = thr, trn
			left, right = control.ArcadeMix(throttle, turn)
		} else {
			left, right = control.ArcadeMix(throttle, turn)
		}

		pulse := control.TurnPulseNs(turn, steerCfg)
		sonarAngle := exps2.SonarAngleFromStick(ry)
		if hostlink.State.TakeSteerCenter() {
			pulse = control.TurnPulseNs(0, steerCfg)
		} else if us, ok := hostlink.State.SteerPulseSet(); ok {
			pulse = int32(us) * 1000
		} else if ang, ok := hostlink.State.SteerAngleSet(); ok {
			pulse = control.TurnPulseNs(int16(ang)-90, steerCfg)
		}
		if ang, ok := hostlink.State.SonarAngleSet(); ok {
			sonarAngle = int16(ang)
		}
		if pulse != lastSteerPulse || sonarAngle != lastSonarAngle {
			p, a := pulse, sonarAngle
			i2cbus.RunControl(func() {
				if p != lastSteerPulse {
					ctrl.SetPulse(STEERING_CHANNEL, p)
				}
				if a != lastSonarAngle {
					ctrl.SetAngle(SONAR_CHANNEL, int(a))
				}
			})
			lastSteerPulse = pulse
			lastSonarAngle = sonarAngle
		}

		serviceSonar(&lastSonarMs, &lastMm, nowMs)
		encReady := sampleEncoders(encLeft, encRight, nowMs, &lastEncMs, &encPrimed, &encDL, &encDR)

		armStr := "DISARM"
		if stalled {
			armStr = "STALL"
			armed = false
		} else if armed {
			armStr = "ARMED"
		}

		var pwmL, pwmR int16
		if !armed {
			speed.SetTarget(0, 0)
			m.Stop()
			exoled.Show(disp, armStr+" "+typ,
				"thr="+textfmt.Itoa(int(throttle))+" turn="+textfmt.Itoa(int(turn)),
				distLine(lastMm),
				"dL="+textfmt.Itoa(int(encDL))+" dR="+textfmt.Itoa(int(encDR)))
		} else if pad.Down(ps2.PSB_CROSS) {
			speed.SetTarget(0, 0)
			m.Brake()
			exoled.Show(disp, armStr+" BRAKE",
				"L="+textfmt.Itoa(int(left))+" R="+textfmt.Itoa(int(right)),
				distLine(lastMm),
				"release X")
		} else {
			speed.SetTarget(left, right)
			if encReady {
				speed.Update(encDL, encDR)
			}
			if speed.Locked() {
				stalled = true
				armed = false
				speed.SetTarget(0, 0)
				m.Stop()
				uart.Write([]byte("manual_motor_sonar: STALL\r\n"))
				exoled.Show(disp, "STALL",
					"pwm held 0",
					distLine(lastMm),
					"START to clear")
			} else {
				pwmL, pwmR = speed.PWM()
				m.SetSpeed(pwmL, pwmR)
				exoled.Show(disp, armStr+" pid",
					"thr="+textfmt.Itoa(int(throttle))+" turn="+textfmt.Itoa(int(turn)),
					"P"+textfmt.Itoa(int(pwmL))+"/"+textfmt.Itoa(int(pwmR)),
					distLine(lastMm))
			}
		}

		exoled.TryFlush(disp, &lastFlushMs, nowMs, flushIntervalMs)
		dist := uint16(0xFFFF)
		if lastMm >= 0 && lastMm <= 0xFFFF {
			dist = uint16(lastMm)
		}
		hostlink.SendReport(uart, nowMs, hostlink.Report{
			Armed:      armed,
			PS2OK:      failStreak == 0,
			Throttle:   int8(throttle),
			Turn:       int8(turn),
			DistanceMM: dist,
			Left:       left,
			Right:      right,
		})

		if n%25 == 0 {
			uart.Write([]byte(
				"manual_motor_sonar n=" + textfmt.Itoa(n) +
					" armed=" + armStr +
					" thr=" + textfmt.Itoa(int(throttle)) + " turn=" + textfmt.Itoa(int(turn)) +
					" L=" + textfmt.Itoa(int(left)) + " R=" + textfmt.Itoa(int(right)) +
					" pwm=" + textfmt.Itoa(int(pwmL)) + "/" + textfmt.Itoa(int(pwmR)) +
					" dL=" + textfmt.Itoa(int(encDL)) + " dR=" + textfmt.Itoa(int(encDR)) +
					" " + distLine(lastMm) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}

// sampleEncoders 每 50ms 取一次增量。第一次只对齐窗口，不交给速度环。
// 返回 true 表示 dL/dR 是新的 50ms 样本。
func sampleEncoders(left, right *encoder.HardwareEncoder, nowMs int64, lastMs *int64, primed *bool, dL, dR *int32) bool {
	if left == nil || right == nil || nowMs-*lastMs < encoderPeriodMs {
		return false
	}
	*lastMs = nowMs
	*dL = left.Get()
	*dR = right.Get()
	if !*primed {
		*primed = true
		*dL, *dR = 0, 0
		return false
	}
	return true
}

func serviceSonar(lastSonarMs *int64, lastMm *int32, nowMs int64) {
	if nowMs-*lastSonarMs < sonarIntervalMs {
		return
	}
	*lastSonarMs = nowMs
	if mm := sonar.TryRead(); mm >= 0 {
		*lastMm = mm
	}
	sonar.Trigger()
}

func centerServos(ctrl *servo.Controller) {
	i2cbus.RunControl(func() {
		ctrl.SetPulse(STEERING_CHANNEL, control.TurnPulseNs(0, steerCfg))
		ctrl.SetAngle(SONAR_CHANNEL, int(control.SONAR_CENTER_DEG))
	})
}

func distLine(mm int32) string {
	if mm < 0 {
		return "mm=----"
	}
	return "mm=" + textfmt.Itoa(int(mm))
}
