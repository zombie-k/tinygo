// Command manual_ps2：合并 motor + servo_ps2。
//
// 映射（与 motor 一致；整车 manual 仍是 RY 油门 / LY 云台）：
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
//	舵机: PCA9685 I2C1 PB6/PB7 @ 0x40；ch0 转向、ch15 云台（同 servo_ps2）
//	PS2:  CLK/SEL/CMD/DAT=PA5/PA4/PA3/PA2（DAT 上拉）；需 DWT
//	OLED: 同总线 0x3C
//
// TinyGo 节拍须 TIM1（scripts/patch-tinygo-f103-tick.sh）。架起车轮！
// 显示 FlushAsync 非阻塞；舵机写经 i2cbus.RunControl（可抢占 OLED DMA）。
//
//	tinygo flash -target=bluepill ./firmware/examples/manual_ps2
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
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

// 与 servo_ps2 相同端点，避免全行程顶死。
var steerCfg = control.ServoConfig{
	MinPulseNs: 500_000,
	MidPulseNs: 1_500_000,
	MaxPulseNs: 2_500_000,
}

const (
	STEERING_CHANNEL uint8 = 0
	SONAR_CHANNEL    uint8 = 15 // 与 servo_ps2 一致
	stickDeadzone    int16 = 8
	levelPct         int16 = 60
	flushIntervalMs  int64 = 50
)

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
		uart.Write([]byte("manual_ps2: DWT failed; PS2 timing unreliable\r\n"))
	}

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

	pca := pca9685.New(i2c, 0x40)
	pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	ctrl := servo.New(&pca)
	centerServos(ctrl)

	exoled.Banner(disp, "MANUAL+PS2", "LIFT WHEELS!", "START=arm", "O/SEL=stop")
	uart.Write([]byte("manual_ps2: TB6612+PCA9685 OK; LIFT WHEELS; START=arm\r\n"))

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	cfgErr, connected := exps2.Connect(pad, 10, 400*time.Millisecond, true,
		func(try int) { exoled.Banner(disp, "PS2 scan", "try="+textfmt.Itoa(try), "ConfigGamepad", "") },
		func(try, errCode int) {
			uart.Write([]byte("manual_ps2: config err=" + textfmt.Itoa(errCode) + " try=" + textfmt.Itoa(try) + "\r\n"))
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
	uart.Write([]byte("manual_ps2: connected type=" + typ + "; D-pad UD/LR drive; RY=sonar\r\n"))

	var (
		armed          bool
		failStreak     int
		n              int
		lastFlushMs    int64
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
			exoled.Show(disp, "READ FAIL", "fail="+textfmt.Itoa(failStreak), "motors STOP", "")
			exoled.TryFlush(disp, &lastFlushMs, nowMs, flushIntervalMs)
			led.Set(!led.Get())
			if failStreak >= 8 {
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("manual_ps2: reconfig OK\r\n"))
				}
			}
			time.Sleep(50 * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		if pad.Pressed(ps2.PSB_START) {
			armed = true
			uart.Write([]byte("manual_ps2: ARMED\r\n"))
		}
		if pad.Pressed(ps2.PSB_CIRCLE) || pad.Pressed(ps2.PSB_SELECT) {
			armed = false
			m.Stop()
			centerServos(ctrl)
			lastSteerPulse = -1
			lastSonarAngle = -1
			uart.Write([]byte("manual_ps2: DISARMED+center\r\n"))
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

		armStr := "DISARM"
		if armed {
			armStr = "ARMED"
		}

		if !armed {
			m.Stop()
			exoled.Show(disp, armStr+" "+typ,
				"thr="+textfmt.Itoa(int(throttle))+" turn="+textfmt.Itoa(int(turn)),
				"RY="+textfmt.Itoa(int(ry))+" ang="+textfmt.Itoa(int(sonarAngle)),
				"us="+textfmt.Itoa(int(pulse/1000)))
		} else if pad.Down(ps2.PSB_CROSS) {
			m.Brake()
			exoled.Show(disp, armStr+" BRAKE",
				"L="+textfmt.Itoa(int(left))+" R="+textfmt.Itoa(int(right)),
				"ang="+textfmt.Itoa(int(sonarAngle)),
				"release X")
		} else {
			m.SetSpeed(left, right)
			exoled.Show(disp, armStr+" run",
				"thr="+textfmt.Itoa(int(throttle))+" turn="+textfmt.Itoa(int(turn)),
				"L="+textfmt.Itoa(int(left))+" R="+textfmt.Itoa(int(right)),
				"ang="+textfmt.Itoa(int(sonarAngle))+" us="+textfmt.Itoa(int(pulse/1000)))
		}

		exoled.TryFlush(disp, &lastFlushMs, nowMs, flushIntervalMs)
		hostlink.SendReport(uart, nowMs, hostlink.Report{
			Armed:      armed,
			PS2OK:      failStreak == 0,
			Throttle:   int8(throttle),
			Turn:       int8(turn),
			DistanceMM: 0xFFFF,
			Left:       left,
			Right:      right,
		})

		if n%25 == 0 {
			uart.Write([]byte(
				"manual_ps2 n=" + textfmt.Itoa(n) +
					" armed=" + armStr +
					" thr=" + textfmt.Itoa(int(throttle)) + " turn=" + textfmt.Itoa(int(turn)) +
					" RY=" + textfmt.Itoa(int(ry)) +
					" L=" + textfmt.Itoa(int(left)) + " R=" + textfmt.Itoa(int(right)) +
					" ang=" + textfmt.Itoa(int(sonarAngle)) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}

func centerServos(ctrl *servo.Controller) {
	i2cbus.RunControl(func() {
		ctrl.SetPulse(STEERING_CHANNEL, control.TurnPulseNs(0, steerCfg))
		ctrl.SetAngle(SONAR_CHANNEL, int(control.SONAR_CENTER_DEG))
	})
}
