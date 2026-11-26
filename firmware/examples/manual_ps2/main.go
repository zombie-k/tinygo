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
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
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

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	time.Sleep(50 * time.Millisecond)

	disp := oled.New(i2c, 0x3C)
	disp.Init()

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

	show(disp, "MANUAL+PS2", "LIFT WHEELS!", "START=arm", "O/SEL=stop")
	disp.Flush()
	uart.Write([]byte("manual_ps2: TB6612+PCA9685 OK; LIFT WHEELS; START=arm\r\n"))

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	connected := false
	var cfgErr int
	for try := 0; try < 10; try++ {
		show(disp, "PS2 scan", "try="+itoa(try), "ConfigGamepad", "")
		disp.Flush()
		cfgErr = pad.ConfigGamepad(false, true)
		if cfgErr == 0 {
			connected = true
			break
		}
		uart.Write([]byte("manual_ps2: config err=" + itoa(cfgErr) + " try=" + itoa(try) + "\r\n"))
		time.Sleep(400 * time.Millisecond)
	}
	if !connected {
		m.Stop()
		show(disp, "NO PAD", "cfg="+itoa(cfgErr), "check wiring", "ATT CMD DAT")
		disp.Flush()
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	show(disp, "PAD OK", typ, "UD thr LR steer", "RY sonar")
	disp.Flush()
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
			show(disp, "READ FAIL", "fail="+itoa(failStreak), "motors STOP", "")
			tryFlush(disp, &lastFlushMs, nowMs)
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

		throttle, turn := leftDrive(pad)
		ry := deadzone(pad.GetStick(ps2.PSS_RY))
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
		sonarAngle := sonarAngleFromStick(ry)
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
			show(disp, armStr+" "+typ,
				"thr="+i16toa(throttle)+" turn="+i16toa(turn),
				"RY="+i16toa(ry)+" ang="+i16toa(sonarAngle),
				"us="+itoa(int(pulse/1000)))
		} else if pad.Down(ps2.PSB_CROSS) {
			m.Brake()
			show(disp, armStr+" BRAKE",
				"L="+i16toa(left)+" R="+i16toa(right),
				"ang="+i16toa(sonarAngle),
				"release X")
		} else {
			m.SetSpeed(left, right)
			show(disp, armStr+" run",
				"thr="+i16toa(throttle)+" turn="+i16toa(turn),
				"L="+i16toa(left)+" R="+i16toa(right),
				"ang="+i16toa(sonarAngle)+" us="+itoa(int(pulse/1000)))
		}

		tryFlush(disp, &lastFlushMs, nowMs)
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
				"manual_ps2 n=" + itoa(n) +
					" armed=" + armStr +
					" thr=" + i16toa(throttle) + " turn=" + i16toa(turn) +
					" RY=" + i16toa(ry) +
					" L=" + i16toa(left) + " R=" + i16toa(right) +
					" ang=" + i16toa(sonarAngle) +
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

func sonarAngleFromStick(ly int16) int16 {
	angle := (int32(ly) + 100) * 180 / 200
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return int16(angle)
}

func tryFlush(disp *oled.Device, lastFlushMs *int64, nowMs int64) {
	if disp.Busy() {
		if *lastFlushMs != 0 && nowMs-*lastFlushMs >= 100 {
			oled.AbortDMA()
		} else {
			return
		}
	}
	if nowMs-*lastFlushMs < flushIntervalMs {
		return
	}
	if disp.FlushAsync() {
		*lastFlushMs = nowMs
	}
}

// leftDrive：十字键 ↑↓ 油门、←→ 转向；该轴未按时回落左摇杆 LY/LX。
func leftDrive(pad *ps2.PlayStation) (throttle, turn int16) {
	if pad.Down(ps2.PSB_PAD_UP) {
		throttle = levelPct
	} else if pad.Down(ps2.PSB_PAD_DOWN) {
		throttle = -levelPct
	} else {
		ly := deadzone(-pad.GetStick(ps2.PSS_LY))
		throttle = control.Clamp100(int32(ly) * int32(levelPct) / 90)
	}
	if pad.Down(ps2.PSB_PAD_LEFT) {
		turn = -levelPct
	} else if pad.Down(ps2.PSB_PAD_RIGHT) {
		turn = levelPct
	} else {
		lx := deadzone(pad.GetStick(ps2.PSS_LX))
		turn = control.Clamp100(int32(lx) * int32(levelPct) / 90)
	}
	return
}

func deadzone(v int16) int16 {
	if v > -stickDeadzone && v < stickDeadzone {
		return 0
	}
	return v
}

func show(disp *oled.Device, a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
}

func itoa(v int) string {
	return textfmt.Itoa(v)
}

func i16toa(v int16) string {
	return itoa(int(v))
}
