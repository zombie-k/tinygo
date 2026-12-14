// Command servo_ps2：用 PS2 手柄实机控制转向舵机与声呐云台。
//
// 映射（与 manual_ps2 / motor / sonar 示例统一）：
//
//	LX → 转向 ch0（TurnPulseNs）
//	RY → 声呐云台 ch15（角度 0..180，中位 90°）
//	○ / START → 两路回中
//
// 接线（PCB V2 / AkeMan）：
//
//	PS2: CLK=PA5 SEL=PA4 CMD=PA3 DAT=PA2（DAT 上拉）
//	PCA9685: I2C1 PB6/PB7 @ 0x40，50Hz；ch0 转向、ch15 云台
//	OLED（可选状态）: 同总线 0x3C
//	UART1 115200，LED=PC13
//
// 安全：首次运行架起车轮、确认连杆/机械端点；舵机 5V 独立供电并共地。
// 本示例不驱动电机。
//
//	tinygo build -target=bluepill -size short -o /tmp/servo_ps2.elf ./firmware/examples/servo_ps2
//	tinygo flash -target=bluepill ./firmware/examples/servo_ps2
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exoled"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exps2"
	"github.com/zombie-k/tinygo/firmware/examples/internal/hostlink"
	"github.com/zombie-k/tinygo/pkg/textfmt"
	"tinygo.org/x/drivers/pca9685"
)

const (
	STEERING_CHANNEL uint8 = 0
	SONAR_CHANNEL    uint8 = 15
	stickDeadzone    int16 = 8 // 小于此绝对值视为 0，减少 I2C 抖动写
)

// 与 AkeMan config.Servo 一致的安全端点，避免 SetFromStick 全行程顶死。
var steerCfg = control.ServoConfig{
	//MinPulseNs: 1_166_666,
	MinPulseNs: 500_000,
	MidPulseNs: 1_500_000,
	MaxPulseNs: 2_500_000,
	//MaxPulseNs: 1_833_333,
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
		uart.Write([]byte("servo_ps2: DWT failed; PS2 timing unreliable\r\n"))
	}

	i2c, disp := exoled.InitI2C(pins.I2CSCL, pins.I2CSDA)

	pca := pca9685.New(i2c, 0x40)
	pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	ctrl := servo.New(&pca)

	// 上电先回中，再握手手柄。
	applySteer(ctrl, 0)
	applySonar(ctrl, 90)
	exoled.Banner(disp, "servo_ps2", "center OK", "scan pad...", "")
	uart.Write([]byte("servo_ps2: PCA9685 OK; LX=steer RY=sonar; O/START=center\r\n"))

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	cfgErr, connected := exps2.Connect(pad, 10, 400*time.Millisecond, true,
		func(try int) { exoled.Banner(disp, "PS2 scan", "try="+textfmt.Itoa(try), "ConfigGamepad", "") },
		func(try, errCode int) {
			uart.Write([]byte("servo_ps2: config err=" + textfmt.Itoa(errCode) + " try=" + textfmt.Itoa(try) + "\r\n"))
		})
	if !connected {
		exoled.Banner(disp, "NO PAD", "cfg="+textfmt.Itoa(cfgErr), "check wiring", "ATT CMD DAT")
		uart.Write([]byte("servo_ps2: no controller (cfg=" + textfmt.Itoa(cfgErr) + ")\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	exoled.Banner(disp, "PAD OK", typ, "LX steer", "RY sonar")
	uart.Write([]byte("servo_ps2: connected type=" + typ + "; LX=steer RY=sonar\r\n"))

	var (
		lastSteerPulse int32 = -1
		lastSonarAngle int16 = -1
		failStreak     int
		n              int
	)

	for {
		ok := pad.ReadGamepad(false, 0)
		n++
		if !ok {
			failStreak++
			exoled.Show(disp, "READ FAIL", "fail="+textfmt.Itoa(failStreak), "hold last", "")
			exoled.FlushWait(disp)
			if failStreak >= 8 {
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("servo_ps2: reconfig OK\r\n"))
				}
			}
			time.Sleep(50 * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		nowMs := time.Now().UnixMilli()
		hostlink.Poll(uart, nowMs)

		lx := exps2.Deadzone(pad.GetStick(ps2.PSS_LX), stickDeadzone)
		ry := exps2.Deadzone(pad.GetStick(ps2.PSS_RY), stickDeadzone)

		if pad.Pressed(ps2.PSB_CIRCLE) || pad.Pressed(ps2.PSB_START) {
			lx, ry = 0, 0
			uart.Write([]byte("servo_ps2: center\r\n"))
		}

		pulse := control.TurnPulseNs(lx, steerCfg)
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

		if pulse != lastSteerPulse {
			ctrl.SetPulse(STEERING_CHANNEL, pulse)
			lastSteerPulse = pulse
		}
		if sonarAngle != lastSonarAngle {
			ctrl.SetAngle(SONAR_CHANNEL, int(sonarAngle))
			lastSonarAngle = sonarAngle
		}

		l0 := "OK " + typ
		if len(l0) > 21 {
			l0 = l0[:21]
		}
		l1 := "LX=" + textfmt.Itoa(int(lx)) + " us=" + textfmt.Itoa(int(pulse/1000))
		l2 := "RY=" + textfmt.Itoa(int(ry)) + " ang=" + textfmt.Itoa(int(sonarAngle))
		l3 := "O/ST center"
		exoled.Show(disp, l0, l1, l2, l3)
		if !disp.FlushAsync() {
			disp.WaitIdle()
			_ = disp.FlushAsync()
		}
		disp.WaitIdle()
		hostlink.SendReport(uart, nowMs, hostlink.Report{
			PS2OK:      failStreak == 0,
			Turn:       int8(lx),
			DistanceMM: 0xFFFF,
		})

		if n%100 == 0 {
			uart.Write([]byte(
				"servo_ps2 n=" + textfmt.Itoa(n) +
					" LX=" + textfmt.Itoa(int(lx)) + " us=" + textfmt.Itoa(int(pulse/1000)) +
					" RY=" + textfmt.Itoa(int(ry)) + " ang=" + textfmt.Itoa(int(sonarAngle)) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}

func applySteer(ctrl *servo.Controller, turn int16) {
	ctrl.SetPulse(STEERING_CHANNEL, control.TurnPulseNs(turn, steerCfg))
}

func applySonar(ctrl *servo.Controller, angle int16) {
	ctrl.SetAngle(SONAR_CHANNEL, int(angle))
}
