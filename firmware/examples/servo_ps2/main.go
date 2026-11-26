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
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/driver/servo"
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

	pca := pca9685.New(i2c, 0x40)
	pca.Configure(pca9685.PWMConfig{Period: servo.PERIOD_NS})
	ctrl := servo.New(&pca)

	// 上电先回中，再握手手柄。
	applySteer(ctrl, 0)
	applySonar(ctrl, 90)
	show(disp, "servo_ps2", "center OK", "scan pad...", "")
	disp.Flush()
	uart.Write([]byte("servo_ps2: PCA9685 OK; LX=steer RY=sonar; O/START=center\r\n"))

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
		uart.Write([]byte("servo_ps2: config err=" + itoa(cfgErr) + " try=" + itoa(try) + "\r\n"))
		time.Sleep(400 * time.Millisecond)
	}
	if !connected {
		show(disp, "NO PAD", "cfg="+itoa(cfgErr), "check wiring", "ATT CMD DAT")
		disp.Flush()
		uart.Write([]byte("servo_ps2: no controller (cfg=" + itoa(cfgErr) + ")\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	show(disp, "PAD OK", typ, "LX steer", "RY sonar")
	disp.Flush()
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
			show(disp, "READ FAIL", "fail="+itoa(failStreak), "hold last", "")
			_ = disp.FlushAsync()
			disp.WaitIdle()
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

		lx := deadzone(pad.GetStick(ps2.PSS_LX))
		ry := deadzone(pad.GetStick(ps2.PSS_RY))

		if pad.Pressed(ps2.PSB_CIRCLE) || pad.Pressed(ps2.PSB_START) {
			lx, ry = 0, 0
			uart.Write([]byte("servo_ps2: center\r\n"))
		}

		pulse := control.TurnPulseNs(lx, steerCfg)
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
		l1 := "LX=" + i16toa(lx) + " us=" + itoa(int(pulse/1000))
		l2 := "RY=" + i16toa(ry) + " ang=" + i16toa(sonarAngle)
		l3 := "O/ST center"
		show(disp, l0, l1, l2, l3)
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
				"servo_ps2 n=" + itoa(n) +
					" LX=" + i16toa(lx) + " us=" + itoa(int(pulse/1000)) +
					" RY=" + i16toa(ry) + " ang=" + i16toa(sonarAngle) +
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

// sonarAngleFromStick：摇杆 [-100,100] → [0,180]，0→90°（示例用 RY）。
func sonarAngleFromStick(v int16) int16 {
	angle := (int32(v) + 100) * 180 / 200
	if angle < 0 {
		angle = 0
	} else if angle > 180 {
		angle = 180
	}
	return int16(angle)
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
