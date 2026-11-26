// Command sonar：HC-SR04 测距 + PS2 控云台 + OLED 状态。
//
// 映射（与 manual_ps2 / servo_ps2 统一）：
//
//	RY  云台角度 0..180°（中位 90°）
//	○ / START  云台回中
//
// 接线（PCB V2 / AkeMan）：
//
//	超声: Trig=PB10、Echo=PB11；需 DWT
//	云台: PCA9685 I2C1 PB6/PB7 @ 0x40，ch15（与 servo_ps2 一致）
//	PS2:  CLK/SEL/CMD/DAT=PA5/PA4/PA3/PA2（DAT 上拉）
//	OLED: 同总线 0x3C
//
// 测距用非阻塞 Trigger/TryRead（≥60ms 间隔）；显示 FlushAsync，不 WaitIdle。
// 本例不驱动电机/转向舵机。舵机 5V 独立供电并共地。
//
//	tinygo flash -target=bluepill ./firmware/examples/sonar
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
	"github.com/zombie-k/tinygo/firmware/driver/sonar"
	"github.com/zombie-k/tinygo/firmware/examples/internal/hostlink"
	"github.com/zombie-k/tinygo/pkg/textfmt"
	"tinygo.org/x/drivers/pca9685"
)

const (
	SONAR_CHANNEL    uint8 = 15 // 与 servo_ps2 一致（板级接线 ch15）
	stickDeadzone    int16 = 8
	flushIntervalMs  int64 = 50
	sonarIntervalMs  int64 = 60 // 模块建议触发间隔 ≥60ms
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
		uart.Write([]byte("sonar: DWT failed; ranging/PS2 timing unreliable\r\n"))
	}

	sonar.Register(pins.Trig, pins.Echo)
	sonar.EnableIRQ()
	sonar.Trigger()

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
	applySonar(ctrl, control.SONAR_CENTER_DEG)

	show(disp, "SONAR+PS2", "center OK", "scan pad...", "")
	disp.Flush()
	uart.Write([]byte("sonar: HC-SR04+PCA9685 OK; RY=pan O/START=center\r\n"))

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
		uart.Write([]byte("sonar: config err=" + itoa(cfgErr) + " try=" + itoa(try) + "\r\n"))
		time.Sleep(400 * time.Millisecond)
	}
	if !connected {
		show(disp, "NO PAD", "cfg="+itoa(cfgErr), "ranging only", "check ATT/DAT")
		disp.Flush()
		uart.Write([]byte("sonar: no pad; ranging-only loop\r\n"))
		rangingOnly(led, uart, disp, ctrl)
		return
	}

	typ := pad.GetControllerType()
	show(disp, "PAD OK", typ, "RY pan", "O/ST center")
	disp.Flush()
	uart.Write([]byte("sonar: connected type=" + typ + "; RY=pan\r\n"))

	var (
		lastAngle    int16 = -1
		lastFlushMs  int64
		lastSonarMs  int64
		lastMm       int32 = -1
		failStreak   int
		n            int
	)

	for {
		nowMs := time.Now().UnixMilli()
		ok := pad.ReadGamepad(false, 0)
		n++
		if !ok {
			failStreak++
			show(disp, "READ FAIL", "fail="+itoa(failStreak), distLine(lastMm), "hold angle")
			tryFlush(disp, &lastFlushMs, nowMs)
			led.Set(!led.Get())
			if failStreak >= 8 {
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("sonar: reconfig OK\r\n"))
				}
			}
			serviceSonar(&lastSonarMs, &lastMm, nowMs)
			time.Sleep(50 * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		hostlink.Poll(uart, nowMs)
		ry := deadzone(pad.GetStick(ps2.PSS_RY))
		if pad.Pressed(ps2.PSB_CIRCLE) || pad.Pressed(ps2.PSB_START) {
			ry = 0
			uart.Write([]byte("sonar: center\r\n"))
		}
		angle := sonarAngleFromStick(ry)
		if ang, ok := hostlink.State.SonarAngleSet(); ok {
			angle = int16(ang)
		}
		if angle != lastAngle {
			applySonar(ctrl, angle)
			lastAngle = angle
		}

		serviceSonar(&lastSonarMs, &lastMm, nowMs)

		show(disp, "OK "+typ,
			"RY="+i16toa(ry)+" ang="+i16toa(angle),
			distLine(lastMm),
			"O/ST center")
		tryFlush(disp, &lastFlushMs, nowMs)
		dist := uint16(0xFFFF)
		if lastMm >= 0 && lastMm <= 0xFFFF {
			dist = uint16(lastMm)
		}
		hostlink.SendReport(uart, nowMs, hostlink.Report{
			PS2OK:      failStreak == 0,
			Turn:       int8(angle - 90),
			DistanceMM: dist,
		})

		if n%25 == 0 {
			uart.Write([]byte(
				"sonar n=" + itoa(n) +
					" RY=" + i16toa(ry) + " ang=" + i16toa(angle) +
					" " + distLine(lastMm) + "\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}

// rangingOnly：无手柄时仍测距+OLED，云台保持中位。
func rangingOnly(led machine.Pin, uart *machine.UART, disp *oled.Device, ctrl *servo.Controller) {
	applySonar(ctrl, control.SONAR_CENTER_DEG)
	var (
		lastFlushMs int64
		lastSonarMs int64
		lastMm      int32 = -1
		n           int
	)
	for {
		nowMs := time.Now().UnixMilli()
		n++
		led.Set(!led.Get())
		hostlink.Poll(uart, nowMs)
		if ang, ok := hostlink.State.SonarAngleSet(); ok {
			applySonar(ctrl, int16(ang))
		}
		serviceSonar(&lastSonarMs, &lastMm, nowMs)
		show(disp, "NO PAD", "ang=90", distLine(lastMm), "plug PS2")
		tryFlush(disp, &lastFlushMs, nowMs)
		dist := uint16(0xFFFF)
		if lastMm >= 0 && lastMm <= 0xFFFF {
			dist = uint16(lastMm)
		}
		hostlink.SendReport(uart, nowMs, hostlink.Report{DistanceMM: dist})
		if n%20 == 0 {
			uart.Write([]byte("sonar ranging-only " + distLine(lastMm) + "\r\n"))
		}
		time.Sleep(50 * time.Millisecond)
	}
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

func distLine(mm int32) string {
	if mm < 0 {
		return "mm=----"
	}
	return "mm=" + itoa(int(mm))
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
