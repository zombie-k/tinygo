// Command motor_bisect：从已通过的 motor 冒烟基线出发，每次只改一项，定位卡死原因。
//
// 用法：只改下面的 mode，重新 flash，观察「能否持续正反转 + LED 是否一直闪」。
// 判定：OK = 至少跑完 3 个完整 FWD/coast/REV 循环且 LED 持续心跳；
//
//	      FAIL = 启动后挂死 / LED 停 / 串口停在某一行 / 只抖不转。
//
//		mode 0  基线（已板测 OK）：1kHz、±50%、Sleep 心跳、无 OLED
//		mode 1  仅改频率 → 20kHz、仍 ±50%、Sleep、无 OLED
//		mode 2  仅改占空比 → 1kHz、±15%、Sleep、无 OLED
//		mode 3  仅改等待 → 1kHz、±50%、用 time.Now 忙等、无 OLED
//		mode 4  仅加 OLED → 1kHz、±50%、Sleep、每阶段 Flush
//		mode 5  组合（旧失败像）→ 20kHz、±15%、time.Now、OLED（对照）
//
//		tinygo flash -target=bluepill ./firmware/examples/motor_bisect
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
)

// ★ 每次只改这一行，然后重新烧录。
const mode = 5

func main() {
	pins := board.Akeman
	board.DisableJTAG()

	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
	machine.UART1.Configure(machine.UARTConfig{BaudRate: 115200})

	period := uint64(motor.PERIOD_1KHZ)
	speed := int16(50)
	useNow := false
	useOLED := false
	switch mode {
	case 0:
		// baseline
	case 1:
		period = uint64(motor.PERIOD_20KHZ)
	case 2:
		speed = 15
	case 3:
		useNow = true
	case 4:
		useOLED = true
	case 5:
		period = uint64(motor.PERIOD_20KHZ)
		speed = 15
		useNow = true
		useOLED = true
	default:
		put("bad mode")
		hang(led)
	}

	put("bisect mode=" + itoa(mode))
	put("period_ns=" + itoa(int(period)) + " speed=±" + itoa(int(speed)))
	if useNow {
		put("wait=time.Now")
	} else {
		put("wait=Sleep")
	}
	if useOLED {
		put("oled=on")
	} else {
		put("oled=off")
	}

	put("phase0 led-only 2s")
	for i := 0; i < 20; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}

	var disp *oled.Device
	if useOLED {
		oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
		i2c := machine.I2C1
		i2c.Configure(machine.I2CConfig{
			Frequency: 400_000,
			SCL:       pins.I2CSCL,
			SDA:       pins.I2CSDA,
		})
		time.Sleep(50 * time.Millisecond)
		disp = oled.New(i2c, 0x3C)
		disp.Init()
		show(disp, "bisect", "mode="+itoa(mode), "", "")
		put("oled init ok")
	}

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
		PeriodNs: period,
		Calib:    motor.Calib{},
	})
	m.Stop()
	put("tb6612 ready")

	n := 0
	for {
		n++
		put("cycle " + itoa(n) + " fwd")
		show(disp, "mode="+itoa(mode), "cycle="+itoa(n), "FWD", itoa(int(speed)))
		m.SetSpeed(speed, speed)
		wait(led, useNow, 10)

		put("coast")
		show(disp, "mode="+itoa(mode), "cycle="+itoa(n), "coast", "")
		m.Stop()
		wait(led, useNow, 5)

		put("rev")
		show(disp, "mode="+itoa(mode), "cycle="+itoa(n), "REV", itoa(int(-speed)))
		m.SetSpeed(-speed, -speed)
		wait(led, useNow, 10)

		put("coast")
		show(disp, "mode="+itoa(mode), "cycle="+itoa(n), "coast", "")
		m.Stop()
		wait(led, useNow, 5)
	}
}

func wait(led machine.Pin, useNow bool, tenths int) {
	if !useNow {
		for i := 0; i < tenths; i++ {
			led.Set(!led.Get())
			time.Sleep(100 * time.Millisecond)
		}
		return
	}
	// 与早期失败例程同类：用 time.Now 截止，而不是纯 Sleep 计数。
	deadline := time.Now().Add(time.Duration(tenths*100) * time.Millisecond)
	for time.Now().Before(deadline) {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
}

func show(disp *oled.Device, a, b, c, d string) {
	if disp == nil {
		return
	}
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
	disp.Flush()
}

func hang(led machine.Pin) {
	for {
		led.Set(!led.Get())
		time.Sleep(50 * time.Millisecond)
	}
}

func put(s string) {
	machine.UART1.Write([]byte(s))
	machine.UART1.Write([]byte("\r\n"))
}

func itoa(v int) string {
	if v == 0 {
		return "0"
	}
	neg := v < 0
	if neg {
		v = -v
	}
	var buf [12]byte
	i := len(buf)
	for v > 0 {
		i--
		buf[i] = byte('0' + v%10)
		v /= 10
	}
	if neg {
		i--
		buf[i] = '-'
	}
	return string(buf[i:])
}
