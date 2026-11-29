// Command motor_calib：TB6612 电机极性 / 死区实车标定例程。
//
// 对照 docs/motor-calibration.md：只改本文件顶部的 calib（或整车
// config.go 的 motorCalib），不要改混控符号。
//
// 安全：必须架起车轮！会真实驱动电机。
//
// 阶段（循环）：
//
//  1. 仅左轮 +30 → 面对车头应前进；反了改 InvertLeft
//  2. 仅右轮 +30 → 应前进；反了改 InvertRight
//  3. 双轮 +40 / -40 → 核对同向
//  4. 左指令 (40,0) / 右指令 (0,40) → 动错边则 SwapLR=true
//  5. 低速 1/2/3/5/8 → 记下刚好停转的最小值作 Deadzone
//
// 改完 calib 后重新烧录本例确认，再写入 akeman/arcade 的 motorCalib。
//
//	tinygo flash -target=bluepill ./firmware/examples/motor_calib
//	./scripts/flash.sh ./firmware/examples/motor_calib
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// 标定结果写在这里；默认全 false。确认无误后复制到
// firmware/app/akeman/config.go 或 firmware/app/arcade/config.go 的 motorCalib。
var calib = motor.Calib{
	InvertLeft:  false, // 左轮正转却后退 → true
	InvertRight: false, // 右轮正转却后退 → true
	SwapLR:      false, // 指令左却动右 → true（先于 Invert 判断）
	Deadzone:    0,     // 小油门仍爬行 → 3～8
}

const testSpeed int16 = 30

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	time.Sleep(200 * time.Millisecond)

	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
	demo.InitUART()

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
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
		HasSTBY:  false,              // PCB V2 STBY 硬件上拉
		PeriodNs: motor.PERIOD_20KHZ, // 需 TinyGo 节拍补丁（TIM4→TIM1）
		Calib:    calib,
	})
	m.Stop()

	banner(disp, "MOTOR CALIB", "LIFT WHEELS!", "edit calib@", "top of main.go")
	demo.WriteLine("[motor_calib] LIFT WHEELS — TB6612 polarity/deadzone")
	printCalib()
	countdown(disp, led, 5)
	m.Stop()

	for {
		// 1) 左轮单独正转
		runPhase(disp, led, m, "1 L-only +", testSpeed, 0,
			"L should FWD", "else InvertLeft", 2500)

		// 2) 右轮单独正转
		runPhase(disp, led, m, "2 R-only +", 0, testSpeed,
			"R should FWD", "else InvertRight", 2500)

		// 3) 双轮同向
		runPhase(disp, led, m, "3 both FWD", 40, 40,
			"both FWD", "check Invert*", 2000)
		runPhase(disp, led, m, "3 both REV", -40, -40,
			"both REV", "same as FWD?", 2000)

		// 4) Swap 检测：指令左应只动左
		runPhase(disp, led, m, "4 cmd L", 40, 0,
			"only LEFT moves", "else SwapLR", 2500)
		runPhase(disp, led, m, "4 cmd R", 0, 40,
			"only RIGHT moves", "else SwapLR", 2500)

		// 5) 死区爬行
		for _, s := range []int16{1, 2, 3, 5, 8} {
			runPhase(disp, led, m, "5 crawl", s, s,
				"speed="+itoa(int(s)), "note min crawl", 1800)
		}

		m.Stop()
		banner(disp, "PASS DONE", "copy calib to", "akeman/arcade", "config.go")
		demo.WriteLine("[motor_calib] cycle done — reflash after editing calib")
		printCalib()
		demo.WriteLine("var motorCalib = motor.Calib{")
		demo.WriteLine("  InvertLeft:  " + boolStr(calib.InvertLeft) + ",")
		demo.WriteLine("  InvertRight: " + boolStr(calib.InvertRight) + ",")
		demo.WriteLine("  SwapLR:      " + boolStr(calib.SwapLR) + ",")
		demo.WriteLine("  Deadzone:    " + itoa(int(calib.Deadzone)) + ",")
		demo.WriteLine("}")
		time.Sleep(4 * time.Second)
	}
}

func runPhase(disp *oled.Device, led machine.Pin, m *motor.TB6612, title string, left, right int16, hint1, hint2 string, ms int) {
	banner(disp, title, "L="+i16toa(left)+" R="+i16toa(right), hint1, hint2)
	demo.WriteLine("[motor_calib] " + title + " L=" + i16toa(left) + " R=" + i16toa(right) + " | " + hint1)
	led.High()
	m.SetSpeed(left, right)
	time.Sleep(time.Duration(ms) * time.Millisecond)
	m.Stop()
	led.Low()
	time.Sleep(400 * time.Millisecond)
}

func countdown(disp *oled.Device, led machine.Pin, sec int) {
	for i := sec; i > 0; i-- {
		banner(disp, "START IN", itoa(i)+" s", "LIFT WHEELS", "STBY=hw pullup")
		demo.WriteKV("[motor_calib] start in", i)
		led.Set(!led.Get())
		time.Sleep(time.Second)
	}
}

func printCalib() {
	demo.WriteLine("[motor_calib] Calib InvertL=" + boolStr(calib.InvertLeft) +
		" InvertR=" + boolStr(calib.InvertRight) +
		" SwapLR=" + boolStr(calib.SwapLR) +
		" Deadzone=" + itoa(int(calib.Deadzone)))
}

func banner(disp *oled.Device, a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
	disp.Flush()
}

func itoa(v int) string { return textfmt.Itoa(v) }

func i16toa(v int16) string { return itoa(int(v)) }

func boolStr(v bool) string {
	if v {
		return "true"
	}
	return "false"
}
