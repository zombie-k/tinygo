// Command motor 是 TB6612FNG 双电机驱动的实机示例。
//
// 接线（PCB V2）：PWMA/PWMB=PB8/PB9（TIM4，20kHz），AIN1/AIN2=PB15/PB14，
// BIN1/BIN2=PB13/PB12；STBY 默认硬件上拉（HasSTBY=false）。
//
// 安全：本示例会直接驱动电机！首次运行必须把车轮架离地面。
//
// 若“启动约 2s 就挂”：
//   - LED 反复从头闪 / 串口反复打印 boot → 多半是电机启动把 3.3V 拉垮复位
//     （电池内阻大、逻辑与电机共地不良、USB 单独供电 MCU）。改用电池+共地，
//     并看本例软启动是否还能复现。
//   - LED 停在某一亮/灭、串口停在某一行 → 软件卡住（常见是 OLED I2C DMA）；
//     本例心跳会在 sleep 中翻转 LED；驱动 WaitIdle 超时会 AbortDMA。
//
// 构建/烧录：
//
//	tinygo flash -target=bluepill ./firmware/examples/motor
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

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
	demo.InitUART()
	demo.WriteLine("[motor] boot; LIFT WHEELS")
	demo.WriteLine("[motor] soft-start; LED blinks during wait")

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
		Calib:    motor.Calib{}, // 标定见 motor_calib / docs/motor-calibration.md
	})
	m.Stop()
	demo.WriteLine("[motor] TB6612 OK")

	// OLED 可选：没有屏也能跑；有屏则显示阶段。电机噪声下 Flush 可能失败，忽略即可。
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
	show(disp, "motor test", "lift wheels", "soft start", "")
	demo.WriteLine("[motor] OLED init done (ignore if no panel)")

	// 上电先空转等待，观察是否未开电机就复位（若会，是供电/调试器问题）。
	demo.WriteLine("[motor] idle 1s")
	waitBlink(led, 1000)

	n := 0
	for {
		n++
		demo.WriteKV("[motor] cycle", n)

		// 软启动：短脉冲、低速，降低启动电流尖峰。
		for _, speed := range []int16{10, 20, 30} {
			phase(disp, led, m, "FWD", speed, speed, 600)
		}

		phaseStop(disp, led, m, "coast", 500)

		phase(disp, led, m, "REV", -25, -25, 800)

		demo.WriteLine("[motor] brake")
		show(disp, "BRAKE", "", "", "")
		m.Brake()
		waitBlink(led, 500)
		m.Stop()
		waitBlink(led, 400)
	}
}

func phase(disp *oled.Device, led machine.Pin, m *motor.TB6612, name string, left, right int16, ms int) {
	demo.WriteLine("[motor] " + name + " L=" + i16toa(left) + " R=" + i16toa(right) + " begin")
	show(disp, name, "L="+i16toa(left), "R="+i16toa(right), "run")
	m.SetSpeed(left, right)
	demo.WriteLine("[motor] " + name + " SetSpeed OK")
	waitBlink(led, ms)
	m.Stop()
	demo.WriteLine("[motor] " + name + " end")
}

func phaseStop(disp *oled.Device, led machine.Pin, m *motor.TB6612, name string, ms int) {
	demo.WriteLine("[motor] " + name)
	show(disp, name, "stop", "", "")
	m.Stop()
	waitBlink(led, ms)
}

// waitBlink：等待期间翻转 LED。若“挂住”时灯还在闪→卡在别处；灯停且串口
// 又从 boot 重打→MCU 复位（供电跌落）。
func waitBlink(led machine.Pin, ms int) {
	deadline := time.Now().Add(time.Duration(ms) * time.Millisecond)
	for time.Now().Before(deadline) {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	led.Low()
}

func show(disp *oled.Device, a, b, c, d string) {
	if disp == nil {
		return
	}
	if disp.Busy() {
		oled.AbortDMA()
	}
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
	disp.Flush()
}

func i16toa(v int16) string {
	return textfmt.Itoa(int(v))
}
