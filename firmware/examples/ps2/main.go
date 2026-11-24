// PS2 手柄板级测试：连接 / 读包 / 按键 / 摇杆；调试信息走 OLED。
//
// 接线（与 AkeMan 一致）：
//
//	PS2: CLK=PA5 ATT/SEL=PA4 CMD=PA3 DAT=PA2（DAT 上拉）
//	OLED SSD1306: I2C1 PB6/PB7 @ 0x3C
//	UART1 115200，LED=PC13
//
// 流程对齐已板测示例：最多 10 次 ConfigGamepad（开震动映射）；
// 轮询 ReadGamepad，连续失败会 RECONFIG；显示低优先（FlushAsync），
// 偶发 RunControl 演示控制可抢占显示。
//
//	./firmware/examples/ps2/flash.sh
//	tinygo build -target=bluepill -size short -o /tmp/ps2_example.elf ./firmware/examples/ps2
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/drivers/i2cbus"
	"github.com/zombie-k/tinygo/firmware/drivers/oled"
	"github.com/zombie-k/tinygo/firmware/drivers/ps2"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	if !dwt.Enable() {
		uart.Write([]byte("ps2: DWT failed; timing unreliable\r\n"))
	}

	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	disp := oled.New(i2c, 0x3C)
	disp.Init()
	show(disp, "PS2 test", "init OLED OK", "scan pad...", "")
	disp.Flush()
	uart.Write([]byte("ps2: OLED OK; CLK=PA5 ATT=PA4 CMD=PA3 DAT=PA2\r\n"))

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

	// ---- 握手：最多约 10 次 ConfigGamepad ----
	connected := false
	var cfgErr int
	for try := 0; try < 10; try++ {
		show(disp, "PS2 scan", "try="+itoa(try), "ConfigGamepad", "")
		disp.Flush()
		cfgErr = pad.ConfigGamepad(false, true) // 与车上一致：无压力，开震动映射
		if cfgErr == 0 {
			connected = true
			break
		}
		uart.Write([]byte("ps2: config err=" + itoa(cfgErr) + " try=" + itoa(try) + "\r\n"))
		time.Sleep(400 * time.Millisecond)
	}

	if !connected {
		show(disp, "NO PAD", "cfg="+itoa(cfgErr), "check wiring", "ATT CMD DAT")
		disp.Flush()
		uart.Write([]byte("ps2: no controller (cfg=" + itoa(cfgErr) + ")\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	show(disp, "PAD OK", typ, "polling...", "")
	disp.Flush()
	uart.Write([]byte("ps2: connected type=" + typ + "\r\n"))

	failStreak := 0
	n := 0
	for {
		ok := pad.ReadGamepad(false, 0)
		n++

		if !ok {
			failStreak++
			show(disp, "READ FAIL", "fail="+itoa(failStreak), "reconfig?", "n="+itoa(n))
			_ = disp.FlushAsync()
			disp.WaitIdle()
			uart.Write([]byte("ps2: read fail streak=" + itoa(failStreak) + "\r\n"))
			led.Low()
			if failStreak >= 8 {
				show(disp, "RECONFIG", "ConfigGamepad", "", "")
				disp.Flush()
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("ps2: reconfig OK\r\n"))
				}
			}
			time.Sleep(50 * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		lx := pad.GetStick(ps2.PSS_LX)
		ly := pad.GetStick(ps2.PSS_LY)
		rx := pad.GetStick(ps2.PSS_RX)
		ry := pad.GetStick(ps2.PSS_RY)
		btns := buttonSummary(pad)

		l0 := "OK " + typ
		if len(l0) > 21 {
			l0 = l0[:21]
		}
		l1 := btns
		if l1 == "" {
			l1 = "(no key)"
		}
		l2 := "L " + i16toa(lx) + " " + i16toa(ly)
		l3 := "R " + i16toa(rx) + " " + i16toa(ry)

		show(disp, l0, l1, l2, l3)
		// 显示低优先：可被控制路径抢占
		if !disp.FlushAsync() {
			disp.WaitIdle()
			_ = disp.FlushAsync()
		}
		disp.WaitIdle()

		// 偶发演示：控制优先不会长期堵死显示
		if n%32 == 0 {
			i2cbus.RunControl(func() {
				time.Sleep(50 * time.Microsecond)
			})
		}

		if n%10 == 0 {
			uart.Write([]byte(
				"ps2 ok n=" + itoa(n) +
					" btn=" + btns +
					" L=" + i16toa(lx) + "," + i16toa(ly) +
					" R=" + i16toa(rx) + "," + i16toa(ry) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}

func show(disp *oled.Device, a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
}

func buttonSummary(pad *ps2.PlayStation) string {
	// 短标签，适配 128px / 6px 字宽约 21 字符
	var s string
	add := func(on bool, name string) {
		if !on {
			return
		}
		if s != "" {
			s += " "
		}
		s += name
		if len(s) > 20 {
			s = s[:20]
		}
	}
	add(pad.Down(ps2.PSB_SELECT), "SE")
	add(pad.Down(ps2.PSB_START), "ST")
	add(pad.Down(ps2.PSB_PAD_UP), "U")
	add(pad.Down(ps2.PSB_PAD_DOWN), "D")
	add(pad.Down(ps2.PSB_PAD_LEFT), "L")
	add(pad.Down(ps2.PSB_PAD_RIGHT), "R")
	add(pad.Down(ps2.PSB_TRIANGLE), "^")
	add(pad.Down(ps2.PSB_CROSS), "X")
	add(pad.Down(ps2.PSB_SQUARE), "[]")
	add(pad.Down(ps2.PSB_CIRCLE), "O")
	add(pad.Down(ps2.PSB_L1), "L1")
	add(pad.Down(ps2.PSB_L2), "L2")
	add(pad.Down(ps2.PSB_R1), "R1")
	add(pad.Down(ps2.PSB_R2), "R2")
	add(pad.Pressed(ps2.PSB_L3), "L3!")
	add(pad.Pressed(ps2.PSB_R3), "R3!")
	return s
}

func itoa(v int) string {
	return textfmt.Itoa(v)
}

func i16toa(v int16) string {
	return itoa(int(v))
}
