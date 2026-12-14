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
//	./scripts/flash.sh ./firmware/examples/ps2
//	tinygo build -target=bluepill -size short -o /tmp/ps2_example.elf ./firmware/examples/ps2
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/i2cbus"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exoled"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exps2"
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

	_, disp := exoled.InitI2C(pins.I2CSCL, pins.I2CSDA)
	exoled.Banner(disp, "PS2 test", "init OLED OK", "scan pad...", "")
	uart.Write([]byte("ps2: OLED OK; CLK=PA5 ATT=PA4 CMD=PA3 DAT=PA2\r\n"))

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

	// ---- 握手：最多约 10 次 ConfigGamepad ----
	cfgErr, connected := exps2.Connect(pad, 10, 400*time.Millisecond, true,
		func(try int) { exoled.Banner(disp, "PS2 scan", "try="+textfmt.Itoa(try), "ConfigGamepad", "") },
		func(try, errCode int) {
			uart.Write([]byte("ps2: config err=" + textfmt.Itoa(errCode) + " try=" + textfmt.Itoa(try) + "\r\n"))
		})

	if !connected {
		exoled.Banner(disp, "NO PAD", "cfg="+textfmt.Itoa(cfgErr), "check wiring", "ATT CMD DAT")
		uart.Write([]byte("ps2: no controller (cfg=" + textfmt.Itoa(cfgErr) + ")\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	exoled.Banner(disp, "PAD OK", typ, "polling...", "")
	uart.Write([]byte("ps2: connected type=" + typ + "\r\n"))

	failStreak := 0
	n := 0
	for {
		ok := pad.ReadGamepad(false, 0)
		n++

		if !ok {
			failStreak++
			exoled.Show(disp, "READ FAIL", "fail="+textfmt.Itoa(failStreak), "reconfig?", "n="+textfmt.Itoa(n))
			exoled.FlushWait(disp)
			uart.Write([]byte("ps2: read fail streak=" + textfmt.Itoa(failStreak) + "\r\n"))
			led.Low()
			if failStreak >= 8 {
				exoled.Banner(disp, "RECONFIG", "ConfigGamepad", "", "")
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
		l2 := "L " + textfmt.Itoa(int(lx)) + " " + textfmt.Itoa(int(ly))
		l3 := "R " + textfmt.Itoa(int(rx)) + " " + textfmt.Itoa(int(ry))

		exoled.Show(disp, l0, l1, l2, l3)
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
				"ps2 ok n=" + textfmt.Itoa(n) +
					" btn=" + btns +
					" L=" + textfmt.Itoa(int(lx)) + "," + textfmt.Itoa(int(ly)) +
					" R=" + textfmt.Itoa(int(rx)) + "," + textfmt.Itoa(int(ry)) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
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
