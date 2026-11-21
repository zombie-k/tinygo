// PS2 手柄板级测试：连接 / 读包 / 按键 / 摇杆；调试信息走 oleddma。
//
// 接线（与 AkeMan 一致）：
//
//	PS2: CLK=PA5 ATT/SEL=PA4 CMD=PA3 DAT=PA2
//	OLED SSD1306: I2C1 PB6/PB7 @ 0x3C
//	UART1 115200，LED=PC13
//
//	./examples/ps2/flash.sh
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/pkg/i2cbus"
	"github.com/zombie-k/tinygo/pkg/oleddma"
	"github.com/zombie-k/tinygo/pkg/remote"
)

func main() {
	time.Sleep(200 * time.Millisecond)

	uart := machine.UART1
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := machine.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})

	i2c := machine.I2C1
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	oled := oleddma.New(i2c, 0x3C)
	oled.Init()
	show(oled, "PS2 test", "init OLED OK", "scan pad...", "")
	uart.Write([]byte("ps2: OLED OK; CLK=PA5 ATT=PA4 CMD=PA3 DAT=PA2\r\n"))

	clk := machine.PA5
	att := machine.PA4
	cmd := machine.PA3
	dat := machine.PA2
	ps2 := remote.NewPlayStation(clk, att, cmd, dat)

	// ---- 握手：最多约 10 次 ConfigGamepad ----
	connected := false
	var cfgErr int
	for try := 0; try < 10; try++ {
		show(oled, "PS2 scan", "try="+itoa(try), "ConfigGamepad", "")
		oled.Flush()
		cfgErr = ps2.ConfigGamepad(false, true) // 与车上一致：无压力，开震动映射
		if cfgErr == 0 {
			connected = true
			break
		}
		uart.Write([]byte("ps2: config err=" + itoa(cfgErr) + " try=" + itoa(try) + "\r\n"))
		time.Sleep(400 * time.Millisecond)
	}

	if !connected {
		show(oled, "NO PAD", "cfg="+itoa(cfgErr), "check wiring", "ATT CMD DAT")
		oled.Flush()
		uart.Write([]byte("ps2: no controller (cfg=" + itoa(cfgErr) + ")\r\n"))
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := ps2.GetControllerType()
	show(oled, "PAD OK", typ, "polling...", "")
	oled.Flush()
	uart.Write([]byte("ps2: connected type=" + typ + "\r\n"))

	failStreak := 0
	n := 0
	for {
		ok := ps2.ReadGamepad(false, 0)
		n++

		if !ok {
			failStreak++
			show(oled, "READ FAIL", "fail="+itoa(failStreak), "reconfig?", "n="+itoa(n))
			_ = oled.FlushAsync()
			oled.WaitIdle()
			uart.Write([]byte("ps2: read fail streak=" + itoa(failStreak) + "\r\n"))
			led.Low()
			if failStreak >= 8 {
				// 连续失败：再试一次配置
				show(oled, "RECONFIG", "ConfigGamepad", "", "")
				oled.Flush()
				if ps2.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("ps2: reconfig OK\r\n"))
				}
			}
			time.Sleep(50 * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		lx := ps2.GetStick(remote.PSS_LX)
		ly := ps2.GetStick(remote.PSS_LY)
		rx := ps2.GetStick(remote.PSS_RX)
		ry := ps2.GetStick(remote.PSS_RY)
		btns := buttonSummary(ps2)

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

		show(oled, l0, l1, l2, l3)
		// 显示低优先：可被后续扩展的控制路径抢占
		if !oled.FlushAsync() {
			oled.WaitIdle()
			_ = oled.FlushAsync()
		}
		oled.WaitIdle()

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

func show(oled *oleddma.Device, a, b, c, d string) {
	oled.Clear()
	oled.ShowLine(0, a)
	oled.ShowLine(1, b)
	oled.ShowLine(2, c)
	oled.ShowLine(3, d)
}

func buttonSummary(ps2 *remote.PlayStation) string {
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
	add(ps2.Button(remote.PSB_SELECT), "SE")
	add(ps2.Button(remote.PSB_START), "ST")
	add(ps2.Button(remote.PSB_PAD_UP), "U")
	add(ps2.Button(remote.PSB_PAD_DOWN), "D")
	add(ps2.Button(remote.PSB_PAD_LEFT), "L")
	add(ps2.Button(remote.PSB_PAD_RIGHT), "R")
	add(ps2.Button(remote.PSB_TRIANGLE), "^")
	add(ps2.Button(remote.PSB_CROSS), "X")
	add(ps2.Button(remote.PSB_SQUARE), "[]")
	add(ps2.Button(remote.PSB_CIRCLE), "O")
	add(ps2.Button(remote.PSB_L1), "L1")
	add(ps2.Button(remote.PSB_L2), "L2")
	add(ps2.Button(remote.PSB_R1), "R1")
	add(ps2.Button(remote.PSB_R2), "R2")
	add(ps2.ButtonPressed(remote.PSB_L3), "L3!")
	add(ps2.ButtonPressed(remote.PSB_R3), "R3!")
	return s
}

func itoa(v int) string {
	if v == 0 {
		return "0"
	}
	neg := v < 0
	if neg {
		v = -v
	}
	var b [12]byte
	i := len(b)
	for v > 0 {
		i--
		b[i] = byte('0' + v%10)
		v /= 10
	}
	if neg {
		i--
		b[i] = '-'
	}
	return string(b[i:])
}

func i16toa(v int16) string {
	return itoa(int(v))
}
