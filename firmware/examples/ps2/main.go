// Command ps2 是 PS2 手柄（接收器四线串行）+ OLED 状态显示的实机示例。
//
// 接线（PCB V2）：
//
//	PS2 CLK/ATT/CMD/DAT = PA5/PA4/PA3/PA2（DAT 上拉）
//	OLED SSD1306        = I2C1 PB6/PB7，0x3C
//	UART1 115200、LED=PC13
//
// 流程参考实机验证过的 PS2X：先做最多 10 次 ConfigGamepad（开震动映射），
// 轮询使用带重试/重配的 ReadGamepad；坏包不会伪造按键。显示只用于调试，
// 低优先级；UART 同时打印最近状态。
//
// 构建/烧录：
//
//	tinygo build -target=bluepill -size short -o /tmp/ps2_example.elf ./firmware/examples/ps2
//	tinygo flash -target=bluepill ./firmware/examples/ps2
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

var disp *oled.Device

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	pins.LED.Configure(machine.PinConfig{Mode: machine.PinOutput})
	pins.LED.High()
	demo.InitUART()
	demo.WriteLine("[ps2] boot")
	time.Sleep(200 * time.Millisecond)

	if dwt.Enable() {
		demo.WriteLine("[ps2] DWT enabled")
	} else {
		demo.WriteLine("[ps2] DWT failed; PS2 timing unreliable")
	}

	// OLED 只是调试显示：初始化失败不阻断 PS2 测试，UART/LED 仍可观察。
	oled.RecoverI2C(pins.I2CSCL, pins.I2CSDA)
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	disp = oled.New(machine.I2C1, 0x3C)
	if err := disp.Init(); err != nil {
		demo.WriteLine("[ps2] OLED init failed; continue with UART/LED")
		disp = nil
	}

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	connected := false
	cfgErr := -1
	for try := 0; try < 10; try++ {
		show("PS2 scan", "try="+itoa(try), "ConfigGamepad", "")
		// 与实机验证过的 PS2X 一致：开震动映射（0x4D 包固定 5 字节）。
		cfgErr = pad.ConfigGamepad(false, true)
		demo.WriteKV("[ps2] config err", cfgErr)
		if cfgErr == 0 {
			connected = true
			break
		}
		demo.SleepMS(400)
	}
	if !connected {
		show("NO PAD", "cfg="+itoa(cfgErr), "check wiring", "ATT CMD DAT")
		demo.WriteLine("[ps2] no controller; check 3.3V/PA5..PA2/DAT pull-up")
		for {
			pins.LED.Set(!pins.LED.Get())
			demo.SleepMS(200)
		}
	}

	typ := pad.GetControllerType()
	show("PAD OK", typ, "polling...", "")
	demo.WriteLine("[ps2] connected type=" + typ)

	failStreak := 0
	n := 0
	for {
		// ReadGamepad 会重试并重配；比控制热路径用的 ReadGamepadFast 慢，
		// 但更适合启动自检/示例。坏包保留上一按键状态。
		if !pad.ReadGamepad(false, 0) {
			failStreak++
			show("READ FAIL", "fail="+itoa(failStreak), "reconfig?", "n="+itoa(n))
			demo.WriteLine("[ps2] read fail streak=" + itoa(failStreak))
			pins.LED.Low()
			if failStreak >= 8 {
				show("RECONFIG", "ConfigGamepad", "", "")
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					demo.WriteLine("[ps2] reconfig OK")
				}
			}
			n++
			demo.SleepMS(50)
			continue
		}
		failStreak = 0
		n++
		pins.LED.Set(!pins.LED.Get())

		lx := pad.GetStick(ps2.PSS_LX)
		ly := pad.GetStick(ps2.PSS_LY)
		rx := pad.GetStick(ps2.PSS_RX)
		ry := pad.GetStick(ps2.PSS_RY)
		btns := buttonSummary(pad)
		if btns == "" {
			btns = "(no key)"
		}
		show("OK "+typ, btns,
			"L "+itoa(int(lx))+" "+itoa(int(ly)),
			"R "+itoa(int(rx))+" "+itoa(int(ry)))

		if n%10 == 0 {
			demo.WriteKV("[ps2] n", n)
			bits := buttonBits(pad)
			demo.WriteBits("[ps2] btn", bits[:])
			demo.WriteKV("[ps2] LX", int(lx))
			demo.WriteKV("[ps2] LY", int(ly))
			demo.WriteKV("[ps2] RX", int(rx))
			demo.WriteKV("[ps2] RY", int(ry))
		}
		demo.SleepMS(40)
	}
}

// show 更新 OLED 前四行；未初始化 OLED 时只保留 UART 输出。
func show(a, b, c, d string) {
	if disp == nil {
		return
	}
	buf := disp.Buffer()
	buf.Clear()
	buf.ShowLine(0, a)
	buf.ShowLine(1, b)
	buf.ShowLine(2, c)
	buf.ShowLine(3, d)
	_ = disp.Flush() // 非阻塞；DMA 忙时本帧丢弃，不等待
}

const buttonCount = 14

var buttonMasks = [...]uint16{
	ps2.PSB_SELECT, ps2.PSB_START,
	ps2.PSB_PAD_UP, ps2.PSB_PAD_DOWN, ps2.PSB_PAD_LEFT, ps2.PSB_PAD_RIGHT,
	ps2.PSB_L1, ps2.PSB_L2, ps2.PSB_R1, ps2.PSB_R2,
	ps2.PSB_TRIANGLE, ps2.PSB_CIRCLE, ps2.PSB_CROSS, ps2.PSB_SQUARE,
}

func buttonBits(pad *ps2.PlayStation) [buttonCount]bool {
	var bits [buttonCount]bool
	for i, mask := range buttonMasks {
		bits[i] = pad.Button(mask)
	}
	return bits
}

// buttonSummary 生成短标签，适配 OLED 一行约 21 个字符。
func buttonSummary(pad *ps2.PlayStation) string {
	names := [...]string{
		"SE", "ST", "U", "D", "L", "R", "L1", "L2", "R1", "R2",
		"^", "O", "X", "[]",
	}
	var s string
	for i, mask := range buttonMasks {
		if !pad.Button(mask) {
			continue
		}
		if s != "" {
			s += " "
		}
		s += names[i]
		if len(s) > 20 {
			return s[:20]
		}
	}
	return s
}

// itoa 仅为示例显示使用；生产控制路径仍用 textfmt.AppendItoa。
func itoa(v int) string {
	return textfmt.Itoa(v)
}
