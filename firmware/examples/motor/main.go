// Command motor：PS2 手柄开环驱动 TB6612，OLED 显示状态。
//
// 映射（左侧十字键；本例不做舵机）：
//
//	↑/↓  油门（上正下负）→ ArcadeMix
//	←/→  转向（右为正）→ ArcadeMix 差速
//	左摇杆 LY/LX 在对应轴未按时作回落
//	START  解锁（armed）后才出扭矩
//	○ / SELECT  上锁并 Stop
//	×  按住 Brake（短路刹车）
//
// 接线（PCB V2 / AkeMan）：
//
//	电机: PWMA/PWMB=PB8/PB9（TIM4 20kHz），AIN1/2=PB15/14，BIN1/2=PB13/12
//	PS2:  CLK/SEL/CMD/DAT=PA5/PA4/PA3/PA2（DAT 上拉）；需 DWT
//	OLED: I2C1 PB6/PB7 @ 0x3C
//
// TinyGo 节拍须在 TIM1（scripts/patch-tinygo-f103-tick.sh），否则 Sleep 失真。
// 安全：首次运行必须架起车轮！失联 / 未解锁 → Stop。
//
// 显示与生产一致：FlushAsync 非阻塞，DMA 忙则丢帧，主环不 WaitIdle。
// 若 LED 停闪且串口停在某一行 → 软件卡死；若串口反复 boot → 供电跌落复位。
//
//	tinygo flash -target=bluepill ./firmware/examples/motor
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exoled"
	"github.com/zombie-k/tinygo/firmware/examples/internal/exps2"
	"github.com/zombie-k/tinygo/firmware/examples/internal/hostlink"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// 极性标定；确认后复制到 akeman/arcade 的 motorCalib。
var calib = motor.Calib{
	InvertLeft:  false,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

const (
	stickDeadzone int16 = 8
	// levelPct 把摇杆幅值缩到实际轮速上限（GetStick 约 ±90）。
	levelPct int16 = 60
	// 与生产 ServiceDisplay 一致：整帧 DMA ~23ms，刷新间隔取 50ms。
	flushIntervalMs int64 = 50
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
		uart.Write([]byte("motor: DWT failed; PS2 timing unreliable\r\n"))
	}

	_, disp := exoled.InitI2C(pins.I2CSCL, pins.I2CSDA)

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
		Calib:    calib,
	})
	m.Stop()

	exoled.Banner(disp, "MOTOR+PS2", "LIFT WHEELS!", "START=arm", "O/SEL=stop")
	uart.Write([]byte("motor: TB6612 OK; LIFT WHEELS; START=arm O/SELECT=disarm\r\n"))

	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	cfgErr, connected := exps2.Connect(pad, 10, 400*time.Millisecond, true,
		func(try int) { exoled.Banner(disp, "PS2 scan", "try="+textfmt.Itoa(try), "ConfigGamepad", "") },
		func(try, errCode int) {
			uart.Write([]byte("motor: config err=" + textfmt.Itoa(errCode) + " try=" + textfmt.Itoa(try) + "\r\n"))
		})
	if !connected {
		m.Stop()
		exoled.Banner(disp, "NO PAD", "cfg="+textfmt.Itoa(cfgErr), "check wiring", "ATT CMD DAT")
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	exoled.Banner(disp, "PAD OK", typ, "START to arm", "UD thr LR turn")
	uart.Write([]byte("motor: connected type=" + typ + "; D-pad UD=thr LR=turn\r\n"))

	armed := false
	failStreak := 0
	n := 0
	var lastFlushMs int64
	for {
		nowMs := time.Now().UnixMilli()
		ok := pad.ReadGamepad(false, 0)
		n++
		if !ok {
			failStreak++
			m.Stop()
			armed = false
			exoled.Show(disp, "READ FAIL", "fail="+textfmt.Itoa(failStreak), "motors STOP", "")
			exoled.TryFlush(disp, &lastFlushMs, nowMs, flushIntervalMs)
			led.Set(!led.Get())
			if failStreak >= 8 {
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("motor: reconfig OK\r\n"))
				}
			}
			time.Sleep(50 * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		if pad.Pressed(ps2.PSB_START) {
			armed = true
			uart.Write([]byte("motor: ARMED\r\n"))
		}
		if pad.Pressed(ps2.PSB_CIRCLE) || pad.Pressed(ps2.PSB_SELECT) {
			armed = false
			m.Stop()
			uart.Write([]byte("motor: DISARMED\r\n"))
		}

		hostlink.Poll(uart, nowMs)
		if !hostlink.State.Armed && hostlink.State.Mode == 3 {
			armed = false
		}
		if hostlink.State.Armed {
			armed = true
		}

		throttle, turn := exps2.LeftDrive(pad, levelPct, stickDeadzone)
		var left, right int16
		if l, r, ok := hostlink.State.WheelFresh(nowMs); ok {
			left, right = l, r
		} else if thr, trn, ok := hostlink.State.DriveFresh(nowMs); ok {
			throttle, turn = thr, trn
			left, right = control.ArcadeMix(throttle, turn)
		} else {
			left, right = control.ArcadeMix(throttle, turn)
		}

		armStr := "DISARM"
		if armed {
			armStr = "ARMED"
		}

		if !armed {
			m.Stop()
			exoled.Show(disp, armStr+" "+typ, "START=arm",
				"thr="+textfmt.Itoa(int(throttle))+" turn="+textfmt.Itoa(int(turn)),
				"L/R idle")
		} else if pad.Down(ps2.PSB_CROSS) {
			m.Brake()
			exoled.Show(disp, armStr+" BRAKE",
				"thr="+textfmt.Itoa(int(throttle))+" turn="+textfmt.Itoa(int(turn)),
				"L="+textfmt.Itoa(int(left))+" R="+textfmt.Itoa(int(right)),
				"release X")
		} else {
			m.SetSpeed(left, right)
			exoled.Show(disp, armStr+" run",
				"thr="+textfmt.Itoa(int(throttle))+" turn="+textfmt.Itoa(int(turn)),
				"L="+textfmt.Itoa(int(left))+" R="+textfmt.Itoa(int(right)),
				"UD/LR or stick")
		}

		exoled.TryFlush(disp, &lastFlushMs, nowMs, flushIntervalMs)
		hostlink.SendReport(uart, nowMs, hostlink.Report{
			Armed:      armed,
			PS2OK:      failStreak == 0,
			Throttle:   int8(throttle),
			Turn:       int8(turn),
			DistanceMM: 0xFFFF,
			Left:       left,
			Right:      right,
		})

		if n%25 == 0 {
			uart.Write([]byte(
				"motor n=" + textfmt.Itoa(n) +
					" armed=" + armStr +
					" thr=" + textfmt.Itoa(int(throttle)) + " turn=" + textfmt.Itoa(int(turn)) +
					" L=" + textfmt.Itoa(int(left)) + " R=" + textfmt.Itoa(int(right)) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}
