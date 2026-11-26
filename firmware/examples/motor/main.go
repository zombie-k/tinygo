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
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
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

	show(disp, "MOTOR+PS2", "LIFT WHEELS!", "START=arm", "O/SEL=stop")
	disp.Flush()
	uart.Write([]byte("motor: TB6612 OK; LIFT WHEELS; START=arm O/SELECT=disarm\r\n"))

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
		uart.Write([]byte("motor: config err=" + itoa(cfgErr) + " try=" + itoa(try) + "\r\n"))
		time.Sleep(400 * time.Millisecond)
	}
	if !connected {
		m.Stop()
		show(disp, "NO PAD", "cfg="+itoa(cfgErr), "check wiring", "ATT CMD DAT")
		disp.Flush()
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}

	typ := pad.GetControllerType()
	show(disp, "PAD OK", typ, "START to arm", "UD thr LR turn")
	disp.Flush()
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
			show(disp, "READ FAIL", "fail="+itoa(failStreak), "motors STOP", "")
			tryFlush(disp, &lastFlushMs, nowMs)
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

		throttle, turn := leftDrive(pad)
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
			show(disp, armStr+" "+typ, "START=arm",
				"thr="+i16toa(throttle)+" turn="+i16toa(turn),
				"L/R idle")
		} else if pad.Down(ps2.PSB_CROSS) {
			m.Brake()
			show(disp, armStr+" BRAKE",
				"thr="+i16toa(throttle)+" turn="+i16toa(turn),
				"L="+i16toa(left)+" R="+i16toa(right),
				"release X")
		} else {
			m.SetSpeed(left, right)
			show(disp, armStr+" run",
				"thr="+i16toa(throttle)+" turn="+i16toa(turn),
				"L="+i16toa(left)+" R="+i16toa(right),
				"UD/LR or stick")
		}

		tryFlush(disp, &lastFlushMs, nowMs)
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
				"motor n=" + itoa(n) +
					" armed=" + armStr +
					" thr=" + i16toa(throttle) + " turn=" + i16toa(turn) +
					" L=" + i16toa(left) + " R=" + i16toa(right) +
					"\r\n",
			))
		}
		time.Sleep(40 * time.Millisecond)
	}
}

// tryFlush：非阻塞刷屏；DMA 在途或间隔未到则丢帧，绝不 WaitIdle。
// 启动后超过 100ms 仍 Busy → AbortDMA（电机 EMI 常见），避免锁永久占用。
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

// leftDrive：十字键 ↑↓ 油门、←→ 转向；该轴未按时回落左摇杆 LY/LX。
func leftDrive(pad *ps2.PlayStation) (throttle, turn int16) {
	if pad.Down(ps2.PSB_PAD_UP) {
		throttle = levelPct
	} else if pad.Down(ps2.PSB_PAD_DOWN) {
		throttle = -levelPct
	} else {
		ly := deadzone(-pad.GetStick(ps2.PSS_LY))
		throttle = control.Clamp100(int32(ly) * int32(levelPct) / 90)
	}
	if pad.Down(ps2.PSB_PAD_LEFT) {
		turn = -levelPct
	} else if pad.Down(ps2.PSB_PAD_RIGHT) {
		turn = levelPct
	} else {
		lx := deadzone(pad.GetStick(ps2.PSS_LX))
		turn = control.Clamp100(int32(lx) * int32(levelPct) / 90)
	}
	return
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
