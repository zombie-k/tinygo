// Command motor_lr：用 PS2 手柄完全独立测试左轮与右轮 TB6612 电机，并实时读取
// TIM3/TIM2 硬件编码器数值，自动判断编码器是否接好、左右是否接反、A/B 相序极性。
//
// 映射（左右轮互不干扰，不做差速混控）：
//
//	左轮：↑ 正转 / ↓ 反转；未按时回落左摇杆 LY（前推为正）
//	右轮：△ 正转 / □ 反转；未按时回落右摇杆 RY（前推为正）
//	L1 / R1：速度档 -10% / +10%（范围 10%..100%，默认 50%）
//	L2     ：清零累计脉冲 totL / totR（方便手转一圈测 PPR）
//	START  ：解锁（ARMED）后才出扭矩；未解锁时仍持续读编码器，可手转车轮自检
//	○ / SELECT：上锁并滑行停车（Stop）
//	×      ：按住短路刹车（Brake）
//
// 接线（PCB V2 / AkeMan）：
//
//	电机  : PWMA/PWMB=PB8/PB9（TIM4 20kHz），AIN1/2=PB15/14，BIN1/2=PB13/12
//	编码器: 左轮 TIM3 PA6/PA7，右轮 TIM2 PA1/PA0（4 倍频正交解码，50ms 窗口）
//	PS2   : CLK/SEL/CMD/DAT=PA5/PA4/PA3/PA2（DAT 上拉）；需 DWT
//	OLED  : I2C1 PB6/PB7 @ 0x3C
//
// 编码器自动判据（单轮给定 |PWM|>=20% 持续 >=300ms）：
//
//	L OK (+1) / R OK (+1) : 对应编码器有脉冲且与指令同号 → 接线正确，EncoderSign=+1
//	L REV (-1) / R REV (-1): 对应编码器有脉冲但反号 → A/B 相序反，改 EncoderSign=-1 或对调 A/B
//	SWAP! L->R / SWAP! R->L: 驱左却右动（或反之） → 左右编码器插反（TIM3/TIM2 对调）
//	NO ENC L / NO ENC R    : 两侧均无明显脉冲 → 查编码器供电/接线/磁环或电机是否真的在转
//
// TinyGo 节拍须在 TIM1（scripts/patch-tinygo-f103-tick.sh），否则 Sleep 失真。
// 安全：首次运行必须架起车轮！失联 / 未解锁 → Stop。
//
//	./scripts/flash.sh ./firmware/examples/motor_lr
//	tinygo flash -target=bluepill ./firmware/examples/motor_lr
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// 极性标定：默认全 false 测原始接线；确认后复制到 akeman/arcade/tt 的 motorCalib。
var calib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

const (
	stickDeadzone   int16 = 8
	defaultLevelPct int16 = 50
	minLevelPct     int16 = 10
	maxLevelPct     int16 = 100
	levelStepPct    int16 = 10

	// 50ms 固定节拍：与生产速度环 / examples/encoder 一致，dL/dR 直接对应 MaxPulses，cps = d*20。
	samplePeriodMs int64 = 50
	// 与生产 ServiceDisplay 一致：整帧 DMA ~23ms，刷新间隔取 50ms。
	flushIntervalMs int64 = 50

	// 编码器自动诊断阈值：单轮/双轮指令 >=20% 且连续 >=6 拍（300ms）后判定。
	diagMinPWM       int16 = 20
	diagWarmupTicks  int   = 6
	diagMinDelta     int32 = 2
	diagSwapMinDelta int32 = 4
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
		uart.Write([]byte("motor_lr: DWT failed; PS2 timing unreliable\r\n"))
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
	// TIM4.Channel 会读写 AFIO_MAPR，电机初始化后再次关 JTAG 保持与生产一致。
	board.DisableJTAG()

	encL := encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
	encR := encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
	// 丢弃构造前的首个未对齐窗口。
	encL.Get()
	encR.Get()

	show(disp, "MOTOR+ENC L/R", "LIFT WHEELS!", "START=arm", "O/SEL=stop")
	disp.Flush()
	uart.Write([]byte("motor_lr: TB6612+ENC(TIM3/TIM2) OK; LIFT WHEELS; START=arm O/SEL=stop\r\n"))
	uart.Write([]byte("motor_lr: Left=UD/LY Right=TRI/SQR/RY L1/R1=level L2=zero X=brake\r\n"))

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
		uart.Write([]byte("motor_lr: config err=" + itoa(cfgErr) + " try=" + itoa(try) + "\r\n"))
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
	show(disp, "PAD OK", typ, "L:UD/LY R:T/S/RY", "START to arm")
	disp.Flush()
	uart.Write([]byte("motor_lr: connected type=" + typ + "\r\n"))

	// 重新对齐一次编码器窗口，清掉 PS2 握手期间的计数。
	encL.Get()
	encR.Get()

	armed := false
	levelPct := defaultLevelPct
	failStreak := 0
	n := 0
	var lastFlushMs int64
	var totL, totR int32
	driveTicks := 0
	lastDiag := ""

	for {
		nowMs := time.Now().UnixMilli()
		dL := encL.Get()
		dR := encR.Get()
		totL += dL
		totR += dR

		ok := pad.ReadGamepad(false, 0)
		n++
		if !ok {
			failStreak++
			m.Stop()
			armed = false
			driveTicks = 0
			show(disp, "READ FAIL", "fail="+itoa(failStreak),
				"d50 L="+i32toa(dL)+" R="+i32toa(dR),
				"motors STOP")
			tryFlush(disp, &lastFlushMs, nowMs)
			led.Set(!led.Get())
			if failStreak >= 8 {
				if pad.ConfigGamepad(false, true) == 0 {
					failStreak = 0
					uart.Write([]byte("motor_lr: reconfig OK\r\n"))
				}
			}
			time.Sleep(time.Duration(samplePeriodMs) * time.Millisecond)
			continue
		}
		failStreak = 0
		led.Set(!led.Get())

		if pad.Pressed(ps2.PSB_START) {
			armed = true
			driveTicks = 0
			uart.Write([]byte("motor_lr: ARMED lv=" + i16toa(levelPct) + "%\r\n"))
		}
		if pad.Pressed(ps2.PSB_CIRCLE) || pad.Pressed(ps2.PSB_SELECT) {
			armed = false
			driveTicks = 0
			m.Stop()
			uart.Write([]byte("motor_lr: DISARMED\r\n"))
		}
		if pad.Pressed(ps2.PSB_L2) {
			totL, totR = 0, 0
			uart.Write([]byte("motor_lr: enc totals reset\r\n"))
		}
		if pad.Pressed(ps2.PSB_R1) {
			if levelPct+levelStepPct <= maxLevelPct {
				levelPct += levelStepPct
			} else {
				levelPct = maxLevelPct
			}
			uart.Write([]byte("motor_lr: level=" + i16toa(levelPct) + "%\r\n"))
		}
		if pad.Pressed(ps2.PSB_L1) {
			if levelPct-levelStepPct >= minLevelPct {
				levelPct -= levelStepPct
			} else {
				levelPct = minLevelPct
			}
			uart.Write([]byte("motor_lr: level=" + i16toa(levelPct) + "%\r\n"))
		}

		left, right := readLR(pad, levelPct)
		braking := armed && pad.Down(ps2.PSB_CROSS)

		armStr := "DISARM"
		if armed {
			armStr = "ARMED"
		}

		diag := "IDLE (hand spin)"
		if !armed {
			m.Stop()
			driveTicks = 0
			show(disp, "DIS LV="+i16toa(levelPct)+"% L2=0",
				"d50 L="+i32toa(dL)+" R="+i32toa(dR),
				"tot L="+i32toa(totL)+" R="+i32toa(totR),
				"START=arm spinOK")
		} else if braking {
			m.Brake()
			driveTicks = 0
			diag = "BRAKE"
			show(disp, "ARM BRAKE",
				"d50 L="+i32toa(dL)+" R="+i32toa(dR),
				"tot L="+i32toa(totL)+" R="+i32toa(totR),
				"release X / O=off")
		} else {
			// 分别驱动左/右轮：支持单轮单独测试（例如只推左摇杆时 R=0，只推右摇杆时 L=0）。
			m.SetSpeedLeft(left)
			m.SetSpeedRight(right)
			if abs16(left) >= diagMinPWM || abs16(right) >= diagMinPWM {
				driveTicks++
			} else {
				driveTicks = 0
			}
			diag = diagnoseEncoder(left, right, dL, dR, driveTicks)
			line3 := "ENC:" + diag
			if diag == "IDLE" {
				line3 = "T:" + i32toa(totL) + "/" + i32toa(totR)
			}
			show(disp, "ARM LV="+i16toa(levelPct)+"%",
				"P L="+i16toa(left)+" R="+i16toa(right),
				"E L="+i32toa(dL)+" R="+i32toa(dR),
				line3)
		}

		if diag != lastDiag {
			lastDiag = diag
			if armed && !braking && diag != "IDLE" && diag != "SPINUP..." {
				uart.Write([]byte("motor_lr: ENC DIAG => " + diag +
					" (pwm L=" + i16toa(left) + " R=" + i16toa(right) +
					", d50 L=" + i32toa(dL) + " R=" + i32toa(dR) + ")\r\n"))
			}
		}

		tryFlush(disp, &lastFlushMs, nowMs)

		if n%10 == 0 {
			uart.Write([]byte(
				"motor_lr n=" + itoa(n) +
					" " + armStr +
					" lv=" + i16toa(levelPct) + "%" +
					" pwm=(" + i16toa(left) + "," + i16toa(right) + ")" +
					" d50=(" + i32toa(dL) + "," + i32toa(dR) + ")" +
					" cps=(" + i32toa(dL*20) + "," + i32toa(dR*20) + ")" +
					" tot=(" + i32toa(totL) + "," + i32toa(totR) + ")" +
					" enc=" + diag +
					"\r\n",
			))
		}
		time.Sleep(time.Duration(samplePeriodMs) * time.Millisecond)
	}
}

// diagnoseEncoder 根据左右轮给定 PWM 与 50ms 原始编码器增量判断接线与极性：
// 单轮驱动时可检测断线（NO ENC）、左右插反（SWAP!）与 A/B 反向（REV -1）；
// 双轮同时驱动时分别给出每路极性（+1/-1/NO）。
func diagnoseEncoder(left, right int16, dL, dR int32, driveTicks int) string {
	lAct := abs16(left) >= diagMinPWM
	rAct := abs16(right) >= diagMinPWM
	if !lAct && !rAct {
		return "IDLE"
	}
	if driveTicks < diagWarmupTicks {
		return "SPINUP..."
	}

	// 1) 仅驱动左轮
	if lAct && !rAct {
		if abs32(dL) < diagMinDelta {
			if abs32(dR) >= diagSwapMinDelta {
				return "SWAP! L->R"
			}
			return "NO ENC L"
		}
		if sameSign(left, dL) {
			return "L OK (+1)"
		}
		return "L REV (-1)"
	}

	// 2) 仅驱动右轮
	if rAct && !lAct {
		if abs32(dR) < diagMinDelta {
			if abs32(dL) >= diagSwapMinDelta {
				return "SWAP! R->L"
			}
			return "NO ENC R"
		}
		if sameSign(right, dR) {
			return "R OK (+1)"
		}
		return "R REV (-1)"
	}

	// 3) 双轮同时驱动
	return "L:" + wheelEncTag(left, dL) + " R:" + wheelEncTag(right, dR)
}

func wheelEncTag(cmd int16, delta int32) string {
	if abs32(delta) < diagMinDelta {
		return "NO"
	}
	if sameSign(cmd, delta) {
		return "+1"
	}
	return "-1"
}

func sameSign(cmd int16, delta int32) bool {
	return (cmd > 0 && delta > 0) || (cmd < 0 && delta < 0)
}

// readLR 读取左右轮独立目标速度 [-100, 100]：
// 左轮：↑/↓ 按键优先，否则回落左摇杆 LY（前推为正）；
// 右轮：△/□ 按键优先，否则回落右摇杆 RY（前推为正）。
func readLR(pad *ps2.PlayStation, levelPct int16) (left, right int16) {
	if pad.Down(ps2.PSB_PAD_UP) {
		left = levelPct
	} else if pad.Down(ps2.PSB_PAD_DOWN) {
		left = -levelPct
	} else {
		ly := deadzone(-pad.GetStick(ps2.PSS_LY))
		left = control.Clamp100(int32(ly) * int32(levelPct) / 90)
	}

	if pad.Down(ps2.PSB_TRIANGLE) {
		right = levelPct
	} else if pad.Down(ps2.PSB_SQUARE) {
		right = -levelPct
	} else {
		ry := deadzone(-pad.GetStick(ps2.PSS_RY))
		right = control.Clamp100(int32(ry) * int32(levelPct) / 90)
	}
	return left, right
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

func deadzone(v int16) int16 {
	if v > -stickDeadzone && v < stickDeadzone {
		return 0
	}
	return v
}

func abs16(v int16) int16 {
	if v < 0 {
		return -v
	}
	return v
}

func abs32(v int32) int32 {
	if v < 0 {
		return -v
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

func i32toa(v int32) string {
	return itoa(int(v))
}
