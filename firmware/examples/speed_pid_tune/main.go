// Command speed_pid_tune：编码器速度环自动标定 / PID 扫描。
//
// 阶段（全程架起车轮）：
//
//  1. 开环测 EncoderSign（+40% 前进，看脉冲符号）
//  2. 开环满速测 MaxPulsesL/R（50ms 窗口均值）
//  3. 扫描 MinPWM（刚好能转的最小占空比）
//  4. Kp 扫描（Ki=Kd=0，阶跃 50%）：IAE / 过零 / 过冲 / 稳态误差打分
//  5. Ki 扫描（固定最佳 Kp）
//  6. 验证阶跃并打印可粘贴的 SpeedConfig
//
// 串口 115200：看 CSV 行与最终配置块；OLED 显示阶段。详解见
// docs/speed-pid-tuning.md。须 TIM1 节拍补丁（电机占 TIM4）。
//
//	tinygo flash -target=bluepill ./firmware/examples/speed_pid_tune
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/encoder"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/examples/internal/demo"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// 已知电机极性可先改这里（与 motor_calib 相同语义）。
var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

const (
	periodMs   = 50
	stepTarget = int16(50) // PID 扫描阶跃目标 %
	warmupN    = 6         // 丢弃起步前几拍
	measureN   = 30        // 计分采样拍数（≈1.5s）
)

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
		HasSTBY:  false,
		PeriodNs: motor.PERIOD_20KHZ,
		Calib:    motorCalib,
	})
	m.Stop()

	encL := encoder.NewHardwareEncoder(pins.EncLTimer, pins.EncLA, pins.EncLB)
	encR := encoder.NewHardwareEncoder(pins.EncRTimer, pins.EncRA, pins.EncRB)
	encL.Get()
	encR.Get()

	banner(disp, "SPEED PID", "LIFT WHEELS!", "auto tune", "UART CSV")
	demo.WriteLine("[tune] LIFT WHEELS — speed loop auto-tune")
	countdown(disp, led, 5)

	signL, signR := measureSigns(disp, led, m, encL, encR)
	demo.WriteLine("[tune] EncoderSign L=" + i8toa(signL) + " R=" + i8toa(signR))

	maxL, maxR := measureMaxPulses(disp, led, m, encL, encR, signL, signR)
	demo.WriteKV("[tune] MaxPulsesL", int(maxL))
	demo.WriteKV("[tune] MaxPulsesR", int(maxR))

	minPWM := measureMinPWM(disp, led, m, encL, encR)
	demo.WriteKV("[tune] MinPWM", int(minPWM))

	bestKp := sweepKp(disp, led, m, encL, encR, signL, signR, maxL, maxR, minPWM)
	bestKi := sweepKi(disp, led, m, encL, encR, signL, signR, maxL, maxR, minPWM, bestKp)

	verify(disp, led, m, encL, encR, signL, signR, maxL, maxR, minPWM, bestKp, bestKi)

	printConfig(signL, signR, maxL, maxR, minPWM, bestKp, bestKi)
	for {
		banner(disp, "DONE",
			"Kp="+itoa(int(bestKp))+" Ki="+itoa(int(bestKi)),
			"MaxL="+itoa(int(maxL)),
			"copy UART cfg")
		m.Stop()
		time.Sleep(3 * time.Second)
	}
}

func measureSigns(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder) (int8, int8) {
	banner(disp, "1 SIGN", "open +40", "watch dL/dR", "")
	demo.WriteLine("[tune] stage=sign open-loop +40")
	sumL, sumR := int32(0), int32(0)
	m.SetSpeed(40, 40)
	sleepDiscard(encL, encR, 4)
	for i := 0; i < 16; i++ {
		dl, dr := sample(encL, encR)
		sumL += dl
		sumR += dr
		led.Set(!led.Get())
	}
	m.Stop()
	time.Sleep(400 * time.Millisecond)
	signL, signR := int8(1), int8(1)
	if sumL < 0 {
		signL = -1
	}
	if sumR < 0 {
		signR = -1
	}
	if sumL == 0 || sumR == 0 {
		demo.WriteLine("[tune] WARN sign: zero pulses — check encoder wiring")
	}
	return signL, signR
}

func measureMaxPulses(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder, signL, signR int8) (int32, int32) {
	banner(disp, "2 MAXP", "open 100%", "avg 50ms", "")
	demo.WriteLine("[tune] stage=maxpulses open-loop 100")
	m.SetSpeed(100, 100)
	sleepDiscard(encL, encR, 8)
	sumL, sumR := int32(0), int32(0)
	n := int32(20)
	for i := int32(0); i < n; i++ {
		dl, dr := sample(encL, encR)
		sumL += abs32(dl * int32(signL))
		sumR += abs32(dr * int32(signR))
		led.Set(!led.Get())
	}
	m.Stop()
	time.Sleep(800 * time.Millisecond)
	maxL := sumL / n
	maxR := sumR / n
	if maxL < 10 {
		maxL = 370
		demo.WriteLine("[tune] WARN MaxPulsesL too small; fallback 370")
	}
	if maxR < 10 {
		maxR = 370
		demo.WriteLine("[tune] WARN MaxPulsesR too small; fallback 370")
	}
	return maxL, maxR
}

func measureMinPWM(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder) int16 {
	banner(disp, "3 MINPWM", "scan 1..20", "", "")
	demo.WriteLine("[tune] stage=minpwm")
	found := int16(5)
	for s := int16(1); s <= 20; s++ {
		banner(disp, "3 MINPWM", "try="+i16toa(s), "", "")
		m.SetSpeed(s, s)
		sleepDiscard(encL, encR, 3)
		moved := 0
		for i := 0; i < 6; i++ {
			dl, dr := sample(encL, encR)
			if abs32(dl) >= 2 || abs32(dr) >= 2 {
				moved++
			}
			led.Set(!led.Get())
		}
		m.Stop()
		time.Sleep(200 * time.Millisecond)
		demo.WriteLine("[tune] minpwm try=" + i16toa(s) + " moved=" + itoa(moved))
		if moved >= 3 {
			found = s
			break
		}
	}
	return found
}

func sweepKp(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder,
	signL, signR int8, maxL, maxR int32, minPWM int16) int32 {
	banner(disp, "4 KP", "Ki=Kd=0", "step 50%", "")
	demo.WriteLine("[tune] stage=kp sweep")
	// 50ms 脉冲量纲约 350~450（对象增益 ~4 脉冲/%PWM），Kp>=500 环路增益 >2 会剧烈振荡甚至拉重启。
	candidates := [...]int32{50, 100, 150, 200, 250, 300, 350}
	bestKp := int32(150)
	bestScore := int32(1 << 30)
	for _, kp := range candidates {
		sc, ok := trial(disp, led, m, encL, encR, signL, signR, maxL, maxR, minPWM, kp, 0, 0, "kp")
		if !ok {
			continue
		}
		if sc < bestScore {
			bestScore = sc
			bestKp = kp
		}
	}
	demo.WriteKV("[tune] bestKp", int(bestKp))
	demo.WriteKV("[tune] bestKpScore", int(bestScore))
	return bestKp
}

func sweepKi(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder,
	signL, signR int8, maxL, maxR int32, minPWM int16, kp int32) int32 {
	banner(disp, "5 KI", "Kp="+itoa(int(kp)), "step 50%", "")
	demo.WriteLine("[tune] stage=ki sweep kp=" + itoa(int(kp)))
	candidates := [...]int32{0, 20, 40, 60, 100, 150, 200}
	bestKi := int32(50)
	bestScore := int32(1 << 30)
	for _, ki := range candidates {
		sc, ok := trial(disp, led, m, encL, encR, signL, signR, maxL, maxR, minPWM, kp, ki, 0, "ki")
		if !ok {
			continue
		}
		if sc < bestScore {
			bestScore = sc
			bestKi = ki
		}
	}
	demo.WriteKV("[tune] bestKi", int(bestKi))
	demo.WriteKV("[tune] bestKiScore", int(bestScore))
	return bestKi
}

func verify(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder,
	signL, signR int8, maxL, maxR int32, minPWM int16, kp, ki int32) {
	banner(disp, "6 VERIFY", "Kp="+itoa(int(kp)), "Ki="+itoa(int(ki)), "step "+i16toa(stepTarget))
	demo.WriteLine("[tune] stage=verify")
	_, _ = trial(disp, led, m, encL, encR, signL, signR, maxL, maxR, minPWM, kp, ki, 0, "verify")
	// 再用 70% 看一看过冲
	cfg := baseSpeedCfg(signL, signR, maxL, maxR, minPWM, kp, ki)
	runStep(disp, led, m, encL, encR, cfg, 70, "verify70")
}

func trial(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder,
	signL, signR int8, maxL, maxR int32, minPWM int16, kp, ki, kd int32, tag string) (score int32, ok bool) {
	banner(disp, tag,
		"Kp="+itoa(int(kp)),
		"Ki="+itoa(int(ki)),
		"tgt="+i16toa(stepTarget))
	cfg := baseSpeedCfg(signL, signR, maxL, maxR, minPWM, kp, ki)
	cfg.Kd = kd
	return runStep(disp, led, m, encL, encR, cfg, stepTarget, tag)
}

func baseSpeedCfg(signL, signR int8, maxL, maxR int32, minPWM int16, kp, ki int32) control.SpeedConfig {
	return control.SpeedConfig{
		Enabled:         true,
		MaxPulsesL:      maxL,
		MaxPulsesR:      maxR,
		EncoderSignL:    signL,
		EncoderSignR:    signR,
		MinPWM:          minPWM,
		Kp:              kp,
		Ki:              ki,
		Kd:              0,
		SlewLimit:       100, // 调参时放开斜率，避免盖住增益差异
		StallPWM:        90,
		StallCycles:     40, // 架起时放宽，减少误锁
		ControlPeriodMs: periodMs,
	}
}

func runStep(disp *oled.Device, led machine.Pin, m *motor.TB6612, encL, encR *encoder.HardwareEncoder,
	cfg control.SpeedConfig, target int16, tag string) (score int32, ok bool) {
	st := control.NewSpeedState(cfg)
	st.SetTarget(target, target)

	sleepDiscard(encL, encR, 2)
	var (
		iae, over, steady int32
		zc, prevE         int32
		havePrev          bool
		samples           int32
	)
	setL := int32(target) * cfg.MaxPulsesL / 100
	setR := int32(target) * cfg.MaxPulsesR / 100

	for i := 0; i < warmupN+measureN; i++ {
		dl, dr := sample(encL, encR)
		pwmL, pwmR := st.Update(dl, dr)
		m.SetSpeed(pwmL, pwmR)
		led.Set(!led.Get())

		if st.Locked() {
			m.Stop()
			demo.WriteLine("[tune] CSV stage=" + tag + " kp=" + itoa(int(cfg.Kp)) +
				" ki=" + itoa(int(cfg.Ki)) + " LOCK score=999999")
			time.Sleep(400 * time.Millisecond)
			return 999999, false
		}

		if i < warmupN {
			continue
		}
		samples++
		spL, spR := st.Speeds()
		eL := setL - spL
		eR := setR - spR
		e := (eL + eR) / 2
		iae += (abs32(eL) + abs32(eR)) / 2
		if spL > setL {
			if o := spL - setL; o > over {
				over = o
			}
		}
		if spR > setR {
			if o := spR - setR; o > over {
				over = o
			}
		}
		if havePrev {
			if (prevE > 0 && e < 0) || (prevE < 0 && e > 0) {
				zc++
			}
		}
		prevE = e
		havePrev = true
		// 后 1/3 当稳态
		if i >= warmupN+measureN*2/3 {
			steady += (abs32(eL) + abs32(eR)) / 2
		}
	}
	m.Stop()
	st.Reset()
	time.Sleep(500 * time.Millisecond)

	if samples == 0 {
		return 999999, false
	}
	steadyN := samples / 3
	if steadyN < 1 {
		steadyN = 1
	}
	steadyAvg := steady / steadyN
	// 分越低越好：跟不住、振荡、过冲、静差都罚
	score = iae + 80*zc + 3*over + 20*steadyAvg
	ok = true
	demo.WriteLine("[tune] CSV stage=" + tag +
		" kp=" + itoa(int(cfg.Kp)) +
		" ki=" + itoa(int(cfg.Ki)) +
		" iae=" + itoa(int(iae)) +
		" zc=" + itoa(int(zc)) +
		" over=" + itoa(int(over)) +
		" steady=" + itoa(int(steadyAvg)) +
		" score=" + itoa(int(score)))
	_ = disp
	return score, ok
}

func printConfig(signL, signR int8, maxL, maxR int32, minPWM int16, kp, ki int32) {
	demo.WriteLine("----- copy into akeman/arcade config.go -----")
	demo.WriteLine("Speed: control.SpeedConfig{")
	demo.WriteLine("  Enabled:         true,")
	demo.WriteLine("  MaxPulsesL:      " + itoa(int(maxL)) + ",")
	demo.WriteLine("  MaxPulsesR:      " + itoa(int(maxR)) + ",")
	demo.WriteLine("  EncoderSignL:    " + i8toa(signL) + ",")
	demo.WriteLine("  EncoderSignR:    " + i8toa(signR) + ",")
	demo.WriteLine("  MinPWM:          " + i16toa(minPWM) + ",")
	demo.WriteLine("  Kp:              " + itoa(int(kp)) + ",")
	demo.WriteLine("  Ki:              " + itoa(int(ki)) + ",")
	demo.WriteLine("  Kd:              0,")
	demo.WriteLine("  SlewLimit:       30,")
	demo.WriteLine("  StallPWM:        60,")
	demo.WriteLine("  StallCycles:     20,")
	demo.WriteLine("  ControlPeriodMs: 50,")
	demo.WriteLine("},")
	demo.WriteLine("----- end -----")
}

func sample(encL, encR *encoder.HardwareEncoder) (int32, int32) {
	time.Sleep(periodMs * time.Millisecond)
	return encL.Get(), encR.Get()
}

func sleepDiscard(encL, encR *encoder.HardwareEncoder, n int) {
	for i := 0; i < n; i++ {
		_, _ = sample(encL, encR)
	}
}

func countdown(disp *oled.Device, led machine.Pin, sec int) {
	for i := sec; i > 0; i-- {
		banner(disp, "START IN", itoa(i)+" s", "LIFT WHEELS", "")
		led.Set(!led.Get())
		time.Sleep(time.Second)
	}
}

func banner(disp *oled.Device, a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
	disp.Flush()
}

func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}

func itoa(v int) string     { return textfmt.Itoa(v) }
func i16toa(v int16) string { return itoa(int(v)) }
func i8toa(v int8) string   { return itoa(int(v)) }
