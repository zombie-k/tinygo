// Command turn_calib：差速原地转向 + MPU6050 IMU 角度实车标定工具（默认对齐 TT 固件配置）。
//
// 用途：
//  1. 静态手转检定 IMU：上电校准后先不解锁，把车沿地面直角线手动旋转 90°/360°，
//     核对 OLED/串口上的 Yaw 符号（左转负、右转正）与读数精度，先排除安装轴/倾角误差。
//  2. 实车差速转向标定：复现 control/avoid.go 的原地坦克转（TankMix）与
//     reach = target - TurnToleranceCentiDeg 到达判据，在切停瞬间与彻底停稳 400ms 后
//     分别采样 IMU 角度，直接测出：
//     - stopYaw  ：到达判据切停瞬间的 IMU 角度
//     - finalYaw ：停稳 400ms 后的最终 IMU 角度（对比地面真实角度）
//     - overshoot：惯性过冲角 = |finalYaw| - |stopYaw|（直接指导 TurnToleranceCentiDeg）
//     - elapsedMs：本次转向耗时（直接指导 Turn45/90/180TimeoutMs）
//     - reason   ：IMU（到达停）还是 TIMEOUT（超时兜底停，自动提示符号反/轴错/速度慢）
//
// 控制方式（同时支持 PS2 手柄与 UART 115200 单键，无手柄也可直接插串口测）：
//
//	START        / 串口无须解锁直接发指令（手柄须先 START 解锁）
//	○ / SELECT   / 's' ：急停并上锁
//	← / →        / 'l' / 'r' ：左转 / 右转目标角度（45° / 90° / 180°）
//	↑ / ↓        / 'a'       ：切换目标角度（45° ↔ 90° ↔ 180°）
//	△ / ×        / '+' / '-' ：调提前量容差 TurnTolerance（±1°，默认 5°）
//	R1 / L1      / ']' / '[' ：调转向速度 TankTurnSpeedPct（±5%，默认 50%）
//	R2           / 'b'       ：切换停机方式 COAST（滑行）↔ BRAKE（120ms 短路刹车）
//	L2           / 'z'       ：清零 IMU Yaw（方便手转 90°/360° 校核陀螺比例）
//
// 烧录：
//
//	./scripts/flash.sh ./firmware/examples/turn_calib
//	./scripts/flash.sh --uart ./firmware/examples/turn_calib
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/dwt"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/mpu6050"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/firmware/driver/ps2"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// ==================== 车型参数区（默认对齐 firmware/app/tt） ====================

// 电机极性标定：对齐 tt/config.go。
var motorCalib = motor.Calib{
	InvertLeft:  true,
	InvertRight: false,
	SwapLR:      false,
	Deadzone:    0,
}

const (
	// IMU 轴向与符号：对齐 tt/io.go（立装 X 轴、-1）；若用于 AkeMan 改为 YAW_AXIS_Y, 1。
	mpuYawAxis = mpu6050.YAW_AXIS_X
	mpuYawSign = int32(-1)

	// 控制层 YawSign：对齐 tt/config.go（左转 delta 为负，右转 delta 为正）。
	cfgYawSign int32 = 1

	// 默认转向参数：对齐 tt/config.go。
	defaultSpeedPct int16 = 50
	minSpeedPct     int16 = 25
	maxSpeedPct     int16 = 80
	speedStepPct    int16 = 5

	defaultTolCentiDeg int32 = 500 // 5.00°
	maxTolCentiDeg     int32 = 2500
	tolStepCentiDeg    int32 = 100 // 1.00°

	// 停稳测量时长与短路刹车时长。
	settleWaitMs   int64 = 400
	brakePulseMs   int64 = 120
	mpuUpdateMs    int64 = 20 // 与 tt 相同的 50Hz MPU6050 轮询节拍
	loopTickMs     int64 = 10 // 与 tt 相同的 10ms 主循环节拍
	flushPeriodMs  int64 = 100
	dmaAbortMs     int64 = 100
	ps2PeriodTicks int   = 5 // 50ms 读一次 PS2
)

var targetAnglesDeg = [...]int32{45, 90, 180}
var targetTimeoutsMs = [...]int64{1200, 2000, 3500}

type runPhase uint8

const (
	phaseIdle runPhase = iota
	phaseTurning
	phaseBraking
	phaseSettling
)

type turnResult struct {
	valid       bool
	left        bool
	targetDeg   int32
	stopCenti   int32 // 切停瞬间 IMU 角度（0.01°）
	finalCenti  int32 // 停稳后 IMU 角度（0.01°）
	overCenti   int32 // 过冲量 = |final| - |stop|（0.01°）
	elapsedMs   int64
	byIMU       bool
	usedBrake   bool
	speedPct    int16
	tolCentiDeg int32
}

func main() {
	pins := board.Akeman
	board.DisableJTAG()
	for _, p := range [...]machine.Pin{pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2} {
		p.Configure(machine.PinConfig{Mode: machine.PinOutput})
		p.Low()
	}
	time.Sleep(200 * time.Millisecond)

	uart := pins.UART
	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led := pins.LED
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	put(uart, "\r\n[turn_calib] boot reset="+board.TakeResetReason())
	if dwt.Enable() {
		put(uart, "[turn_calib] DWT enabled")
	} else {
		put(uart, "[turn_calib] WARN: DWT failed; PS2 unreliable")
	}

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
	board.DisableJTAG()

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
	show(disp, "TURN CALIB", "MPU init...", "KEEP STILL", "")
	disp.Flush()

	mpu, err := mpu6050.New(i2c)
	if err != nil {
		show(disp, "MPU ERROR", "not found", "check I2C1", "0x68")
		disp.Flush()
		put(uart, "[turn_calib] ERROR: MPU6050 not found at 0x68")
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}
	mpu.SetYawAxis(mpuYawAxis, mpuYawSign)
	if id, err := mpu.WhoAmI(); err == nil {
		put(uart, "[turn_calib] MPU6050 WHO_AM_I=0x"+hexByte(id))
	}
	show(disp, "MPU CALIB", "KEEP STILL 2s", "do not touch", "")
	disp.Flush()
	put(uart, "[turn_calib] MPU6050 calibrating in 2s; keep still...")
	time.Sleep(2 * time.Second)
	mpu.Calibrate()
	if !mpu.Healthy() {
		show(disp, "MPU FAIL", "calib err", "check wiring", "")
		disp.Flush()
		put(uart, "[turn_calib] ERROR: MPU6050 calibration failed")
		for {
			led.Set(!led.Get())
			time.Sleep(200 * time.Millisecond)
		}
	}
	mpu.ResetYaw()
	put(uart, "[turn_calib] MPU6050 calibrated OK (yaw=0.00)")

	// PS2 握手（可选：无手柄时仍可用串口单键 'l'/'r'/'a'/'z'/'b'/'s' 操作）
	pad := ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)
	ps2OK := false
	for try := 0; try < 3; try++ {
		if pad.ConfigGamepad(false, false) == 0 {
			ps2OK = true
			break
		}
		time.Sleep(150 * time.Millisecond)
	}
	if ps2OK {
		put(uart, "[turn_calib] PS2 connected: "+pad.GetControllerType())
	} else {
		put(uart, "[turn_calib] PS2 absent; use UART keys: l/r/a/z/b/+/-/[/]/s")
	}
	put(uart, "[turn_calib] Keys: START=arm O/SEL/s=stop L/R=turn U/D/a=deg TRI/X/+/-=tol L1/R1/[/]=spd R2/b=brk L2/z=zero")

	// 状态变量
	armed := false
	angleIdx := 1 // 默认 90°
	speedPct := defaultSpeedPct
	tolCenti := defaultTolCentiDeg
	useBrake := false

	phase := phaseIdle
	turnLeft := false
	startYaw := int32(0)
	stopYawDelta := int32(0)
	turnStartMs := int64(0)
	phaseStartMs := int64(0)
	turnElapsedMs := int64(0)
	stopByIMU := false
	var lastRes turnResult

	var lastFlushMs int64
	var lastMPUMs int64
	var lastPrintMs int64
	startTime := time.Now()
	tick := 0
	ps2Fails := 0

	startTurn := func(left bool, nowMs int64) {
		if phase != phaseIdle {
			return
		}
		turnLeft = left
		startYaw = mpu.GetYawCentiDeg()
		turnStartMs = nowMs
		phaseStartMs = nowMs
		phase = phaseTurning
		stopByIMU = false
		dir := "R"
		if left {
			dir = "L"
		}
		brk := "COAST"
		if useBrake {
			brk = "BRAKE"
		}
		put(uart, "[turn_calib] START dir="+dir+
			" tgt="+i32toa(targetAnglesDeg[angleIdx])+"deg"+
			" spd="+i16toa(speedPct)+"%"+
			" tol="+fmtCenti(tolCenti)+"deg"+
			" mode="+brk)
	}

	abortStop := func(reason string) {
		m.Stop()
		armed = false
		phase = phaseIdle
		put(uart, "[turn_calib] STOP ("+reason+")")
	}

	for {
		nowMs := time.Since(startTime).Milliseconds()

		// 1. 固定 20ms 更新 MPU6050；转向期间不启动 OLED DMA，避免抢占 I2C1。
		if nowMs-lastMPUMs >= mpuUpdateMs {
			if phase != phaseIdle || !disp.Busy() {
				lastMPUMs = nowMs
				mpu.Update()
			}
		}
		curYaw := mpu.GetYawCentiDeg()

		// 2. 读取 PS2（每 50ms，且仅在 Idle/已连上手柄时读；转向中仍允许按 ○/SELECT 急停）
		if ps2OK && tick%ps2PeriodTicks == 0 {
			if !pad.ReadGamepad(false, 0) {
				ps2Fails++
				if ps2Fails >= 4 {
					abortStop("PS2 lost")
					ps2OK = false
				}
			} else {
				ps2Fails = 0
				if pad.Down(ps2.PSB_CIRCLE) || pad.Down(ps2.PSB_SELECT) {
					abortStop("PS2 O/SELECT")
				} else if pad.Pressed(ps2.PSB_START) {
					if phase == phaseIdle {
						armed = !armed
						if armed {
							put(uart, "[turn_calib] ARMED")
						} else {
							m.Stop()
							put(uart, "[turn_calib] DISARMED")
						}
					}
				} else if phase == phaseIdle {
					if pad.Pressed(ps2.PSB_PAD_UP) {
						angleIdx = (angleIdx + 1) % len(targetAnglesDeg)
						put(uart, "[turn_calib] target="+i32toa(targetAnglesDeg[angleIdx])+"deg")
					} else if pad.Pressed(ps2.PSB_PAD_DOWN) {
						angleIdx = (angleIdx + len(targetAnglesDeg) - 1) % len(targetAnglesDeg)
						put(uart, "[turn_calib] target="+i32toa(targetAnglesDeg[angleIdx])+"deg")
					}
					if pad.Pressed(ps2.PSB_TRIANGLE) {
						tolCenti = clamp32(tolCenti+tolStepCentiDeg, 0, maxTolCentiDeg)
						put(uart, "[turn_calib] tol="+fmtCenti(tolCenti)+"deg ("+i32toa(tolCenti)+")")
					} else if pad.Pressed(ps2.PSB_CROSS) {
						tolCenti = clamp32(tolCenti-tolStepCentiDeg, 0, maxTolCentiDeg)
						put(uart, "[turn_calib] tol="+fmtCenti(tolCenti)+"deg ("+i32toa(tolCenti)+")")
					}
					if pad.Pressed(ps2.PSB_R1) {
						speedPct = clamp16(speedPct+speedStepPct, minSpeedPct, maxSpeedPct)
						put(uart, "[turn_calib] speed="+i16toa(speedPct)+"%")
					} else if pad.Pressed(ps2.PSB_L1) {
						speedPct = clamp16(speedPct-speedStepPct, minSpeedPct, maxSpeedPct)
						put(uart, "[turn_calib] speed="+i16toa(speedPct)+"%")
					}
					if pad.Pressed(ps2.PSB_R2) {
						useBrake = !useBrake
						if useBrake {
							put(uart, "[turn_calib] stopMode=BRAKE")
						} else {
							put(uart, "[turn_calib] stopMode=COAST")
						}
					}
					if pad.Pressed(ps2.PSB_L2) {
						mpu.ResetYaw()
						curYaw = 0
						put(uart, "[turn_calib] yaw reset to 0.00")
					}
					if armed {
						if pad.Pressed(ps2.PSB_PAD_LEFT) {
							startTurn(true, nowMs)
						} else if pad.Pressed(ps2.PSB_PAD_RIGHT) {
							startTurn(false, nowMs)
						}
					}
				}
			}
		}

		// 3. 读取串口单键指令（无手柄也能直接操控）
		for uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				break
			}
			switch b {
			case 's', 'S', ' ':
				abortStop("UART stop")
			case 'l', 'L':
				armed = true
				startTurn(true, nowMs)
			case 'r', 'R':
				armed = true
				startTurn(false, nowMs)
			case 'a', 'A':
				if phase == phaseIdle {
					angleIdx = (angleIdx + 1) % len(targetAnglesDeg)
					put(uart, "[turn_calib] target="+i32toa(targetAnglesDeg[angleIdx])+"deg")
				}
			case '+':
				tolCenti = clamp32(tolCenti+tolStepCentiDeg, 0, maxTolCentiDeg)
				put(uart, "[turn_calib] tol="+fmtCenti(tolCenti)+"deg ("+i32toa(tolCenti)+")")
			case '-':
				tolCenti = clamp32(tolCenti-tolStepCentiDeg, 0, maxTolCentiDeg)
				put(uart, "[turn_calib] tol="+fmtCenti(tolCenti)+"deg ("+i32toa(tolCenti)+")")
			case ']':
				speedPct = clamp16(speedPct+speedStepPct, minSpeedPct, maxSpeedPct)
				put(uart, "[turn_calib] speed="+i16toa(speedPct)+"%")
			case '[':
				speedPct = clamp16(speedPct-speedStepPct, minSpeedPct, maxSpeedPct)
				put(uart, "[turn_calib] speed="+i16toa(speedPct)+"%")
			case 'b', 'B':
				useBrake = !useBrake
				if useBrake {
					put(uart, "[turn_calib] stopMode=BRAKE")
				} else {
					put(uart, "[turn_calib] stopMode=COAST")
				}
			case 'z', 'Z':
				if phase == phaseIdle {
					mpu.ResetYaw()
					curYaw = 0
					put(uart, "[turn_calib] yaw reset to 0.00")
				}
			}
		}

		// 4. 推进转向状态机（严格复现 control/avoid.go 的判据与 TankMix）
		switch phase {
		case phaseIdle:
			m.Stop()

		case phaseTurning:
			targetCenti := targetAnglesDeg[angleIdx] * 100
			reach := targetCenti - tolCenti
			if reach < 0 {
				reach = 0
			}
			delta := (curYaw - startYaw) * cfgYawSign
			reached := false
			if mpu.Healthy() {
				if turnLeft {
					reached = delta <= -reach
				} else {
					reached = delta >= reach
				}
			}
			timedOut := nowMs-turnStartMs >= targetTimeoutsMs[angleIdx]

			if reached || timedOut {
				stopByIMU = reached
				stopYawDelta = delta
				turnElapsedMs = nowMs - turnStartMs
				phaseStartMs = nowMs
				if useBrake {
					m.Brake()
					phase = phaseBraking
				} else {
					m.Stop()
					phase = phaseSettling
				}
			} else {
				l, r := control.TankMix(speedPct, turnLeft)
				m.SetSpeed(l, r)
			}

		case phaseBraking:
			m.Brake()
			if nowMs-phaseStartMs >= brakePulseMs {
				m.Stop()
				phaseStartMs = nowMs
				phase = phaseSettling
			}

		case phaseSettling:
			m.Stop()
			if nowMs-phaseStartMs >= settleWaitMs {
				finalDelta := (curYaw - startYaw) * cfgYawSign
				over := abs32(finalDelta) - abs32(stopYawDelta)
				lastRes = turnResult{
					valid:       true,
					left:        turnLeft,
					targetDeg:   targetAnglesDeg[angleIdx],
					stopCenti:   stopYawDelta,
					finalCenti:  finalDelta,
					overCenti:   over,
					elapsedMs:   turnElapsedMs,
					byIMU:       stopByIMU,
					usedBrake:   useBrake,
					speedPct:    speedPct,
					tolCentiDeg: tolCenti,
				}
				reportResult(uart, lastRes)
				phase = phaseIdle
			}
		}

		// 5. 仅在空闲时刷新 OLED（避免转向中与 MPU6050 争抢 I2C1）
		if phase == phaseIdle {
			renderOLED(disp, armed, targetAnglesDeg[angleIdx], speedPct, tolCenti, useBrake, curYaw, lastRes)
			tryFlush(disp, &lastFlushMs, nowMs)
		}

		// 空闲时每秒打印当前实时 Yaw，方便手转 90°/360° 核对陀螺精度与符号
		if phase == phaseIdle && nowMs-lastPrintMs >= 1000 {
			lastPrintMs = nowMs
			put(uart, "[turn_calib] idle yaw="+fmtCenti(curYaw)+"deg"+
				" tgt="+i32toa(targetAnglesDeg[angleIdx])+"deg"+
				" spd="+i16toa(speedPct)+"%"+
				" tol="+fmtCenti(tolCenti)+"deg")
		}

		if tick%25 == 0 {
			led.Set(!led.Get())
		}
		tick++
		time.Sleep(time.Duration(loopTickMs) * time.Millisecond)
	}
}

func reportResult(uart *machine.UART, r turnResult) {
	dir := "R"
	expectedSign := int32(1)
	if r.left {
		dir = "L"
		expectedSign = -1
	}
	reason := "TIMEOUT"
	if r.byIMU {
		reason = "IMU"
	}
	brk := "COAST"
	if r.usedBrake {
		brk = "BRAKE"
	}
	errCenti := r.finalCenti - expectedSign*r.targetDeg*100

	put(uart, "[turn_calib] DONE reason="+reason+
		" dir="+dir+
		" tgt="+i32toa(r.targetDeg)+"deg"+
		" stop="+fmtCenti(r.stopCenti)+"deg"+
		" final="+fmtCenti(r.finalCenti)+"deg"+
		" err="+fmtCenti(errCenti)+"deg"+
		" overshoot="+fmtCenti(r.overCenti)+"deg"+
		" ms="+i32toa(int32(r.elapsedMs))+
		" spd="+i16toa(r.speedPct)+"%"+
		" tol="+i32toa(r.tolCentiDeg)+
		" mode="+brk)

	if !r.byIMU {
		if abs32(r.finalCenti) < 1000 {
			put(uart, "[turn_calib] WARN: yaw barely changed (<10deg) — check MPU yawAxis (X/Y/Z) or I2C wiring!")
		} else if (r.left && r.finalCenti > 0) || (!r.left && r.finalCenti < 0) {
			put(uart, "[turn_calib] WARN: yaw sign REVERSED! flip mpu.SetYawAxis sign or cfg.YawSign!")
		} else {
			put(uart, "[turn_calib] WARN: timed out before reaching target — increase TankTurnSpeedPct or Turn*TimeoutMs.")
		}
		return
	}

	// 若由 IMU 触发停机，给出建议提前量（若地面实际角与 final 一致，tol 约等于惯性过冲）
	suggestedTol := r.overCenti
	if suggestedTol < 0 {
		suggestedTol = 0
	}
	put(uart, "[turn_calib] SUGGEST: if ground angle matches IMU final, set TurnToleranceCentiDeg≈"+
		i32toa(suggestedTol)+" ("+fmtCenti(suggestedTol)+"deg); else check IMU mount tilt/scale.")
}

func renderOLED(disp *oled.Device, armed bool, tgtDeg int32, spd int16, tolCenti int32, useBrake bool, curYaw int32, res turnResult) {
	st := "DIS"
	if armed {
		st = "ARM"
	}
	bm := "C"
	if useBrake {
		bm = "B"
	}
	l0 := st + " " + i32toa(tgtDeg) + " S" + i16toa(spd) + " " + bm
	l1 := "Y:" + fmtCenti(curYaw) + " t" + i32toa(tolCenti/100)
	l2 := "L/R:go U/D:deg"
	l3 := "L2:0 R2:C/B"
	if res.valid {
		tag := "TO"
		if res.byIMU {
			tag = "OK"
		}
		l2 = "F:" + fmtCenti(res.finalCenti) + " O:" + fmtCenti(res.overCenti)
		l3 = tag + " " + i32toa(int32(res.elapsedMs)) + "ms stp:" + i32toa(res.stopCenti/100)
	}
	show(disp, l0, l1, l2, l3)
}

func tryFlush(disp *oled.Device, lastFlushMs *int64, nowMs int64) {
	if disp.Busy() {
		if *lastFlushMs != 0 && nowMs-*lastFlushMs >= dmaAbortMs {
			oled.AbortDMA()
		} else {
			return
		}
	}
	if nowMs-*lastFlushMs < flushPeriodMs {
		return
	}
	if disp.FlushAsync() {
		*lastFlushMs = nowMs
	}
}

func show(disp *oled.Device, a, b, c, d string) {
	disp.Clear()
	disp.ShowLine(0, a)
	disp.ShowLine(1, b)
	disp.ShowLine(2, c)
	disp.ShowLine(3, d)
}

func put(uart *machine.UART, s string) {
	uart.Write([]byte(s))
	uart.Write([]byte("\r\n"))
}

// fmtCenti 把 0.01° 格式化为带两位小数的字符串，如 -9050 → "-90.50"。
func fmtCenti(v int32) string {
	sign := ""
	if v < 0 {
		sign = "-"
		v = -v
	}
	deg := v / 100
	frac := v % 100
	f1 := byte('0' + frac/10)
	f2 := byte('0' + frac%10)
	return sign + i32toa(deg) + "." + string([]byte{f1, f2})
}

func hexByte(b byte) string {
	const t = "0123456789ABCDEF"
	return string([]byte{t[b>>4], t[b&0x0F]})
}

func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}

func clamp16(v, lo, hi int16) int16 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}

func clamp32(v, lo, hi int32) int32 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}

func i16toa(v int16) string { return textfmt.Itoa(int(v)) }
func i32toa(v int32) string { return textfmt.Itoa(int(v)) }
