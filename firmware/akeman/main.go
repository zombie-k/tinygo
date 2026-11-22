// Command akeman is the full PCB V2 firmware: Ackermann steering with a
// PCA9685 servo, five-way line tracking, front IR, scanning HC-SR04 sonar, an
// MPU6050 yaw gyro and a PS2 remote. Everything runs from one 10ms loop; the
// only other goroutine decodes UART bytes into the protocol mailbox.
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/comm"
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

var (
	// hw is also read by ui.Draw, which must stay free of direct I2C.
	hw *hardware

	uart = pins.UART
	led  = pins.LED
)

func init() {
	board.DisableJTAG()

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()
}

func main() {
	time.Sleep(time.Second)
	for i := 0; i < 6; i++ {
		led.Set(!led.Get())
		time.Sleep(100 * time.Millisecond)
	}
	uart.Write([]byte("\r\n[STM32] AkeMan firmware booting\r\n"))

	if dwt.Enable() {
		uart.Write([]byte("[STM32] DWT enabled\r\n"))
	}

	hw = newHardware()
	hw.configurePS2()
	hw.calibrateMPU()

	st := control.NewState(cfg)

	var mailbox protocol.Mailbox
	handler := comm.NewHandler()
	go uartReceiverTask(&mailbox)

	// Fixed-rate 10ms loop on top of time.Sleep: a time.Ticker channel of
	// time.Time pulls in the whole zoneinfo/formatting runtime on this target,
	// which does not fit the flash budget. Missing more than one period skips
	// the missed ticks and resumes on a fresh grid, matching a ticker whose
	// channel holds one pending tick; the loop never catches up in bursts.
	start := time.Now()
	period := 10 * time.Millisecond
	next := start

	var tick uint32
	lastTelemetryMs := int64(-telemetryIntervalMs)

	for {
		next = next.Add(period)
		if d := next.Sub(time.Now()); d > 0 {
			time.Sleep(d)
		} else if d <= -period {
			next = time.Now().Add(period)
		}
		nowMs := time.Now().Sub(start).Milliseconds()

		// 1) Inputs.
		in := hw.ReadInputs(tick, nowMs)

		// 2) Commands: drain at most four frames, apply them through the
		//    pure handler and persist the host snapshot for the safety gate.
		var frames [4]protocol.Frame
		n := 0
		for n < len(frames) {
			f, ok := mailbox.Pop()
			if !ok {
				break
			}
			frames[n] = f
			n++
		}
		batch := handler.HandleBatch(frames[:n], &st, cfg, nowMs)
		in.Host = batch.Host

		// 3) Control. Remember the safety state the batch was accepted in:
		// a PS2 SELECT or mode key can disarm/switch mode inside Update.
		prevArmed, prevMode := st.Armed, st.Mode
		frame := control.Update(&st, in, cfg, nowMs)

		// 4) Actuators, then deferred host actions so servo commands win.
		// If this tick disarmed the car or changed mode (PS2 SELECT, mode
		// keys, Link timeout), skip the whole action batch: the actions were
		// accepted before the transition and would move a servo after the
		// safety centre, and a steering action would re-latch a persistent
		// host override on a now-disarmed car.
		hw.ApplyDrive(&st, frame)
		if !(prevArmed && !st.Armed) && st.Mode == prevMode {
			for i := 0; i < batch.ActionN; i++ {
				hw.ApplyAction(batch.Actions[i])
			}
		}

		// 5) Replies (main loop is the only UART writer).
		for i := 0; i < batch.ReplyN; i++ {
			if batch.Replies[i].Valid {
				hw.writeFrame(batch.Replies[i].Frame)
			}
		}

		// 6) Slow-path PS2 recovery: only while disarmed, at most once a
		//    second.
		hw.servicePS2Recovery(nowMs, st.Armed)

		// 7) Telemetry at 100ms.
		if nowMs-lastTelemetryMs >= telemetryIntervalMs {
			lastTelemetryMs = nowMs
			if st.TelemetryEnabled {
				hw.SendTelemetry(&st, hw.telemetrySeq)
				hw.telemetrySeq++
			}
		}

		// 8) Display (after control and communication).
		hw.ServiceDisplay(nowMs, &st)

		tick++
	}
}

// uartReceiverTask is the single UART reader. It only feeds the protocol
// decoder and publishes complete frames to the mailbox: no hardware access,
// no UART writes, no control state.
func uartReceiverTask(mailbox *protocol.Mailbox) {
	decoder := protocol.NewDecoder()
	for {
		if uart.Buffered() == 0 {
			time.Sleep(time.Millisecond)
			continue
		}
		b, err := uart.ReadByte()
		if err != nil {
			time.Sleep(time.Millisecond)
			continue
		}
		if f, ok := decoder.Feed(b); ok {
			mailbox.Push(f)
		}
	}
}
