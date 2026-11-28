//go:build tinygo

// Command follow 是行人跟随的差速固件：组装电机、超声（三点中值滤波）、红外、
// PS2、PCA9685 云台与共享 apprun 运行时，并启用 IWDG 硬件看门狗。
package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/internal/apprun"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

var (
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
	apprun.BootSequence(uart, led, "\r\n[STM32] follow firmware booting\r\n")

	setup()
	configurePS2()

	st := control.NewState(cfg)
	var mailbox protocol.Mailbox
	handler := comm.NewHandler()
	go uartReceiverTask(&mailbox)

	board.EnableWatchdog(1000)

	grid := apprun.NewTickGrid(10 * time.Millisecond)
	var tick uint32
	lastTelemetryMs := int64(-TELEMETRY_INTERVAL_MS)

	for {
		nowMs := grid.Next()
		board.FeedWatchdog()

		in := ReadInputs(tick, nowMs)

		var frames [comm.MAX_BATCH]protocol.Frame
		n := apprun.DrainMailbox(&mailbox, &frames)
		prevArmed, prevMode := st.Armed, st.Mode

		batch := handler.HandleBatch(frames[:n], &st, cfg, nowMs)
		in.Host = batch.Host
		in.SuppressStart = batch.Stop

		// 门控改的是这一拍交给 Update 的油门，不改 comm 里锁存的原命令。
		obstacle := false
		if st.Mode == control.MODE_LINK && in.Host.DriveSet && !in.Host.WheelSet {
			th, turn, hit := GateDrive(in.Host.Throttle, in.Host.Turn,
				in.IRLeft, in.IRRight, in.SonarMM, in.SonarValid,
				cfg.IRThrottleLimit, cfg.ObstacleDistThresholdMM)
			in.Host.Throttle = th
			in.Host.Turn = turn
			obstacle = hit
		}

		frame := control.Update(&st, in, cfg, nowMs)
		if obstacle {
			frame.Flags |= control.FLAG_OBSTACLE
		}

		stopped := batch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		if stopped {
			clearHostPitch()
		}
		ApplyDrive(&st, frame)
		if !stopped && st.Armed == prevArmed && st.Mode == prevMode {
			for i := 0; i < batch.ActionN; i++ {
				ApplyAction(batch.Actions[i])
			}
		}
		if batch.ReplyN > 0 {
			flushReplies(&batch)
		}
		servicePS2Recovery(nowMs, st.Armed)
		if nowMs-lastTelemetryMs >= TELEMETRY_INTERVAL_MS {
			lastTelemetryMs = nowMs
			if st.TelemetryEnabled {
				SendTelemetry(&st, telemetrySeq)
				telemetrySeq++
			}
		}
		ServiceDisplay(nowMs, &st)
		if tick%50 == 0 {
			led.Set(!led.Get())
		}
		tick++
	}
}
