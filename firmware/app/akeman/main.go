// Command akeman 是 AkeMan（PCB V2 完整版）固件入口：阿克曼底盘 + PCA9685
// 转向舵机、五路循迹、前向红外、扫描式 HC-SR04 声呐、MPU6050 偏航陀螺和
// PS2 手柄。
// 时序：全部工作跑在单一 10ms 主循环里（含 IWDG 硬件看门狗喂狗）；唯一额外的
// goroutine 只把 UART 字节解码成协议帧，I2C/UART 写都发生在主循环。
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
	apprun.BootSequence(uart, led, "\r\n[STM32] AkeMan firmware booting\r\n")

	setup()
	configurePS2()
	calibrateMPU()

	st := control.NewState(cfg)
	var mailbox protocol.Mailbox
	handler := comm.NewHandler()
	go uartReceiverTask(&mailbox)

	// 硬件看门狗放在启动校准之后开启，主循环每 10ms 喂狗，卡死超过 1s 自动复位。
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

		frame := control.Update(&st, in, cfg, nowMs)

		stopped := batch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		if stopped {
			clearHostOverrides()
		}
		ApplyDrive(&st, frame)
		if !stopped && st.Armed == prevArmed && st.Mode == prevMode {
			for i := 0; i < batch.ActionN; i++ {
				ApplyAction(batch.Actions[i])
			}
		}

		for i := 0; i < batch.ReplyN; i++ {
			if batch.Replies[i].Valid {
				writeFrame(batch.Replies[i].Frame)
			}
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
