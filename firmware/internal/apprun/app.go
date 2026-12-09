//go:build tinygo

package apprun

import (
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// AppExtension 提供车型特化扩展钩子（如 follow 的二维云台）；零值/nil 表示标准底盘。
type AppExtension struct {
	OnSetup          func(p *Peripherals)
	OnClearOverrides func()
	OnApplyDrive     func(p *Peripherals, st *control.State, in control.Inputs, f control.DriveFrame)
	OnApplyAction    func(p *Peripherals, a comm.Action) bool
	ServoTelemetry   func(base ServoSnapshot) ServoSnapshot
	DrawOLED         func(d *oled.Device, st *control.State, spec *AppSpec, p *Peripherals)
}

// AppSpec 声明一辆车的完整硬件能力、标定参数与调度周期；由各 firmware/app/<car> 静态提供。
type AppSpec struct {
	Name       string
	Version    string
	BootBanner string
	BootOLED   string

	Pins         board.Pins
	Config       control.Config
	MotorCalib   motor.Calib
	MotorHasSTBY bool

	HasLine          bool
	HasIR            bool
	HasSonarServoPWM bool
	SonarServoChan   uint8
	PauseOLEDOnAvoid bool

	IMUYawAxis     uint8
	IMUYawSign     int32
	MPUCalibrateMs int64

	SteeringServoChan uint8

	PS2ReadTicks          uint32
	IRReadTicks           uint32
	SonarTriggerTicks     uint32
	MPUUpdateTicks        uint32
	EncoderReadTicks      uint32
	PS2ReconfigIntervalMs int64
	PS2FailLimit          uint8
	TelemetryIntervalMs   int64
	DrawIntervalMs        int64
	FlushIntervalMs       int64
	DMAAbortMs            int64
	SonarServoBaseMs      int64
	SonarServoMsPerDeg    int64
	SonarMuteMaxMs        int64

	Ext *AppExtension
}

func (s *AppSpec) applyDefaults() {
	if s.PS2ReadTicks == 0 {
		s.PS2ReadTicks = 5
	}
	if s.IRReadTicks == 0 {
		s.IRReadTicks = 5
	}
	if s.SonarTriggerTicks == 0 {
		s.SonarTriggerTicks = 6
	}
	if s.MPUUpdateTicks == 0 {
		s.MPUUpdateTicks = 2
	}
	if s.EncoderReadTicks == 0 {
		s.EncoderReadTicks = 5
	}
	if s.PS2ReconfigIntervalMs == 0 {
		s.PS2ReconfigIntervalMs = 1000
	}
	if s.PS2FailLimit == 0 {
		s.PS2FailLimit = 3
	}
	if s.TelemetryIntervalMs == 0 {
		s.TelemetryIntervalMs = 100
	}
	if s.DrawIntervalMs == 0 {
		s.DrawIntervalMs = 250
	}
	if s.FlushIntervalMs == 0 {
		s.FlushIntervalMs = 50
	}
	if s.DMAAbortMs == 0 {
		s.DMAAbortMs = 100
	}
	if s.MPUCalibrateMs == 0 {
		s.MPUCalibrateMs = 2000
	}
	if s.SonarServoBaseMs == 0 {
		s.SonarServoBaseMs = 20
	}
	if s.SonarServoMsPerDeg == 0 {
		s.SonarServoMsPerDeg = 2
	}
	if s.SonarMuteMaxMs == 0 {
		s.SonarMuteMaxMs = 220
	}
}

// App 是四套 STM32 固件统一的静态运行时容器（声明为包级 var 置于 BSS，零堆分配）。
type App struct {
	spec        *AppSpec
	State       control.State
	Mailbox     protocol.Mailbox
	Handler     comm.Handler
	Frames      [comm.MAX_BATCH]protocol.Frame
	Batch       comm.Batch
	Peripherals Peripherals
}

// Run 执行完整的上电引导、外设装配、可选 MPU 校准与 10ms 主控制循环（含 2500ms IWDG）。
func (a *App) Run(spec *AppSpec) {
	spec.applyDefaults()
	a.spec = spec

	BootSequence(spec.Pins.UART, spec.Pins.LED, spec.BootBanner)

	a.Peripherals.Setup(spec)
	a.Peripherals.PS2.Configure()
	if spec.Config.HasIMU {
		a.Peripherals.MPUCalibrated = CalibrateMPU(spec.Pins.UART, a.Peripherals.MPU, spec.MPUCalibrateMs)
	}

	a.State = control.NewState(spec.Config)
	go UARTReceiverTask(spec.Pins.UART, &a.Mailbox)

	// 标称 2500ms（按 STM32F103 LSI 最快 60kHz 仍保证 ≥1660ms 余量，覆盖最坏 PS2 Reconfigure 阻塞）。
	board.EnableWatchdog(2500)

	grid := NewTickGrid(10 * time.Millisecond)
	var tick uint32
	var telemetrySeq uint8
	lastTelemetryMs := -spec.TelemetryIntervalMs

	for {
		nowMs := grid.Next()
		board.FeedWatchdog()

		in := a.Peripherals.ReadInputs(spec, tick, nowMs)

		n, extraStop, hasExtraStop := DrainMailboxWithStop(&a.Mailbox, &a.Frames)
		a.Handler.HandleBatchWithStopInto(&a.Batch, a.Frames[:n], extraStop, hasExtraStop, &a.State, spec.Config, nowMs)
		in.Host = a.Batch.Host
		in.SuppressStart = a.Batch.Stop

		prevArmed, prevMode := a.State.Armed, a.State.Mode
		frame := control.Update(&a.State, in, spec.Config, nowMs)

		stopped := a.Batch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		if stopped {
			a.Peripherals.ClearHostOverrides(spec)
		}
		a.Peripherals.ApplyDrive(spec, &a.State, frame)
		if !stopped && a.State.Armed == prevArmed && a.State.Mode == prevMode {
			for i := 0; i < a.Batch.ActionN; i++ {
				a.Peripherals.ApplyAction(spec, a.Batch.Actions[i])
			}
		}

		for i := 0; i < a.Batch.ReplyN; i++ {
			if a.Batch.Replies[i].Valid {
				WriteFrame(spec.Pins.UART, a.Batch.Replies[i].Frame)
			}
		}

		a.Peripherals.PS2.Recover(nowMs, spec.PS2ReconfigIntervalMs, a.State.Mode, a.State.Armed, board.FeedWatchdog)

		if nowMs-lastTelemetryMs >= spec.TelemetryIntervalMs {
			lastTelemetryMs = nowMs
			if a.State.TelemetryEnabled {
				a.Peripherals.SendTelemetry(spec, &a.State, telemetrySeq)
				telemetrySeq++
			}
		}

		a.Peripherals.ServiceDisplay(spec, nowMs, &a.State, a.drawOLED)

		if tick%50 == 0 {
			spec.Pins.LED.Set(!spec.Pins.LED.Get())
		}
		tick++
	}
}

func (a *App) drawOLED(d *oled.Device, st *control.State) {
	if a.spec.Ext != nil && a.spec.Ext.DrawOLED != nil {
		a.spec.Ext.DrawOLED(d, st, a.spec, &a.Peripherals)
		return
	}
	DrawStandardOLED(d, st, a.spec, &a.Peripherals)
}
