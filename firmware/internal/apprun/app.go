//go:build tinygo

package apprun

import (
	"time"

	"github.com/zombie-k/tinygo/firmware/board"
	"github.com/zombie-k/tinygo/firmware/comm"
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/motor"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// 四套固件统一共享的 10ms 主循环分频、超时与声呐静音窗常量（全车零差异）。
const (
	ps2ReadTicks      uint32 = 5 // 50ms：PS2 快读
	irReadTicks       uint32 = 5 // 50ms：前向 IR 开关 GPIO 轮询
	sonarTriggerTicks uint32 = 6 // 60ms：满足 HC-SR04 ≥60ms 周期并错开 50ms PS2 拍
	mpuUpdateTicks    uint32 = 2 // 20ms：MPU6050 采样与偏航积分
	encoderReadTicks  uint32 = 5 // 50ms：有编码器车型的正交增量采样（无编码器车型仍走 10ms 开环斜坡）

	ps2ReconfigIntervalMs int64 = 1000                   // PS2 离线重连探测基础退避间隔（指数退避至 8×）
	ps2FailLimit          uint8 = control.PS2_FAIL_LIMIT // 连续 3 个坏包判接收机掉线（与 control 同源）
	telemetryIntervalMs   int64 = 100                    // 串口遥测发送周期（10Hz）
	drawIntervalMs        int64 = 250                    // OLED 帧缓冲重绘周期（4Hz）
	flushIntervalMs       int64 = 50                     // OLED DMA 整帧刷新最小间隔（传输约 23ms）
	dmaAbortMs            int64 = 100                    // OLED 单次 DMA 超时强断门限（防锁死 I2C1）
	mpuCalibrateDelayMs   int64 = 2000                   // 上电 MPU6050 静止等待校准延时
	sonarServoBaseMs      int64 = 20                     // 声呐舵机跨角基础静音窗（50Hz PWM 对齐）
	sonarServoMsPerDeg    int64 = 2                      // 声呐舵机每度附加静音窗（ms/deg）
	sonarMuteMaxMs        int64 = 220                    // 声呐单次静音窗上限
)

// AppSpec 声明一辆车的完整硬件能力与标定参数；
// 由各 firmware/app/*/main.go 静态实例提供，避免堆分配与跨车型行为漂移。
type AppSpec struct {
	Name       string // OLED 首行与日志显示的短车型名（如 "AkeMan" / "Follow"）
	Version    string // OLED 末行显示的固件版本号（如 "v2.0"）
	BootBanner string // 上电串口打印的启动横幅文本（含 \r\n）
	BootOLED   string // 可选：上电初始化完成前在 OLED 第 0 行立即显示的引导提示；空串不额外刷屏

	Pins         board.Pins     // 板级硬件引脚与外设映射（UART/I2C/电机/编码器/PS2/传感器）
	Config       control.Config // 纯控制层能力矩阵、安全阈值、PID、云台与速度环标定
	MotorCalib   motor.Calib    // TB6612 左右轮极性、死区与最大占空比标定
	MotorHasSTBY bool           // 硬件是否引出 TB6612 STBY 使能脚（false 表示 STBY 硬件常拉高）

	SonarServoChan   uint8 // 声呐扫描舵机对应的 PCA9685 通道号（0..15）
	SonarServoTrimNs int32 // 声呐扫描舵机机械中位微调（ns，线性平移脉宽并夹在 0.5–2.5ms；0 表示默认 90°=1.5ms）
	PauseOLEDOnAvoid bool  // 避障扫描期间是否暂停启动新 OLED DMA 刷新，降低 I2C1 竞争（仍保持超时强断看门狗）

	IMUYawAxis uint8 // MPU6050 竖直偏航积分轴（mpu6050.YAW_AXIS_X / Y / Z，取决于模块安装朝向）
	IMUYawSign int32 // 偏航角方向符号（+1 或 -1，0 视为 +1），统一约定车体右转/左转正负

	SteeringServoChan uint8 // 前轮转向舵机对应的 PCA9685 通道号（仅 CAP_STEER_SERVO 生效）
	GimbalPitchChan   uint8 // 二维云台俯仰舵机对应的 PCA9685 通道号（仅 CAP_GIMBAL 生效）
	GimbalYawChan     uint8 // 二维云台水平舵机对应的 PCA9685 通道号（仅 CAP_GIMBAL 生效）
}

// App 是四套 STM32 固件统一的静态运行时容器（声明为包级 var 置于 BSS，零堆分配）。
type App struct {
	State       control.State                  // 控制层状态机（模式、安全锁存、PID/避障/速度环/云台）
	Mailbox     protocol.Mailbox               // UART RX goroutine -> 主循环的无锁 SPSC 帧邮箱
	Handler     comm.Handler                   // 上位机协议命令处理器（含 Offboard 驾驶指令锁存）
	Frames      [comm.MAX_BATCH]protocol.Frame // 单拍从邮箱弹出的普通请求帧复用缓冲（避免栈上大数组拷贝）
	Batch       comm.Batch                     // 单拍命令批处理输出（响应帧、延迟硬件动作、主机驾驶快照）
	Peripherals Peripherals                    // 全部板载外设句柄与传感器/输出缓存
}

// Run 执行完整的上电引导、外设装配、可选 MPU 校准与 10ms 主控制循环（含 2500ms IWDG）。
// caps 必须由调用方以编译期常量传入，触发 TinyGo/LLVM 常量折叠与 DCE，裁剪未装配外设代码。
func (a *App) Run(caps control.Caps, spec *AppSpec) {
	BootSequence(spec.Pins.UART, spec.Pins.LED, spec.BootBanner)

	a.State = control.NewStateWithCaps(spec.Config, caps)
	a.Peripherals.Setup(caps, spec, &a.State)
	a.Peripherals.PS2.Configure()
	if caps&control.CAP_IMU != 0 {
		a.Peripherals.MPUCalibrated = CalibrateMPU(spec.Pins.UART, a.Peripherals.MPU, mpuCalibrateDelayMs)
	}

	go UARTReceiverTask(spec.Pins.UART, &a.Mailbox)

	// 标称 2500ms（按 STM32F103 LSI 最快 60kHz 仍保证 ≥1660ms 余量，覆盖最坏 PS2 Reconfigure 阻塞）。
	board.EnableWatchdog(2500)

	grid := NewTickGrid(10 * time.Millisecond)
	var tick uint32
	var telemetrySeq uint8
	lastTelemetryMs := -telemetryIntervalMs

	for {
		nowMs := grid.Next()
		board.FeedWatchdog()

		in := a.Peripherals.ReadInputs(caps, spec, tick, nowMs)

		n, extraStop, hasExtraStop := DrainMailboxWithStop(&a.Mailbox, &a.Frames)
		a.Handler.HandleBatchWithStopInto(&a.Batch, a.Frames[:n], extraStop, hasExtraStop, &a.State, spec.Config, nowMs)
		in.Host = a.Batch.Host
		in.SuppressStart = a.Batch.Stop

		prevArmed, prevMode := a.State.Armed, a.State.Mode
		frame := control.UpdateWithCaps(&a.State, in, spec.Config, caps, nowMs)

		stopped := a.Batch.Stop || frame.Flags&control.FLAG_STOPPED != 0
		if stopped || frame.Flags&control.FLAG_CENTER_PERIPH != 0 {
			a.Peripherals.ClearHostOverrides(caps, spec, &a.State)
		}
		a.Peripherals.ApplyDrive(caps, spec, &a.State, frame)
		if !stopped && a.State.Armed == prevArmed && a.State.Mode == prevMode {
			for i := 0; i < a.Batch.ActionN; i++ {
				a.Peripherals.ApplyAction(caps, spec, &a.State, a.Batch.Actions[i])
			}
		}

		for i := 0; i < a.Batch.ReplyN; i++ {
			if a.Batch.Replies[i].Valid {
				WriteFrame(spec.Pins.UART, a.Batch.Replies[i].Frame)
			}
		}

		a.Peripherals.PS2.Recover(nowMs, ps2ReconfigIntervalMs, a.State.Mode, a.State.Armed)

		if nowMs-lastTelemetryMs >= telemetryIntervalMs {
			lastTelemetryMs = nowMs
			if a.State.TelemetryEnabled {
				a.Peripherals.SendTelemetry(caps, spec, &a.State, telemetrySeq)
				telemetrySeq++
			}
		}

		allowDisplay := !spec.PauseOLEDOnAvoid || a.State.Avoid.Phase == control.AVOID_IDLE
		if a.Peripherals.Disp.BeginTick(nowMs, drawIntervalMs, dmaAbortMs, allowDisplay) {
			DrawOLED(caps, a.Peripherals.Disp.Dev, &a.State, spec, &a.Peripherals)
		}
		a.Peripherals.Disp.EndTick(nowMs, flushIntervalMs, allowDisplay)

		if tick%50 == 0 {
			spec.Pins.LED.Set(!spec.Pins.LED.Get())
		}
		tick++
	}
}
