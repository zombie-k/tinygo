// hardware.go 汇总 Arcade 的全部外设与执行器写入点：L298N 双电机、PCA9685
// 声呐舵机、五路循迹、HC-SR04、PS2、编码器与 OLED；没有转向舵机、IR 和 IMU。
// 总线：I2C1 400kHz，OLED(0x3C)、PCA9685(0x40) 共享；所有 I2C/UART 写都在
// 主循环 goroutine，接收 goroutine 只解码协议帧。
// 时序：ReadInputs 按 tick 分频采样；ApplyDrive 是唯一电机驱动写入点。
// 安全：电机受 Armed && !Failsafe 门控；未调参时声呐舵机保持安全中位，
// 上位机覆盖只在允许调参（未武装或 Link）时生效。

package main

import (
	"machine"
	"time"

	"github.com/zombie-k/tinygo/firmware/internal/board"
	"github.com/zombie-k/tinygo/firmware/internal/comm"
	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/encoder"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/motor"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/tracking"
	"github.com/zombie-k/tinygo/firmware/internal/drivers/ultrasonic"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"tinygo.org/x/drivers/pca9685"
)

// hardware 汇总 Arcade 的外设句柄、执行器写入缓存与采样状态。
type hardware struct {
	uart *machine.UART
	led  machine.Pin

	ps2           *ps2.PlayStation
	ps2Present    bool   // 接收机已完成握手；只有 false 时才允许重新握手
	ps2OK         bool   // 最近一次快读有效；作为 PS2Input.Present 上报
	ps2FailCount  uint8  // 连续坏包数；封顶 ps2FailLimit
	ps2Buttons    uint16 // 最近有效包的按键电平；非读取拍沿用
	ps2Pressed    uint16 // 仅读取拍生成的按下边沿
	ps2LX, ps2LY  int16
	ps2RX, ps2RY  int16
	lastPS2Config int64 // 上次慢恢复握手的时间，用于 1s 限流

	sonarMM int32 // 最近一次成功回波距离（mm）
	sonarMs int64 // 该回波被 Take 的时间；用于 150ms 有效窗

	line [5]bool // 逻辑值：true=压线（已从低有效原始电平取反）

	encLeft, encRight *encoder.HardwareEncoder
	encL, encR        int16 // counts/s，已饱和到 int16

	motor   *motor.L298N
	pca     pca9685.Dev
	servo   *servo.Controller
	tracker *tracking.Tracker

	// 声呐舵机写缓存：值未变化时跳过共享 I2C 上的重复事务。
	lastSonarAngle int16
	sonarAngleSet  bool

	// 上位机声呐覆盖：在允许调参（!Armed 或 Link）期间跨拍保持，避免显式
	// 位置命令被下一拍驾驶帧/安全回中抹掉。
	hostSonarAngle  int16
	hostSonarActive bool

	// 上一拍安全状态：用于在“失去调参权限”的瞬间清除上面的覆盖，且只清一次。
	lastMode     control.Mode
	lastArmed    bool
	lastFailsafe bool
	lastReason   control.FailsafeReason

	display      *oled.Device
	displayOK    bool
	displayFails uint8 // 连续失败页数；成功一页即清零
	lastDrawMs   int64
	lastFlushMs  int64
	displayPage  int // 轮询刷新起点

	lastInputs   control.Inputs // 供遥测/UI 的快照
	lastFrame    control.DriveFrame
	telemetrySeq uint8
}

// newHardware 构造并配置全部外设。DWT 必须已由 main 启用（超声/PS2 依赖它）；
// PS2 握手留给 configurePS2，因为缺手柄不致命。
func newHardware() *hardware {
	h := &hardware{
		uart:        pins.UART,
		led:         pins.LED,
		lastDrawMs:  -drawIntervalMs, // 负初值让第一拍就绘制
		lastFlushMs: -flushIntervalMs,
	}

	// init 已配置过 LED，这里重复配置以保持构造函数自包含。
	h.led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	h.led.High()

	// 电机 PWM 走 TIM4（100Hz），上电先滑行停车。
	h.motor = motor.NewL298N(board.MotorPWMTimer,
		pins.PWMA, pins.PWMB,
		pins.AIN1, pins.AIN2, pins.BIN1, pins.BIN2)
	h.motor.Stop()

	// 五路循迹引脚全部配置为上拉输入。
	h.tracker = tracking.NewTracker(
		pins.Tracking1, pins.Tracking2, pins.Tracking3,
		pins.Tracking4, pins.Tracking5)

	// 左编码器 TIM3（PA6/PA7）、右编码器 TIM2（PA1/PA0），与 PCB V2 接线
	// 一致；硬件按正交模式 3 做 4 倍频解码。
	h.encLeft = encoder.NewHardwareEncoder(3, pins.EncLA, pins.EncLB)
	h.encRight = encoder.NewHardwareEncoder(2, pins.EncRA, pins.EncRB)

	// 注册回波中断并触发第一次测距；DWT 未启用时 Trigger 为空操作。
	ultrasonic.Register(pins.Trig, pins.Echo)
	ultrasonic.Trigger()

	// PS2 四线串行接口；此时只建对象，握手在 configurePS2。
	h.ps2 = ps2.NewPlayStation(pins.PS2CLK, pins.PS2SEL, pins.PS2CMD, pins.PS2DAT)

	// 共享 I2C1：400kHz 是 OLED/PCA9685 的公共上限。
	machine.I2C1.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       pins.I2CSCL,
		SDA:       pins.I2CSDA,
	})
	// 上电后给 PCA9685/OLED 一点稳定时间再访问。
	time.Sleep(50 * time.Millisecond)

	h.pca = pca9685.New(machine.I2C1, 0x40)
	h.pca.Configure(pca9685.PWMConfig{Period: servo.PeriodNs})
	h.servo = servo.New(&h.pca)
	// 只有声呐舵机（通道 1）；上电先回正前方 90°，同时预热写缓存，
	// 首拍不会重复写相同角度。
	h.setSonarAngle(90)

	// OLED 在 0x3C；Init 失败只关闭显示，控制循环继续运行。
	h.display = oled.New(machine.I2C1, 0x3C)
	if err := h.display.Init(); err == nil {
		h.displayOK = true
	}

	return h
}

// configurePS2 执行开机握手：返回 0 表示接收机就绪。失败只说明手柄缺席，
// 车辆保持未武装，之后由 servicePS2Recovery 限流重试。
func (h *hardware) configurePS2() {
	if h.ps2.ConfigGamepad(false, false) == 0 {
		h.ps2Present = true
	}
}

// servicePS2Recovery 是 PS2 慢恢复路径：仅在未武装且接收机不在线时，最多
// 每 1 秒重跑一次完整握手。它不会在武装中运行，也不碰 50ms 快读路径。
func (h *hardware) servicePS2Recovery(nowMs int64, armed bool) {
	// 武装中不重配，避免慢握手干扰正在进行的控制。
	if armed || h.ps2Present {
		return
	}
	// 限流：两次握手至少间隔 ps2ReconfigIntervalMs。
	if nowMs-h.lastPS2Config < ps2ReconfigIntervalMs {
		return
	}
	h.lastPS2Config = nowMs
	if h.ps2.Reconfigure() == 0 {
		// 握手成功：立即恢复在线标志，失败计数清零；ps2OK 也置真，下一拍
		// 快读之前手柄输入即可用。
		h.ps2Present = true
		h.ps2OK = true
		h.ps2FailCount = 0
	}
}

// ReadInputs 为一个 10ms tick 采样全部传感器，返回硬件无关快照。PS2 与超声
// 按 50ms 节拍（tick%5），循迹每拍，编码器每 100ms。PS2 在非读取拍沿用按键
// 电平，但 Pressed 只作为单拍脉冲上报。
func (h *hardware) ReadInputs(tick uint32, nowMs int64) control.Inputs {
	var in control.Inputs
	in.NowMs = nowMs

	// 每拍先清边沿掩码；只有 readPS2 的拍会重新填充，保证单拍脉冲。
	h.ps2Pressed = 0
	if tick%ps2ReadTicks == 0 {
		h.readPS2()
	}

	// 循迹每拍采样；传感器低有效，取反后 true=压线。
	raw := h.tracker.Read()
	for i := range raw {
		h.line[i] = !raw[i]
	}
	in.Line = h.line

	// 先取走上一次回波，再触发下一次；两次触发间隔 50ms。
	if tick%sonarTriggerTicks == 0 {
		if mm, ok := ultrasonic.Take(); ok {
			h.sonarMM = mm
			h.sonarMs = nowMs
		}
		ultrasonic.Trigger()
	}
	// 回波在 150ms 有效窗内才上报；无效读数用 -1 表示。
	if h.sonarMs > 0 && nowMs-h.sonarMs <= cfg.SonarValidWindowMs {
		in.SonarMM = h.sonarMM
		in.SonarValid = true
	} else {
		in.SonarMM = -1
	}

	// 编码器每 100ms 把增量换算成 counts/s。
	if tick%encoderReadTicks == 0 {
		h.readEncoders()
	}
	in.EncLeft = int32(h.encL)
	in.EncRight = int32(h.encR)

	// Arcade 没有前向 IR 和 IMU，固定上报无效。
	in.IRLeft = false
	in.IRRight = false
	in.IMUOK = false

	// Present 用最近一次快读结果（而非“已握手”），让安全层把坏包当作掉线；
	// Attempted 只在真正尝试读取的拍为真，避免非采样拍推进失败计数。
	in.PS2 = control.PS2Input{
		Attempted: tick%ps2ReadTicks == 0,
		Present:   h.ps2OK,
		LX:        h.ps2LX,
		LY:        h.ps2LY,
		RX:        h.ps2RX,
		RY:        h.ps2RY,
		Buttons:   h.ps2Buttons,
		Pressed:   h.ps2Pressed,
	}

	// 快照供遥测/UI 使用；只由主循环写。
	h.lastInputs = in
	return in
}

// readPS2 恰好执行一次快读。按键边沿掩码在这里消费，所以 Pressed 只覆盖
// 读取拍。读失败会立即清 ps2OK（安全层累计 3 次尝试后锁存 PS2Lost），但本地
// “已握手”标志要连续 3 个坏包才清除，避免单帧丢失在未武装时引发反复重握手。
func (h *hardware) readPS2() {
	if !h.ps2.ReadGamepadFast() {
		// 坏包不更新按键，避免噪声包凭空制造按键。
		h.ps2OK = false
		// 计数封顶，避免长期掉线后 uint8 回绕。
		if h.ps2FailCount < ps2FailLimit {
			h.ps2FailCount++
		}
		// 连续 3 个坏包（≈150ms）才允许慢路径重新握手。
		if h.ps2FailCount >= ps2FailLimit {
			h.ps2Present = false
		}
		return
	}
	// 好包同时证明接收机在线，清零失败计数。
	h.ps2OK = true
	h.ps2Present = true
	h.ps2FailCount = 0

	// 用固定掩码表重建当前按键与边沿集合，未支持的位保持 0。
	h.ps2Buttons = 0
	h.ps2Pressed = 0
	for _, mask := range ps2ButtonMasks {
		if h.ps2.Button(mask) {
			h.ps2Buttons |= mask
		}
		if h.ps2.ButtonPressed(mask) {
			h.ps2Pressed |= mask
		}
	}

	// 右摇杆 Y 轴在这里取反，使前向为正；LX 右向为正；LY 在手动模式驱动
	// 声呐舵机。
	h.ps2RX = h.ps2.GetStick(ps2.PSS_RX)
	h.ps2RY = -h.ps2.GetStick(ps2.PSS_RY)
	h.ps2LX = h.ps2.GetStick(ps2.PSS_LX)
	h.ps2LY = h.ps2.GetStick(ps2.PSS_LY)
}

// ps2ButtonMasks 是控制层认识的全部按键。掩码语义：SELECT 急停、START 武装、
// L1/L2/Square 切模式、Triangle/Cross 调速度档、R1/R2 档位清零；详见
// control.Btn* 常量。手柄的 D-pad、L3/R3 等其余位不参与车辆控制，故不采集。
var ps2ButtonMasks = [...]uint16{
	control.BtnSelect,
	control.BtnStart,
	control.BtnL1,
	control.BtnL2,
	control.BtnR1,
	control.BtnR2,
	control.BtnTriangle,
	control.BtnCross,
	control.BtnSquare,
}

// readEncoders 把 100ms 的正交增量换算成 counts/s，并饱和到遥测的 int16
// 字段。与 AkeMan 不同，这里不丢弃首个 delta：构造时 lastCount 已对齐当前
// 计数，tick 0 的首个 delta 只覆盖构造到首拍（很小），首个完整 100ms 窗口
// 在 tick 10 结束。
func (h *hardware) readEncoders() {
	if h.encLeft != nil {
		h.encL = countsPerSec(h.encLeft.Get())
	}
	if h.encRight != nil {
		h.encR = countsPerSec(h.encRight.Get())
	}
}

// countsPerSec 把每 100ms 的计数差换算成 counts/s（×10），并饱和到 int16。
func countsPerSec(delta int32) int16 {
	v := delta * (1000 / int32(encoderReadTicks*10))
	if v > 32767 {
		return 32767
	}
	if v < -32768 {
		return -32768
	}
	return int16(v)
}

// ApplyDrive 是唯一电机驱动写入点。电机只在 Armed && !Failsafe 时输出，否则
// 滑行停车；control.ApplySafety 已把未武装/故障时的声呐角固定为 90°，因此
// 舵机在所有状态下都有安全目标。Arcade 没有转向舵机，只有声呐一路覆盖。
//
// 上位机声呐覆盖只在“允许调参”时压过控制帧；车辆在 Link 之外被武装、急停
// 或切换模式时，覆盖在迁移瞬间清除，之后由控制/安全帧接管。
func (h *hardware) ApplyDrive(st *control.State, f control.DriveFrame) {
	h.lastFrame = f

	// 安全门：武装且无锁存故障才给电机速度，否则滑行停车。
	if st.Armed && !st.Failsafe {
		h.motor.SetSpeed(f.Left, f.Right)
	} else {
		h.motor.Stop()
	}

	// 覆盖失效的三个时机：模式切换、Link 之外重新武装、进入急停
	// （FailsafeDisarmed）。只在迁移瞬间清除；之后未武装/Link 中写入的主机
	// 角度可以继续保持。
	if st.Mode != h.lastMode ||
		(st.Armed && !h.lastArmed && st.Mode != control.ModeLink) ||
		(st.Failsafe && (!h.lastFailsafe || h.lastReason != control.FailsafeDisarmed) &&
			st.Reason == control.FailsafeDisarmed) {
		h.clearHostOverrides()
	}
	h.lastMode = st.Mode
	h.lastArmed = st.Armed
	h.lastFailsafe = st.Failsafe
	h.lastReason = st.Reason

	// 未武装或 Link 模式允许上位机调舵机（control.PermTune）。
	hostTune := control.HostAllows(st, control.PermTune)

	// SonarAngle=-1 表示 Link 下“保持不动”；有覆盖时让主机角度优先。
	sonar := f.SonarAngle
	if hostTune && h.hostSonarActive {
		sonar = h.hostSonarAngle
	}
	if sonar >= 0 {
		h.setSonarAngle(sonar)
	}
}

// clearHostOverrides 把声呐舵机交还控制帧；保留最近写入缓存，下一拍若目标
// 相同仍然跳过 I2C。
func (h *hardware) clearHostOverrides() {
	h.hostSonarActive = false
}

// setSonarAngle 仅在角度变化时写通道 1。PCA9685 与 OLED 共享 I2C，控制帧
// 大多数拍给出的目标相同，缓存能避免约 100 次/秒的重复总线事务。
func (h *hardware) setSonarAngle(angle int16) {
	if h.sonarAngleSet && angle == h.lastSonarAngle {
		return
	}
	h.servo.SetAngle(sonarServoChannel, int(angle))
	h.lastSonarAngle = angle
	h.sonarAngleSet = true
}

// ApplyAction 执行一条延迟通信动作。动作在本拍 ApplyDrive 之后执行，因此
// 上位机声呐命令能压过本拍的安全回中。
//
// Arcade 只有声呐舵机：ActionSonarAngle 记录持久覆盖并立即写入，之后未武装
// 或 Link 期间由 ApplyDrive 继续使用同一角度，不会被控制帧/安全回中抹掉。
// ActionSteering*/ActionResetYaw 没有对应硬件（comm 已按 cfg 拒绝这些命令），
// 在这里保持 no-op；ActionSetLevel/ActionSetPID 已由 comm 直接改 State。
func (h *hardware) ApplyAction(a comm.Action) {
	if a.Kind == comm.ActionSonarAngle {
		h.hostSonarAngle = int16(a.A)
		h.hostSonarActive = true
		h.setSonarAngle(h.hostSonarAngle)
	}
}

// SendTelemetry 编码并发送一帧 16 字节遥测事件（每 100ms，seq 是 uint8，自然
// 回绕）。UART 写仅限主循环。
//
// flags 位映射：bit0 armed、bit1 PS2 在线、bit2 避障进行中、bit3 有障碍、
// bit4 IMU 有效、bit5 循迹见线、bit6 Link、bit7 failsafe 锁存。Arcade 没有
// IMU/IR，因此 bit4 恒为 0、IRMask 恒为 0；LineMask 低 5 位对应 Tracking1..5；
// 距离无效或超出 uint16 时填 0xFFFF；yaw 字段保留但恒为 0；编码器单位
// counts/s，已在采样处饱和。
func (h *hardware) SendTelemetry(st *control.State, seq uint8) {
	var t protocol.Telemetry
	t.Mode = uint8(st.Mode)

	var flags uint8
	if st.Armed {
		flags |= 1 << 0 // bit0: 已武装
	}
	if st.PS2OK {
		flags |= 1 << 1 // bit1: PS2 最近一次读取正常
	}
	if st.Avoid.Phase != control.AvoidIdle {
		flags |= 1 << 2 // bit2: 避障 FSM 非 Idle（Arcade 不会进入）
	}
	if h.obstacle() {
		flags |= 1 << 3 // bit3: 当前有障碍（仅声呐）
	}
	if h.lastInputs.IMUOK {
		flags |= 1 << 4 // bit4: 无 IMU，恒 false
	}
	if st.Line.Active {
		flags |= 1 << 5 // bit5: 循迹看到线
	}
	if st.Mode == control.ModeLink {
		flags |= 1 << 6 // bit6: Link 模式
	}
	if st.Failsafe {
		flags |= 1 << 7 // bit7: 有锁存故障
	}
	t.Flags = flags

	t.Throttle = int8(h.lastFrame.Throttle)
	t.Turn = int8(h.lastFrame.Turn)
	// 0xFFFF 是协议约定的“本次无效”；超范围也按无效处理。
	if h.lastInputs.SonarValid && h.lastInputs.SonarMM >= 0 && h.lastInputs.SonarMM <= 0xFFFF {
		t.DistanceMM = uint16(h.lastInputs.SonarMM)
	} else {
		t.DistanceMM = 0xFFFF
	}
	t.IRMask = 0
	for i, on := range h.lastInputs.Line {
		if on {
			t.LineMask |= 1 << uint(i)
		}
	}
	// Arcade 没有 MPU，YawCentiDeg 始终为 0；保留字段以维持协议布局。
	t.YawCenti = int16(h.lastInputs.YawCentiDeg)
	t.EncL = h.encL
	t.EncR = h.encR

	h.writeFrame(protocol.EncodeTelemetry(t, seq))
}

// obstacle 计算遥测的实时障碍位：本拍驾驶帧已标记，或声呐有效读数严格
// 小于阈值（等于阈值仍可通行）。Arcade 没有 IR。
func (h *hardware) obstacle() bool {
	if h.lastFrame.Flags&control.FlagObstacle != 0 {
		return true
	}
	return h.lastInputs.SonarValid && h.lastInputs.SonarMM >= 0 &&
		h.lastInputs.SonarMM < cfg.ObstacleDistThresholdMM
}

// writeFrame 把一帧编码进固定 [protocol.MaxFrame]byte 栈缓冲后写出，全程不
// 分配内存；主循环是唯一调用者。
func (h *hardware) writeFrame(f protocol.Frame) {
	var buf [protocol.MaxFrame]byte
	if n := protocol.Encode(f, buf[:]); n > 0 {
		h.uart.Write(buf[:n])
	}
}

// ServiceDisplay 每 250ms 重绘整屏（8 行）并标脏，每 20ms 最多刷新一个脏页，
// 从 displayPage 起轮询，保证各页公平推进。连续 5 次页刷新失败即永久关闭
// 显示，避免缺失的面板持续占用 I2C 时间。
func (h *hardware) ServiceDisplay(nowMs int64, st *control.State) {
	// 面板缺失/已判死：显示路径完全退出。
	if !h.displayOK {
		return
	}
	b := h.display.Buffer()

	if nowMs-h.lastDrawMs >= drawIntervalMs {
		// 绘图只改显存；重绘后整屏标脏，下次刷新从第 0 页开始。
		h.lastDrawMs = nowMs
		Draw(b, st)
		b.MarkAllDirty()
		h.displayPage = 0
	}

	// 限制刷新频率：一页 I2C 约 3.3ms，20ms 一拍避免挤占控制。
	if nowMs-h.lastFlushMs < flushIntervalMs {
		return
	}
	h.lastFlushMs = nowMs

	// 从上次位置找下一个脏页；只刷一页就返回，保持主循环节拍。
	for i := 0; i < fb.Pages; i++ {
		page := (h.displayPage + i) % fb.Pages
		if !b.Dirty(page) {
			continue
		}
		h.displayPage = (page + 1) % fb.Pages
		if h.display.FlushPage(page) {
			h.displayFails = 0 // 任一页成功即认为总线恢复
		} else if h.displayFails < 255 {
			h.displayFails++
			if h.displayFails >= 5 {
				h.displayOK = false // 连续失败：放弃显示，不再尝试 I2C
			}
		}
		return
	}
}
