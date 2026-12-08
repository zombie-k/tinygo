// Package comm 是固件的 UART 命令处理层：把解码后的请求帧翻译为响应与延迟
// 动作（Action）。唯一入口 Handler.HandleBatch 通过 control 包的类型/API
// （含直接字段赋值）修改 control.State；数据流为 UART → protocol.Decoder →
// Mailbox → HandleBatch → 响应回 UART，Batch.Host 每 tick 交给 control.Update。
// 单位：PID ×1000；速度档 0..100；舵机角 0..180 度；转向脉宽线上 µs、Action 内 ns。
// 并发：Handler 仅限控制循环单 goroutine；Batch 固定 4 槽、零堆分配。
// 安全：权限表见 HandleBatch；Stop 永远受理并赢过整批（清本批驾驶/动作，
// 包括 Stop 之后帧追加的动作），Batch.Stop 向应用层上报本批发生过 Stop；
// Link 锁存并重放最后驾驶，Stop/模式/武装切换/离开 Link 时清除。执行器命令
// 还会检查车型能力（HasSteeringServo/HasIMU）。
package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// ActionKind 标识应用层需要执行的一种硬件请求。
type ActionKind uint8

const (
	ACTION_NONE            ActionKind = iota // 无动作（零值）
	ACTION_SET_LEVEL                         // 设置速度档，A=百分比
	ACTION_SET_PID                           // 下发 PID，A/B/C=Kp/Ki/Kd（×1000）
	ACTION_STEERING_ANGLE                    // 转向舵机角度，A=0..180 度
	ACTION_STEERING_PULSE                    // 转向舵机脉宽，A=ns（线上 µs×1000）
	ACTION_STEERING_CENTER                   // 转向舵机回中（二维云台固件同时回中俯仰+水平）
	ACTION_GIMBAL_ANGLE                      // 二维云台双轴原子角，A=pitch(0..180), B=yaw(0..180)
	ACTION_SONAR_ANGLE                       // 声呐扫描舵机角度，A=0..180 度
	ACTION_RESET_YAW                         // 清零 IMU yaw
)

// Action 是一条延迟硬件请求。A/B/C 的含义由 Kind 决定，统一在此说明：
//
//	ACTION_SET_LEVEL       A = 速度档百分比（已按 cfg.MaxLevel 夹紧）
//	ACTION_SET_PID         A = Kp，B = Ki，C = Kd（增益 ×1000）
//	ACTION_STEERING_ANGLE  A = 角度（度），0..180
//	ACTION_STEERING_PULSE  A = 脉宽（ns），线上 µs 先按 cfg.Servo 端点夹紧再 ×1000
//	ACTION_STEERING_CENTER 无参数
//	ACTION_GIMBAL_ANGLE    A = 俯仰角（0..180°），B = 水平角（0..180°）
//	ACTION_SONAR_ANGLE     A = 角度（度），0..180
//	ACTION_RESET_YAW       无参数
//
// 应用层在应用驾驶帧之后执行动作，因此上位机指定的舵机位置会覆盖解除
// 武装时的安全回中。
type Action struct {
	Kind    ActionKind
	A, B, C int32
}

// Reply 是一个响应帧槽位；Valid=false 表示该槽未使用。
type Reply struct {
	Valid bool
	Frame protocol.Frame
}

// MAX_BATCH 限定单次调用处理的请求数、产生的响应数与动作数。应用层每 tick
// 最多从 Mailbox 取这么多帧，所以固定数组不会溢出，多余帧留到下一 tick。
const MAX_BATCH = 4

// PID 增益允许范围（×1000，即 0..10）。负增益或过大增益可能破坏控制稳定，
// 因此 SetPID 越界时直接拒绝，不做夹紧或静默修改。
const (
	MIN_PID_GAIN int32 = 0
	MAX_PID_GAIN int32 = 10000
)

// Batch 是一次 HandleBatch 调用的结果：至多 4 个响应槽、4 个动作槽、本 tick
// 的主机输入快照，以及本批是否发生过被接受的 Stop。
//
// Host 必须每 tick 传给 control.Update，即使本批没有帧。LastDriveMs 始终是
// 最近一次格式正确的驾驶帧时间戳（包括被权限拒绝的帧）；Link 且已武装时，
// DriveSet/WheelSet 与数值会在每批由锁存命令填充（见 Handler），使 20Hz
// 上位机产生连续运动，而不是 10ms 脉冲夹 40ms 停车。之后的 Stop、SetReady、
// 模式切换或离开 Link 会清锁存，防止停车前的驾驶命令在重新武装后复活。
// 没有持久化的时间戳，control.UpdateSafety 会在空闲批次上看到过期的链路
// 宽限并误判 LinkLost。
type Batch struct {
	Replies [MAX_BATCH]Reply
	ReplyN  int
	Actions [MAX_BATCH]Action
	ActionN int
	// Stop 在本批包含被接受的 System.Stop 或 Chassis.Stop 时为 true，包括
	// 车辆已处于 FAILSAFE_DISARMED 的重复 Stop。Stop 赢过整批：HandleBatch
	// 返回前会清空 Actions/ActionN，包括 Stop 之后帧产生的动作。应用层据此
	// 清除主机舵机覆盖（重复 Stop 仍属操作员意图），并让同一 tick 的 START
	// 不重新武装。
	Stop bool
	Host control.HostInput
}

// latchedDrive 是最后一条被接受的驾驶命令，在车辆保持 Link+已武装时逐批
// 重放。wheel 区分 SetWheel（left/right）与 SetDrive（throttle/turn）。
// set=false 表示没有可重放的命令。
type latchedDrive struct {
	set      bool
	wheel    bool
	throttle int16
	turn     int16
	left     int16
	right    int16
}

// Handler 在批次之间保存链路存活时间戳与 Link 锁存驾驶命令。它不是并发
// 安全的：应用层只能在单一控制循环中调用 HandleBatch。
type Handler struct {
	lastDriveMs int64
	drive       latchedDrive
}

// NewHandler 返回一个没有驾驶历史的处理器。
func NewHandler() *Handler {
	return &Handler{}
}

// HandleBatch 处理最多 4 个请求帧，返回响应、动作与本 tick 的主机输入
// 快照；Type != TYPE_REQ 的帧直接忽略。
//
// 权限表（设计 §10.4）：
//
//	System.Stop、Chassis.Stop   永远接受；Stop 总是 disarm
//	System.Ping/Status/SetTelemetry、Sonar.Read、Line.Read、IMU.ReadYaw
//	                            永远接受
//	SetReady(true)              仅 Offboard；武装并清除 LinkLost/Failsafe 锁存
//	Drive/Wheel                 仅 Offboard 且已武装
//	SetPID                      另要求每个增益在 [0,10000]（×1000），否则 BadParam
//	SetSpeedPID                 同 SetPID，但写入编码器速度环系数
//	SetClosedLoop               仅 PERM_TUNE，PAYLOAD[0]=0/1
//	SetMaxPulses                仅 PERM_TUNE，左右量程各 u16 且必须 >0
//	SetLevel                    仅未武装或 Offboard（control.PERM_TUNE），按 MaxLevel 夹紧
//	Steering.Angle/Pulse/Center 仅未武装或 Offboard，且要求 cfg.HasSteeringServo
//	Sonar.SetServo              仅未武装或 Offboard
//	IMU.ResetYaw                仅未武装或 Offboard，且要求 cfg.HasIMU
//	                            以上执行器/调参命令统一用 control.PERM_TUNE 判定
//	SetMode(0/1/2)              仅未武装且不在 Link；在 Offboard 中接受但总是 disarm
//	SetMode(MODE_OFFBOARD)               需要 cfg.AllowLink
//	SetMode(MODE_AUTO_AVOID)               需要 cfg.AllowAuto
//	System.Reset                未实现（RESULT_UNSUPPORTED）
//
// 车型能力检查先于武装/权限检查：无转向舵机或无 IMU 的车型（Arcade）上，
// 对应命令总是 RESULT_UNSUPPORTED，而不是“OK 但无动作”。
//
// 结果码：成功 RESULT_OK；载荷长度/取值错误 RESULT_BAD_PARAM；未知 DEV/CMD
// RESULT_UNKNOWN_CMD；状态不允许调参 RESULT_BUSY；Offboard 中但未武装 RESULT_NOT_ARMED；
// 车型/配置不支持 RESULT_UNSUPPORTED。响应回显请求的 Dev/Cmd/Seq，
// PAYLOAD[0] 为结果码（Status 是 5 字节特例，见 status）。
//
// 时间与锁存：格式正确的 Drive/Wheel 即使被权限拒绝也会刷新 lastDriveMs，
// 使活跃主机在等待武装期间保持 Link 存活；SetMode(MODE_OFFBOARD) 与 SetReady(true)
// 同样刷新，给主机完整的 LinkTimeoutMs 宽限。Link 且已武装期间，最后一条
// 被接受的 Drive/Wheel 会锁存并逐批重放到 Batch.Host（包括无帧批次），
// 避免 20Hz 主机产生 10ms 脉冲夹 40ms 停车。Stop、SetReady、模式切换、
// 离开 Link（含 control.UpdateSafety 的超时退出，处理器在下一批观察到
// Mode != Link 或 !Armed）都会清锁存；被拒绝的驾驶命令从不更新锁存。
func (h *Handler) HandleBatch(frames []protocol.Frame, st *control.State, cfg control.Config, nowMs int64) Batch {
	var b Batch
	h.HandleBatchInto(&b, frames, st, cfg, nowMs)
	return b
}

// HandleBatchInto 与 HandleBatch 语义相同，但直接写入调用方提供的 dst，
// 避免在 STM32 有限协程栈上按值返回约 260 字节的 Batch 结构体。
func (h *Handler) HandleBatchInto(dst *Batch, frames []protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	// 非 Offboard+已武装状态下锁存驾驶没有意义：安全门会拒绝它，若保留到
	// 重新武装后重放则属于陈旧命令风险。
	if st.Mode != control.MODE_OFFBOARD || !st.Armed {
		h.clearLatchedDrive()
	}

	*dst = Batch{}
	for i := 0; i < len(frames) && i < MAX_BATCH; i++ {
		f := frames[i]
		if f.Type != protocol.TYPE_REQ {
			continue
		}
		h.dispatch(dst, f, st, cfg, nowMs)
	}
	dst.Host.LastDriveMs = h.lastDriveMs
	if dst.Stop {
		// stop-wins：Stop 赢过整批。无论本批 Stop 之后是否还有其他帧，本拍必须保持
		// 停车、解除武装、无驾驶指令、无延迟动作，彻底封堵 [Stop, SetReady(1), Drive] 绕过。
		control.Stop(st, nowMs)
		dst.clearHostDrive()
		dst.clearActions()
		h.clearLatchedDrive()
		return
	}
	h.replayLatchedDrive(dst, st)
}

// replayLatchedDrive 用锁存命令填充主机快照。仅在 Link 且已武装时执行；
// 没有锁存命令时 DriveSet/WheelSet 保持 false。两种驾驶模式互斥，避免
// control 层同时看到 DriveSet 与 WheelSet。
func (h *Handler) replayLatchedDrive(b *Batch, st *control.State) {
	if !h.drive.set || st.Mode != control.MODE_OFFBOARD || !st.Armed {
		return
	}
	if h.drive.wheel {
		b.Host.WheelSet = true
		b.Host.Left, b.Host.Right = h.drive.left, h.drive.right
		b.Host.DriveSet = false
		b.Host.Throttle, b.Host.Turn = 0, 0
		return
	}
	b.Host.DriveSet = true
	b.Host.Throttle, b.Host.Turn = h.drive.throttle, h.drive.turn
	b.Host.WheelSet = false
	b.Host.Left, b.Host.Right = 0, 0
}

// latchDrive 记录一条被接受的 throttle/turn 命令（覆盖此前的锁存）。
func (h *Handler) latchDrive(throttle, turn int16) {
	h.drive = latchedDrive{set: true, throttle: throttle, turn: turn}
}

// latchWheel 记录一条被接受的 left/right 命令（覆盖此前的锁存）。
func (h *Handler) latchWheel(left, right int16) {
	h.drive = latchedDrive{set: true, wheel: true, left: left, right: right}
}

// clearLatchedDrive 忘记最后一条被接受的驾驶命令。
func (h *Handler) clearLatchedDrive() {
	h.drive = latchedDrive{}
}

// dispatch 按 DEV 字段把请求路由到对应设备处理函数；未知 DEV 回
// RESULT_UNKNOWN_CMD。
func (h *Handler) dispatch(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Dev {
	case protocol.DEV_SYSTEM:
		h.system(b, f, st, cfg, nowMs)
	case protocol.DEV_CHASSIS:
		h.chassis(b, f, st, cfg, nowMs)
	case protocol.DEV_STEERING:
		h.steering(b, f, st, cfg)
	case protocol.DEV_SONAR:
		h.sonar(b, f, st, cfg)
	case protocol.DEV_LINE:
		if f.Cmd != protocol.CMD_LINE_READ {
			b.reply(f, protocol.RESULT_UNKNOWN_CMD)
			return
		}
		b.reply(f, protocol.RESULT_OK)
	case protocol.DEV_IMU:
		h.imu(b, f, st, cfg)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// system 处理 DEV_SYSTEM 命令。
func (h *Handler) system(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Cmd {
	case protocol.CMD_SYSTEM_STOP:
		// 急停：永远受理。在 Offboard 中保持链路并重启宽限计时，让主机可以再次
		// SetReady(true)。Stop 赢过整批：此前已接受的驾驶与延迟动作在这里
		// 丢弃，Stop 之后帧追加的动作由 HandleBatch 末尾统一丢弃，本 tick 内
		// 停车必须是最终语义。Batch.Stop 让应用层即使在本车已 disarm 时也能
		// 清除主机覆盖，并抑制同拍 START 重新武装。
		control.Stop(st, nowMs)
		b.Stop = true
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_SYSTEM_PING:
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_SYSTEM_STATUS:
		b.status(f, st, cfg)
	case protocol.CMD_SYSTEM_SET_MODE:
		h.setMode(b, f, st, cfg, nowMs)
	case protocol.CMD_SYSTEM_SET_READY:
		h.setReady(b, f, st, nowMs)
	case protocol.CMD_SYSTEM_SET_TELEMETRY:
		// 至少需要 1 字节开关值；0=关、1=开，其他值报参数错误。
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		switch f.Payload[0] {
		case 0:
			st.TelemetryEnabled = false
		case 1:
			st.TelemetryEnabled = true
		default:
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_SYSTEM_RESET:
		// 当前固件版本不提供软复位。
		b.reply(f, protocol.RESULT_UNSUPPORTED)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// setMode 按权限表执行 System.SetMode。车型支持性检查先于 disarm 检查，
// 这样不支持的模式会报 RESULT_UNSUPPORTED 而不是误报 Busy。进入 Offboard 会
// 刷新链路时间戳，但 control 层仍保持 disarm，直到 SetReady(true)。
func (h *Handler) setMode(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	if b.Stop {
		b.reply(f, protocol.RESULT_BUSY)
		return
	}
	// PAYLOAD[0] 是目标模式；越界的模式号按参数错误处理。
	if f.Len < 1 {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return
	}
	mode := control.Mode(f.Payload[0])
	if mode > control.MODE_OFFBOARD {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return
	}
	if mode == control.MODE_AUTO_LINE && cfg.DisallowLine {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return
	}
	if mode == control.MODE_AUTO_AVOID && !cfg.AllowAuto {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return
	}
	if mode == control.MODE_OFFBOARD {
		if !cfg.AllowLink {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		control.SetMode(st, cfg, mode, nowMs)
		h.lastDriveMs = nowMs
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
		return
	}
	// 离开 Link 总是安全的：切换本身会 disarm。Link 之外若车辆已武装，
	// 模式切换会静默卸下武装，因此必须先显式 disarm。
	if st.Mode != control.MODE_OFFBOARD && st.Armed {
		b.reply(f, protocol.RESULT_BUSY)
		return
	}
	control.SetMode(st, cfg, mode, nowMs)
	b.clearHostDrive()
	b.clearActions()
	h.clearLatchedDrive()
	b.reply(f, protocol.RESULT_OK)
}

// setReady 执行 System.SetReady。武装是仅限 Link 内的主机特权：它清除所有
// 锁存原因（含 LinkLost）并开启宽限窗口。SetReady(false) 是有序解除武装，
// 任何状态都接受；急停应使用锁存式 Stop。
func (h *Handler) setReady(b *Batch, f protocol.Frame, st *control.State, nowMs int64) {
	// PAYLOAD[0]：1=武装，0=解除，其他值报参数错误。
	if f.Len < 1 {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return
	}
	switch f.Payload[0] {
	case 1:
		if b.Stop {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		if st.Mode != control.MODE_OFFBOARD {
			b.reply(f, protocol.RESULT_NOT_ARMED)
			return
		}
		st.Armed = true
		st.Failsafe = false
		st.Reason = control.FAILSAFE_NONE
		st.HostOK = true
		h.lastDriveMs = nowMs // 从武装时刻起算 Link 宽限
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
	case 0:
		st.Armed = false
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_BAD_PARAM)
	}
}

// status 构造 System.Status 的 5 字节响应载荷：
//
//	[0] 结果码（RESULT_OK）
//	[1] mode
//	[2] armed（0/1）
//	[3] level 速度档
//	[4] flags
//
// flags 复用遥测位定义中 State 与配置能回答的部分：bit0 armed、bit1 PS2 正常、
// bit2 避障进行中、bit4 IMU 能力（cfg.HasIMU）、bit5 循迹见线、bit6 Link、
// bit7 failsafe。bit3（障碍）依赖实时输入，Status 响应不携带，保持 0，
// 由遥测事件提供。
func (b *Batch) status(req protocol.Frame, st *control.State, cfg control.Config) {
	var p [5]byte
	p[0] = protocol.RESULT_OK
	p[1] = byte(st.Mode)
	if st.Armed {
		p[2] = 1
	}
	p[3] = byte(st.Level)
	p[4] = statusFlags(st, cfg)
	b.addReply(protocol.NewFrame(protocol.TYPE_RSP, req.Dev, req.Cmd, req.Seq, p[:]))
}

// statusFlags 把 State 与车型能力映射为 8 位状态标志（位定义与 protocol.FLAG_* 对齐）。
func statusFlags(st *control.State, cfg control.Config) uint8 {
	var flags uint8
	if st.Armed {
		flags |= protocol.FLAG_ARMED
	}
	if st.PS2OK {
		flags |= protocol.FLAG_PS2_OK
	}
	if st.Avoid.Phase != control.AVOID_IDLE {
		flags |= protocol.FLAG_AVOIDING
	}
	if cfg.HasIMU {
		flags |= protocol.FLAG_IMU_OK
	}
	if st.Line.Active {
		flags |= protocol.FLAG_LINE_ACTIVE
	}
	if st.Mode == control.MODE_OFFBOARD {
		flags |= protocol.FLAG_LINK
	}
	if st.Failsafe {
		flags |= protocol.FLAG_FAILSAFE
	}
	return flags
}

// chassis 处理 DEV_CHASSIS 命令：停车、驾驶、直控轮速、PID 与速度档。
func (h *Handler) chassis(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Cmd {
	case protocol.CMD_CHASSIS_STOP:
		// 底盘停车与 System.Stop 是同一条安全急停路径，同样置 Batch.Stop。
		control.Stop(st, nowMs)
		b.Stop = true
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_DRIVE:
		// 载荷两字节：throttle、turn，各为有符号 int8，范围 [-100,100]。
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		// 活跃主机就是活跃链路：即使下面的权限检查拒绝命令，也要刷新
		// 宽限时间戳，避免等待武装期间被判 LinkLost。
		h.lastDriveMs = nowMs
		if !control.HostAllows(st, control.PERM_DRIVE) {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !st.Armed {
			b.reply(f, protocol.RESULT_NOT_ARMED)
			return
		}
		throttle := int16(int8(f.Payload[0]))
		turn := int16(int8(f.Payload[1]))
		b.Host.DriveSet = true
		b.Host.Throttle = throttle
		b.Host.Turn = turn
		// 同批次内最后一条驾驶命令生效：Drive 清除此前已接受的 Wheel 对。
		b.Host.WheelSet = false
		b.Host.Left, b.Host.Right = 0, 0
		h.latchDrive(throttle, turn)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_WHEEL:
		// 载荷两字节：left、right，各为有符号 int8 轮速百分比。
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		h.lastDriveMs = nowMs
		if !control.HostAllows(st, control.PERM_DRIVE) {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !st.Armed {
			b.reply(f, protocol.RESULT_NOT_ARMED)
			return
		}
		left := int16(int8(f.Payload[0]))
		right := int16(int8(f.Payload[1]))
		b.Host.WheelSet = true
		b.Host.Left = left
		b.Host.Right = right
		// Wheel 与 Drive 互斥：清除同批次此前设置的油门/转向。
		b.Host.DriveSet = false
		b.Host.Throttle, b.Host.Turn = 0, 0
		h.latchWheel(left, right)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_PID:
		// 载荷 6 字节：Kp、Ki、Kd 各 int16 大端，增益按 ×1000 约定。
		if f.Len < 6 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		// PID 只在未武装或 Offboard 中允许（PERM_TUNE）；武装中返回 Busy。
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		kd := int32(be16(f.Payload[4:6]))
		// 增益范围 [MIN_PID_GAIN,MAX_PID_GAIN]；越界报告参数错误，PID 与动作
		// 均保持不变。
		if kp < MIN_PID_GAIN || kp > MAX_PID_GAIN ||
			ki < MIN_PID_GAIN || ki > MAX_PID_GAIN ||
			kd < MIN_PID_GAIN || kd > MAX_PID_GAIN {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		control.SetPID(&st.PID, kp, ki, kd)
		b.addAction(Action{Kind: ACTION_SET_PID, A: kp, B: ki, C: kd})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_LEVEL:
		// 载荷 1 字节速度档，线上范围 0..100，再按车型上限 cfg.MaxLevel
		// （两车均为 90）夹紧。
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		level := int16(f.Payload[0])
		if level > cfg.MaxLevel {
			level = cfg.MaxLevel
		}
		if level < 0 {
			level = 0
		}
		st.Level = level
		b.addAction(Action{Kind: ACTION_SET_LEVEL, A: int32(level)})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_SPEED_PID:
		// 6 字节：Kp、Ki、Kd 各 int16 大端，增益 ×1000。与循迹 SetPID 的
		// 编码布局相同，但写入 st.Speed；速度环在下一个 50ms 样本生效。
		if f.Len < 6 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasEncoders {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		kd := int32(be16(f.Payload[4:6]))
		if kp < MIN_PID_GAIN || kp > MAX_PID_GAIN ||
			ki < MIN_PID_GAIN || ki > MAX_PID_GAIN ||
			kd < MIN_PID_GAIN || kd > MAX_PID_GAIN {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		st.Speed.SetPID(kp, ki, kd)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_CLOSED_LOOP:
		// 1 字节开关：1=闭环，0=开环直通。无编码器车型禁止开启闭环（避免 100% 飞车至堵转）。
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if f.Payload[0] == 1 && !cfg.HasEncoders {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		switch f.Payload[0] {
		case 0:
			st.Speed.SetEnabled(false)
		case 1:
			st.Speed.SetEnabled(true)
		default:
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_HEADING_PI:
		// 6 字节：Kp、Ki、DeadbandCentiDeg 各 int16 大端（Auto 直行 IMU 航向保持 PI）。
		if f.Len < 6 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasIMU {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		kp := int32(be16(f.Payload[0:2]))
		ki := int32(be16(f.Payload[2:4]))
		db := int32(be16(f.Payload[4:6]))
		if kp < 0 || kp > MAX_PID_GAIN || ki < 0 || ki > MAX_PID_GAIN || db < 0 || db > 2000 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		st.SetHeadingHold(kp, ki, db)
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_CHASSIS_SET_MAX_PULSES:
		// 4 字节：左、右轮满速 50ms 脉冲数，各 u16 大端。0 会让 setpoint
		// 恒为 0、堵转阈值退化，因此视为非法参数。
		if f.Len < 4 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasEncoders {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		left := uint16(f.Payload[0])<<8 | uint16(f.Payload[1])
		right := uint16(f.Payload[2])<<8 | uint16(f.Payload[3])
		if left == 0 || right == 0 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		st.Speed.SetMaxPulses(int32(left), int32(right))
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// steering 处理 DEV_STEERING 命令。车型能力检查最优先：没有转向舵机的底盘
// （Arcade）上明确返回 RESULT_UNSUPPORTED，避免“OK 但无动作”的假成功。其余
// 命令会驱动执行器，因此遵守调参权限：仅在未武装或 Offboard 中允许。
func (h *Handler) steering(b *Batch, f protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_STEERING_ANGLE:
		// 角度单位：度，合法范围 0..180；越界报参数错误而不是夹紧，便于上位机
		// 发现标定错误。
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasSteeringServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		angle := f.Payload[0]
		if angle > 180 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.addAction(Action{Kind: ACTION_STEERING_ANGLE, A: int32(angle)})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_PULSE:
		// 载荷两字节大端 uint16，线上单位 µs（典型 500..2500）。
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasSteeringServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		pulse := int32(uint16(f.Payload[0])<<8 | uint16(f.Payload[1]))
		// 把线上 µs 夹到 cfg.Servo 标定端点（ns/1000 取整数 µs），避免
		// 明显越界值进入动作队列；下游舵机驱动也依赖同一标定。
		minUS := cfg.Servo.MinPulseNs / 1000
		maxUS := cfg.Servo.MaxPulseNs / 1000
		if pulse < minUS {
			pulse = minUS
		}
		if pulse > maxUS {
			pulse = maxUS
		}
		// 线上是微秒，Action 统一用纳秒：应用层可把 A 直接交给基于 ns 的
		// 舵机脉宽写入接口（µs × 1000 = ns）。
		b.addAction(Action{Kind: ACTION_STEERING_PULSE, A: pulse * 1000})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_CENTER:
		// 回中无载荷；没有舵机就无从回中，直接报不支持。
		if !cfg.HasSteeringServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		b.addAction(Action{Kind: ACTION_STEERING_CENTER})
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_STEERING_GIMBAL:
		// 二维云台双轴原子角：PAYLOAD[0]=pitch (0..180°), PAYLOAD[1]=yaw (0..180°)。
		if f.Len < 2 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasGimbal {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		pitch, yaw := f.Payload[0], f.Payload[1]
		if pitch > 180 || yaw > 180 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.addAction(Action{Kind: ACTION_GIMBAL_ANGLE, A: int32(pitch), B: int32(yaw)})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// sonar 处理 DEV_SONAR 命令。测距只读、永远允许；移动扫描舵机需车型具备扫描舵机并遵守调参权限。
func (h *Handler) sonar(b *Batch, f protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_SONAR_READ:
		// 读数由遥测/应用层另行上报，这里只确认命令已接受。
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_SONAR_SET_SERVO:
		// 载荷 1 字节角度，单位度，范围 0..180。
		if f.Len < 1 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		if !cfg.HasSonarServo {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		angle := f.Payload[0]
		if angle > 180 {
			b.reply(f, protocol.RESULT_BAD_PARAM)
			return
		}
		b.addAction(Action{Kind: ACTION_SONAR_ANGLE, A: int32(angle)})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// imu 处理 DEV_IMU 命令。读 yaw 永远允许；复位 yaw 属于调参动作，且要求
// 车型确实有 IMU（cfg.HasIMU），否则明确报告不支持。
func (h *Handler) imu(b *Batch, f protocol.Frame, st *control.State, cfg control.Config) {
	switch f.Cmd {
	case protocol.CMD_IMU_READ_YAW:
		b.reply(f, protocol.RESULT_OK)
	case protocol.CMD_IMU_RESET_YAW:
		if !cfg.HasIMU {
			b.reply(f, protocol.RESULT_UNSUPPORTED)
			return
		}
		// 复位 yaw 会改变控制基准，与调参同级：仅未武装或 Offboard 允许。
		if !control.HostAllows(st, control.PERM_TUNE) {
			b.reply(f, protocol.RESULT_BUSY)
			return
		}
		b.addAction(Action{Kind: ACTION_RESET_YAW})
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

// reply 追加一个响应帧：唯一载荷字节是结果码，并回显请求的 Dev、Cmd、Seq，
// 上位机据此把响应与请求配对。
func (b *Batch) reply(req protocol.Frame, result uint8) {
	var p [1]byte
	p[0] = result
	b.addReply(protocol.NewFrame(protocol.TYPE_RSP, req.Dev, req.Cmd, req.Seq, p[:]))
}

// addReply 追加响应到固定数组；数组满时静默丢弃（正常不会发生，因为单批
// 最多处理 MAX_BATCH 帧且每帧至多一个响应）。
func (b *Batch) addReply(f protocol.Frame) {
	if b.ReplyN >= len(b.Replies) {
		return
	}
	b.Replies[b.ReplyN] = Reply{Valid: true, Frame: f}
	b.ReplyN++
}

// addAction 追加动作到固定数组；数组满时静默丢弃（同上，受 MAX_BATCH 约束）。
func (b *Batch) addAction(a Action) {
	if b.ActionN >= len(b.Actions) {
		return
	}
	b.Actions[b.ActionN] = a
	b.ActionN++
}

// clearHostDrive 丢弃本批此前接受的驾驶命令。Stop 或模式/武装切换会使它
// 之前的驾驶帧失效；同批更靠后的驾驶帧可以重新设置字段（最后一条被接受
// 的命令生效）。LastDriveMs 由 Handler 拥有，这里不改。
func (b *Batch) clearHostDrive() {
	b.Host.DriveSet = false
	b.Host.WheelSet = false
	b.Host.Throttle, b.Host.Turn = 0, 0
	b.Host.Left, b.Host.Right = 0, 0
}

// clearActions 丢弃本批已排队的全部动作。模式/武装切换会立即调用它，因为
// 应用层在 ApplyDrive 之后才执行动作：若不清空，[SteeringAngle, SetReady]
// 会在武装后再次转动舵机。Stop 还在 HandleBatch 处理完所有帧后对整个批次
// 调用一次（stop-wins），因此 Stop 之后到达帧追加的动作同样被丢弃，
// [Stop, SteeringAngle] 不会在安全回中之后再次转动舵机。
func (b *Batch) clearActions() {
	b.ActionN = 0
}

// be16 解码大端序的有符号 16 位整数（先拼无符号再转 int16，保留补码）。
func be16(p []byte) int16 {
	return int16(uint16(p[0])<<8 | uint16(p[1]))
}
