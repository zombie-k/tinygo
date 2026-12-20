// Package comm 是固件的 UART 命令处理层：把解码后的请求帧翻译为响应与延迟动作（Action）。
// 数据流：UART → protocol.Decoder → Mailbox → HandleBatchWithStopInto → 响应回 UART。
// 并发：Handler 仅限控制循环单 goroutine；Batch 固定数组、零堆分配。
// 文件拆分：batch.go（批调度与锁存）、system.go（系统与权限）、chassis.go（底盘与调参）、actuators.go（舵机/声呐/IMU）。
package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// ActionKind 标识应用层需要执行的一种硬件请求。
type ActionKind uint8

const (
	ACTION_NONE            ActionKind = iota // 无动作（零值）
	ACTION_STEERING_ANGLE                    // ch0 前轮转向舵机角度，A=0..180 度
	ACTION_STEERING_PULSE                    // ch0 前轮转向舵机脉宽，A=ns（线上 µs×1000）
	ACTION_STEERING_CENTER                   // ch0 前轮转向舵机回中
	ACTION_GIMBAL_ANGLE                      // ch2/ch3 二维云台双轴原子角，A=pitch(0..180), B=yaw(0..180)
	ACTION_SONAR_ANGLE                       // 声呐扫描舵机角度，A=0..180 度
	ACTION_SONAR_PULSE                       // 声呐扫描舵机脉宽，A=ns（线上 µs×1000）
	ACTION_RESET_YAW                         // 清零 IMU yaw
)

// Action 是一条由命令处理器产出、交给应用层（Peripherals.ApplyAction）在安全门控后执行的延迟硬件请求。
type Action struct {
	Kind ActionKind // 动作类型，决定 A/B 各参数槽的物理语义
	A, B int32      // 通用整数参数槽（角度 0..180° 或脉宽 ns，详见 ActionKind 常量说明）
}

// Reply 是一个响应帧槽位；Valid=false 表示该槽未使用。
type Reply struct {
	Valid bool           // 该槽位是否包含待回传的协议响应帧
	Frame protocol.Frame // 待经 UART 发回上位机的协议 RSP 帧
}

// MAX_BATCH 限定单次调用处理的普通请求数与动作数。
// MAX_REPLIES 比 MAX_BATCH 多预留 1 个槽位，用于带外并发急停帧（保留原始 Dev/Seq 回包而不覆写已弹出的第 4 帧）。
const (
	MAX_BATCH   = 4
	MAX_REPLIES = MAX_BATCH + 1
)

// PID 增益允许范围（×1000，即 0..10）。
const (
	MIN_PID_GAIN int32 = 0
	MAX_PID_GAIN int32 = 10000
)

// Batch 是一次 HandleBatch 调用的结果：至多 MAX_REPLIES 个响应槽、MAX_BATCH 个动作槽、
// 本 tick 的主机输入快照，以及本批是否发生过被接受的 Stop。
type Batch struct {
	Replies      [MAX_REPLIES]Reply // 本批生成的响应帧固定数组（末槽专供带外急停，零堆分配）
	ReplyN       int                // Replies 中已填充的有效响应数（0..MAX_REPLIES）
	Actions      [MAX_BATCH]Action  // 本批产生的延迟硬件动作数组（急停或安全边沿跳变时不执行）
	ActionN      int                // Actions 中已填充的有效动作数（0..MAX_BATCH）
	Stop         bool               // 本批是否收到并执行了系统/底盘急停（置位时清空驾驶与动作并抑制同拍 START）
	stateChanged bool               // 本批是否发生过 SetMode/SetReady 状态跳变（拒绝同批后续延迟 Action）
	Host         control.HostInput  // 本拍送入 control.Update 的上位机驾驶输入（含最新/重放的锁存指令与心跳时间戳）
}

// latchedDrive 在 Offboard+Armed 期间锁存最近一条被接受的驾驶帧，供无新帧的 10ms 拍持续重放。
type latchedDrive struct {
	set      bool  // 是否存在有效锁存驾驶指令（急停/撤防/离 Offboard 时清零）
	wheel    bool  // true=直接轮速模式（left/right 有效）；false=油门转向模式（throttle/turn 有效）
	throttle int16 // 锁存的油门意图 [-100,100]
	turn     int16 // 锁存的转向意图 [-100,100]
	left     int16 // 锁存的左轮直控速度目标 [-100,100]
	right    int16 // 锁存的右轮直控速度目标 [-100,100]
}

// Handler 保存跨批次的 Offboard 链路状态（最近驾驶时间戳与最后驾驶指令锁存）。
type Handler struct {
	lastDriveMs int64        // 最近一次收到格式正确驾驶帧（或进入 Offboard/SetReady）的时间戳（ms），供链路超时判定
	drive       latchedDrive // 跨拍重放的最后一条被接受的驾驶命令
}

// NewHandler 构造零值 Handler。
func NewHandler() *Handler {
	return &Handler{}
}

// HandleBatch 处理最多 MAX_BATCH 个请求帧，返回 Batch 值副本（供宿主机单测）。
func (h *Handler) HandleBatch(frames []protocol.Frame, st *control.State, cfg control.Config, nowMs int64) Batch {
	var b Batch
	h.HandleBatchWithStopInto(&b, frames, protocol.Frame{}, false, st, cfg, nowMs)
	return b
}

// HandleBatchWithStopInto 直接写入调用方提供的 dst（避免在 STM32 有限栈上按值返回 Batch），
// 并支持追加一条满队带外急停帧（extraStop），保证已弹出的全部 MAX_BATCH 条普通帧都能保留原 RSP，
// 同时急停帧也回显原 Dev/Seq 并赢过整批。
func (h *Handler) HandleBatchWithStopInto(
	dst *Batch,
	frames []protocol.Frame,
	extraStop protocol.Frame,
	hasExtraStop bool,
	st *control.State,
	cfg control.Config,
	nowMs int64,
) {
	if st.Mode != control.MODE_OFFBOARD || !st.Armed {
		h.clearLatchedDrive()
	}

	*dst = Batch{}
	for i := 0; i < len(frames) && i < MAX_BATCH; i++ {
		if frames[i].Type != protocol.TYPE_REQ {
			continue
		}
		h.dispatch(dst, &frames[i], st, cfg, nowMs)
	}
	if hasExtraStop && extraStop.Type == protocol.TYPE_REQ {
		h.dispatch(dst, &extraStop, st, cfg, nowMs)
	}
	dst.Host.LastDriveMs = h.lastDriveMs
	if dst.Stop {
		control.Stop(st, nowMs)
		h.clearBatchState(dst)
		return
	}
	h.replayLatchedDrive(dst, st)
}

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

func (h *Handler) latchDrive(throttle, turn int16) {
	h.drive = latchedDrive{set: true, throttle: throttle, turn: turn}
}

func (h *Handler) latchWheel(left, right int16) {
	h.drive = latchedDrive{set: true, wheel: true, left: left, right: right}
}

func (h *Handler) clearLatchedDrive() {
	h.drive = latchedDrive{}
}

func (h *Handler) dispatch(b *Batch, f *protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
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

func (b *Batch) reply(req *protocol.Frame, result uint8) {
	var p [1]byte
	p[0] = result
	b.addReply(protocol.NewFrame(protocol.TYPE_RSP, req.Dev, req.Cmd, req.Seq, p[:]))
}

func (b *Batch) addReply(f protocol.Frame) {
	if b.ReplyN >= len(b.Replies) {
		return
	}
	b.Replies[b.ReplyN] = Reply{Valid: true, Frame: f}
	b.ReplyN++
}

func (b *Batch) addAction(a Action) {
	if b.ActionN >= len(b.Actions) {
		return
	}
	b.Actions[b.ActionN] = a
	b.ActionN++
}

func (h *Handler) clearBatchState(b *Batch) {
	b.Host.DriveSet = false
	b.Host.WheelSet = false
	b.Host.Throttle, b.Host.Turn = 0, 0
	b.Host.Left, b.Host.Right = 0, 0
	b.ActionN = 0
	h.clearLatchedDrive()
}

func (h *Handler) execStop(b *Batch, f *protocol.Frame, st *control.State, nowMs int64) {
	control.Stop(st, nowMs)
	b.Stop = true
	h.clearBatchState(b)
	b.reply(f, protocol.RESULT_OK)
}

func (b *Batch) requireTune(f *protocol.Frame, minLen uint8, supported bool, st *control.State) bool {
	if f.Len < minLen {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return false
	}
	if !supported {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return false
	}
	if b.Stop || !control.HostAllows(st, control.PERM_TUNE) {
		b.reply(f, protocol.RESULT_BUSY)
		return false
	}
	return true
}

// requireAction 校验延迟硬件动作类 PERM_TUNE 命令：若本批已发生 SetMode/SetReady 跳变，
// 拒绝同批后续 Action（返回 RESULT_BUSY），避免回 OK 却在应用层安全边沿被丢弃。
func (b *Batch) requireAction(f *protocol.Frame, minLen uint8, supported bool, st *control.State) bool {
	if !b.requireTune(f, minLen, supported, st) {
		return false
	}
	if b.stateChanged {
		b.reply(f, protocol.RESULT_BUSY)
		return false
	}
	return true
}
