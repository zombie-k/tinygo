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
	ACTION_STEERING_ANGLE                    // 转向舵机角度，A=0..180 度
	ACTION_STEERING_PULSE                    // 转向舵机脉宽，A=ns（线上 µs×1000）
	ACTION_STEERING_CENTER                   // 转向舵机回中（二维云台固件同时回中俯仰+水平）
	ACTION_GIMBAL_ANGLE                      // 二维云台双轴原子角，A=pitch(0..180), B=yaw(0..180)
	ACTION_SONAR_ANGLE                       // 声呐扫描舵机角度，A=0..180 度
	ACTION_RESET_YAW                         // 清零 IMU yaw
)

// Action 是一条延迟硬件请求。
type Action struct {
	Kind    ActionKind
	A, B, C int32
}

// Reply 是一个响应帧槽位；Valid=false 表示该槽未使用。
type Reply struct {
	Valid bool
	Frame protocol.Frame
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
	Replies [MAX_REPLIES]Reply
	ReplyN  int
	Actions [MAX_BATCH]Action
	ActionN int
	Stop    bool
	Host    control.HostInput
}

type latchedDrive struct {
	set      bool
	wheel    bool
	throttle int16
	turn     int16
	left     int16
	right    int16
}

// Handler 保存跨批次的 Offboard 链路状态（最近驾驶时间戳与最后驾驶指令锁存）。
type Handler struct {
	lastDriveMs int64
	drive       latchedDrive
}

// NewHandler 构造零值 Handler。
func NewHandler() *Handler {
	return &Handler{}
}

// HandleBatch 处理最多 MAX_BATCH 个请求帧，返回 Batch 值副本（供宿主机单测）。
func (h *Handler) HandleBatch(frames []protocol.Frame, st *control.State, cfg control.Config, nowMs int64) Batch {
	var b Batch
	h.HandleBatchInto(&b, frames, st, cfg, nowMs)
	return b
}

// HandleBatchInto 直接写入调用方提供的 dst，避免在 STM32 有限栈上按值返回 Batch。
func (h *Handler) HandleBatchInto(dst *Batch, frames []protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	h.HandleBatchWithStopInto(dst, frames, protocol.Frame{}, false, st, cfg, nowMs)
}

// HandleBatchWithStopInto 在 HandleBatchInto 基础上支持追加一条满队带外急停帧（extraStop），
// 保证已弹出的全部 MAX_BATCH 条普通帧都能保留原 RSP，同时急停帧也回显原 Dev/Seq 并赢过整批。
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
		f := frames[i]
		if f.Type != protocol.TYPE_REQ {
			continue
		}
		h.dispatch(dst, f, st, cfg, nowMs)
	}
	if hasExtraStop && extraStop.Type == protocol.TYPE_REQ {
		h.dispatch(dst, extraStop, st, cfg, nowMs)
	}
	dst.Host.LastDriveMs = h.lastDriveMs
	if dst.Stop {
		control.Stop(st, nowMs)
		dst.clearHostDrive()
		dst.clearActions()
		h.clearLatchedDrive()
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

func (b *Batch) reply(req protocol.Frame, result uint8) {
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

func (b *Batch) clearHostDrive() {
	b.Host.DriveSet = false
	b.Host.WheelSet = false
	b.Host.Throttle, b.Host.Turn = 0, 0
	b.Host.Left, b.Host.Right = 0, 0
}

func (b *Batch) clearActions() {
	b.ActionN = 0
}
