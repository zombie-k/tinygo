// Package comm 是固件侧 Protocol v2 UART 命令路由器：将解码后的请求帧翻译为响应帧、
// 延迟外设动作（Action）与单拍 HostInput 快照。
//
// 核心约束：
//   - 所有能力判断严格使用编译期标量 caps 参数（而非 cfg.Caps），确保 TinyGo/LLVM 真 DCE 裁剪；
//   - 固定数组 Batch、零堆分配（AllocsPerRun == 0）、仅限主循环单协程调用；
//   - 完整实现 Protocol v2（含 CMD_CHASSIS_TURN_ANGLE / CMD_CHASSIS_DRIVE_DIST），仅保留强类型实时控制与配置命令。
package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// ActionKind 标识需由 runtime 外设层在控制步进前同步生效的配置/复位/覆盖请求。
type ActionKind uint8

const (
	ACTION_NONE            ActionKind = iota
	ACTION_STEERING_ANGLE             // ch0 前轮转向舵机角度覆盖，A=0..180°
	ACTION_STEERING_PULSE             // ch0 前轮转向舵机脉宽覆盖，A=µs
	ACTION_STEERING_CENTER            // ch0 前轮转向舵机清除覆盖并回中
	ACTION_GIMBAL_ANGLE               // ch2/ch3 二维云台双轴目标角，A=pitch, B=yaw
	ACTION_SONAR_ANGLE                // ch1 声呐扫描舵机角度覆盖，A=0..180°
	ACTION_SONAR_PULSE                // ch1 声呐扫描舵机脉宽覆盖，A=µs
	ACTION_RESET_YAW                  // 清零 IMU 偏航角积分
)

// Action 是命令层交付给 runtime 的轻量值对象。
type Action struct {
	Kind ActionKind
	A, B int32
}

// Reply 是一个响应帧槽位。
type Reply struct {
	Valid bool
	Frame protocol.Frame
}

const (
	MAX_BATCH   = 4
	MAX_REPLIES = MAX_BATCH + 1 // 末槽专供满队带外急停帧回显原始 Dev/Seq

	MIN_PID_GAIN              int32 = 0
	MAX_PID_GAIN              int32 = 10000
	MAX_HEADING_GAIN          int32 = 10000
	MAX_HEADING_DEADBAND_CDEG int32 = 2000
)

// Batch 是一拍命令批处理的固定数组输出（静态嵌入 runtime.App，零堆分配）。
type Batch struct {
	Replies      [MAX_REPLIES]Reply
	ReplyN       int
	Actions      [MAX_BATCH]Action
	ActionN      int
	Stop         bool
	stateChanged bool
	Host         control.HostInput
}

// Handler 保存跨拍的 Offboard 驾驶锁存与心跳时间戳。
type Handler struct {
	drive control.HostInput
}

// NewHandler 构造零值 Handler。
func NewHandler() *Handler {
	return &Handler{}
}

// HandleBatch 便于宿主机单测的便捷封装。
func (h *Handler) HandleBatch(
	frames []protocol.Frame,
	st *control.State,
	cfg *control.Config,
	caps control.Caps,
	nowMs uint32,
) Batch {
	var b Batch
	h.HandleBatchWithStopInto(&b, frames, protocol.Frame{}, false, st, cfg, caps, nowMs)
	return b
}

// HandleBatchWithStopInto 直接写入调用方预分配的 dst，避免在 STM32 4KB 栈上按值返回大结构。
// caps 必须以编译期常量传入以触发 TinyGo/LLVM 真 DCE。
func (h *Handler) HandleBatchWithStopInto(
	dst *Batch,
	frames []protocol.Frame,
	extraStop protocol.Frame,
	hasExtraStop bool,
	st *control.State,
	cfg *control.Config,
	caps control.Caps,
	nowMs uint32,
) {
	if st.Mode != control.MODE_OFFBOARD || !st.Armed {
		h.clearLatchedDrive()
	}

	*dst = Batch{}
	for i := 0; i < len(frames) && i < MAX_BATCH; i++ {
		if frames[i].Type != protocol.TYPE_REQ {
			continue
		}
		h.dispatch(dst, &frames[i], st, cfg, caps, nowMs)
	}
	if hasExtraStop && extraStop.Type == protocol.TYPE_REQ {
		h.dispatch(dst, &extraStop, st, cfg, caps, nowMs)
	}

	if dst.Stop {
		control.Stop(st, nowMs)
		h.clearBatchState(dst)
		dst.Host.LastDriveMs = h.drive.LastDriveMs
		dst.Host.HasDriveMs = h.drive.HasDriveMs
		return
	}

	// 单点合成 dst.Host：保留本拍新触发的 Maneuver 请求，其余情况重放锁存的 Drive/Wheel。
	pendingManeuver := dst.Host.Maneuver
	if st.Mode == control.MODE_OFFBOARD && st.Armed && pendingManeuver.Kind == control.MANEUVER_KIND_NONE &&
		(h.drive.DriveSet || h.drive.WheelSet) {
		dst.Host = h.drive
	} else {
		dst.Host.LastDriveMs = h.drive.LastDriveMs
		dst.Host.HasDriveMs = h.drive.HasDriveMs
	}
	dst.Host.Maneuver = pendingManeuver
}

func (h *Handler) latchDrive(throttle, turn int16) {
	h.drive.DriveSet = true
	h.drive.Throttle, h.drive.Turn = throttle, turn
	h.drive.WheelSet = false
	h.drive.Left, h.drive.Right = 0, 0
}

func (h *Handler) latchWheel(left, right int16) {
	h.drive.WheelSet = true
	h.drive.Left, h.drive.Right = left, right
	h.drive.DriveSet = false
	h.drive.Throttle, h.drive.Turn = 0, 0
}

func (h *Handler) clearLatchedDrive() {
	h.drive.DriveSet = false
	h.drive.WheelSet = false
	h.drive.Throttle, h.drive.Turn = 0, 0
	h.drive.Left, h.drive.Right = 0, 0
}

func (h *Handler) touchHeartbeat(nowMs uint32) {
	h.drive.LastDriveMs = nowMs
	h.drive.HasDriveMs = true
}

func (h *Handler) dispatch(
	b *Batch,
	f *protocol.Frame,
	st *control.State,
	cfg *control.Config,
	caps control.Caps,
	nowMs uint32,
) {
	switch f.Dev {
	case protocol.DEV_SYSTEM:
		h.system(b, f, st, cfg, caps, nowMs)
	case protocol.DEV_CHASSIS:
		h.chassis(b, f, st, cfg, caps, nowMs)
	case protocol.DEV_STEERING:
		h.steering(b, f, cfg, caps)
	case protocol.DEV_SONAR:
		h.sonar(b, f, cfg, caps)
	case protocol.DEV_IMU:
		h.imu(b, f, caps)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func (b *Batch) reply(req *protocol.Frame, result protocol.Result) {
	var p [1]byte
	p[0] = byte(result)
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
	b.Host.Maneuver = control.ManeuverReq{}
	b.ActionN = 0
	h.clearLatchedDrive()
}

func (h *Handler) execStop(b *Batch, f *protocol.Frame, st *control.State, nowMs uint32) {
	control.Stop(st, nowMs)
	b.Stop = true
	h.clearBatchState(b)
	b.reply(f, protocol.RESULT_OK)
}

func (b *Batch) requireTune(f *protocol.Frame, minLen uint8, supported bool) bool {
	if f.Len < minLen {
		b.reply(f, protocol.RESULT_BAD_PARAM)
		return false
	}
	if !supported {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return false
	}
	if b.Stop {
		b.reply(f, protocol.RESULT_BUSY)
		return false
	}
	return true
}

func (b *Batch) requireAction(f *protocol.Frame, minLen uint8, supported bool) bool {
	if !b.requireTune(f, minLen, supported) {
		return false
	}
	if b.stateChanged {
		b.reply(f, protocol.RESULT_BUSY)
		return false
	}
	return true
}
