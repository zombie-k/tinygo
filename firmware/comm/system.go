package comm

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// system 处理 DEV_SYSTEM 命令。
func (h *Handler) system(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	switch f.Cmd {
	case protocol.CMD_SYSTEM_STOP:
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
		b.reply(f, protocol.RESULT_UNSUPPORTED)
	default:
		b.reply(f, protocol.RESULT_UNKNOWN_CMD)
	}
}

func (h *Handler) setMode(b *Batch, f protocol.Frame, st *control.State, cfg control.Config, nowMs int64) {
	if b.Stop {
		b.reply(f, protocol.RESULT_BUSY)
		return
	}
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
	if mode == control.MODE_OFFBOARD && !cfg.AllowLink {
		b.reply(f, protocol.RESULT_UNSUPPORTED)
		return
	}
	// 非 Offboard 且本地已武装时禁止外部强行切模式（包括劫持进入 Offboard）。
	if st.Mode != control.MODE_OFFBOARD && st.Armed {
		b.reply(f, protocol.RESULT_BUSY)
		return
	}
	control.SetMode(st, cfg, mode, nowMs)
	if mode == control.MODE_OFFBOARD {
		h.lastDriveMs = nowMs
	}
	b.clearHostDrive()
	b.clearActions()
	h.clearLatchedDrive()
	b.reply(f, protocol.RESULT_OK)
}

func (h *Handler) setReady(b *Batch, f protocol.Frame, st *control.State, nowMs int64) {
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
		control.Arm(st)
		st.HostOK = true
		h.lastDriveMs = nowMs
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
	case 0:
		control.Disarm(st)
		if st.Mode == control.MODE_OFFBOARD {
			h.lastDriveMs = nowMs
		}
		b.clearHostDrive()
		b.clearActions()
		h.clearLatchedDrive()
		b.reply(f, protocol.RESULT_OK)
	default:
		b.reply(f, protocol.RESULT_BAD_PARAM)
	}
}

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
