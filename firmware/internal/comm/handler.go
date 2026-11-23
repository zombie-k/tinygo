package comm

import "github.com/zombie-k/tinygo/pkg/protocol"

// Action 是协议层解析出的动作（主循环执行，本包不碰硬件）。
type Action struct {
	Kind     uint8
	Throttle int16
	Turn     int16
	Left     int16
	Right    int16
	Angle    uint8
	Channel  uint8
	Mode     uint8
	Ready    bool
	HasReady bool
	TeleOn   bool
	HasTele  bool
}

const (
	ActNone uint8 = iota
	ActStop
	ActDrive
	ActWheel
	ActSteerAngle
	ActSonarServo
	ActSetMode
	ActSetReady
	ActSetTelemetry
	ActPing
)

// Handle 解析一帧请求，返回动作 + 可选应答帧（ok=false 表示无应答）。
func Handle(f protocol.Frame) (Action, protocol.Frame, bool) {
	if f.Type != protocol.TypeReq {
		return Action{}, protocol.Frame{}, false
	}
	switch f.Dev {
	case protocol.DevSystem:
		return handleSystem(f)
	case protocol.DevChassis:
		return handleChassis(f)
	case protocol.DevSteering:
		return handleSteering(f)
	case protocol.DevSonar:
		return handleSonar(f)
	default:
		return Action{}, reply(f, protocol.ResultUnknownCmd), true
	}
}

func handleSystem(f protocol.Frame) (Action, protocol.Frame, bool) {
	switch f.Cmd {
	case protocol.CmdSystemStop:
		return Action{Kind: ActStop}, reply(f, protocol.ResultOK), true
	case protocol.CmdSystemPing:
		return Action{Kind: ActPing}, reply(f, protocol.ResultOK), true
	case protocol.CmdSystemSetMode:
		if f.Len < 1 {
			return Action{}, reply(f, protocol.ResultBadParam), true
		}
		return Action{Kind: ActSetMode, Mode: f.Payload[0]}, reply(f, protocol.ResultOK), true
	case protocol.CmdSystemSetReady:
		if f.Len < 1 {
			return Action{}, reply(f, protocol.ResultBadParam), true
		}
		return Action{Kind: ActSetReady, Ready: f.Payload[0] != 0, HasReady: true}, reply(f, protocol.ResultOK), true
	case protocol.CmdSystemSetTelemetry:
		if f.Len < 1 {
			return Action{}, reply(f, protocol.ResultBadParam), true
		}
		return Action{Kind: ActSetTelemetry, TeleOn: f.Payload[0] != 0, HasTele: true}, reply(f, protocol.ResultOK), true
	default:
		return Action{}, reply(f, protocol.ResultUnknownCmd), true
	}
}

func handleChassis(f protocol.Frame) (Action, protocol.Frame, bool) {
	switch f.Cmd {
	case protocol.CmdChassisStop:
		return Action{Kind: ActStop}, reply(f, protocol.ResultOK), true
	case protocol.CmdChassisDrive:
		if f.Len < 2 {
			return Action{}, reply(f, protocol.ResultBadParam), true
		}
		return Action{Kind: ActDrive, Throttle: int16(int8(f.Payload[0])), Turn: int16(int8(f.Payload[1]))}, reply(f, protocol.ResultOK), true
	case protocol.CmdChassisWheel:
		if f.Len < 2 {
			return Action{}, reply(f, protocol.ResultBadParam), true
		}
		return Action{Kind: ActWheel, Left: int16(int8(f.Payload[0])), Right: int16(int8(f.Payload[1]))}, reply(f, protocol.ResultOK), true
	default:
		return Action{}, reply(f, protocol.ResultUnknownCmd), true
	}
}

func handleSteering(f protocol.Frame) (Action, protocol.Frame, bool) {
	switch f.Cmd {
	case protocol.CmdSteeringAngle:
		if f.Len < 1 {
			return Action{}, reply(f, protocol.ResultBadParam), true
		}
		return Action{Kind: ActSteerAngle, Angle: f.Payload[0], Channel: 0}, reply(f, protocol.ResultOK), true
	case protocol.CmdSteeringCenter:
		return Action{Kind: ActSteerAngle, Angle: 90, Channel: 0}, reply(f, protocol.ResultOK), true
	default:
		return Action{}, reply(f, protocol.ResultUnknownCmd), true
	}
}

func handleSonar(f protocol.Frame) (Action, protocol.Frame, bool) {
	switch f.Cmd {
	case protocol.CmdSonarSetServo:
		if f.Len < 1 {
			return Action{}, reply(f, protocol.ResultBadParam), true
		}
		return Action{Kind: ActSonarServo, Angle: f.Payload[0], Channel: 1}, reply(f, protocol.ResultOK), true
	default:
		return Action{}, reply(f, protocol.ResultUnknownCmd), true
	}
}

func reply(req protocol.Frame, code uint8) protocol.Frame {
	return protocol.NewFrame(protocol.TypeRsp, req.Dev, req.Cmd, req.Seq, []byte{code})
}
