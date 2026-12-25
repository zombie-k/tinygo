package relay

import (
	"encoding/binary"
	"encoding/json"
	"errors"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/vision/detect"
	"github.com/zombie-k/tinygo/vision/follow"
)

// VisionMeta 是视觉子系统本帧的检测与控制律诊断输出，直接复用 detect.Box、follow.Decision 与 follow.Command，
// 零重复 DTO 镜像结构体。
type VisionMeta struct {
	VisionMode   VisionMode       `json:"vision_mode,omitempty"`
	Detector     string           `json:"detector,omitempty"`
	FrameW       int              `json:"frame_w"`
	FrameH       int              `json:"frame_h"`
	FPS          float64          `json:"fps"`
	InferMs      float64          `json:"infer_ms,omitempty"`
	Boxes        []detect.Box     `json:"boxes,omitempty"`
	Decision     *follow.Decision `json:"decision,omitempty"`
	Cmd          *follow.Command  `json:"cmd,omitempty"`
	Deadzone     float64          `json:"deadzone,omitempty"`
	VertDeadzone float64          `json:"vert_deadzone,omitempty"`
	YawKp        float64          `json:"yaw_kp,omitempty"`
	YawKd        float64          `json:"yaw_kd,omitempty"`
	PitchKp      float64          `json:"pitch_kp,omitempty"`
	PitchKd      float64          `json:"pitch_kd,omitempty"`
}

// FrameMeta 是媒体帧的逻辑元数据；Telemetry 标记 json:"-"，由 EncodeMediaFrame 直接以 24B Protocol v2 二进制编码，
// 彻底消除 300B+ 遥测 JSON 膨胀。
type FrameMeta struct {
	TimestampMs int64               `json:"ts_ms"`
	Owner       Owner               `json:"owner"`
	Telemetry   *protocol.Telemetry `json:"-"`
	Vision      *VisionMeta         `json:"vision,omitempty"`
}

// MediaFrame 是逻辑层同步媒体帧：元数据 + 可选 24B 紧凑二进制遥测 + 可选原始 JPEG 字节。
type MediaFrame struct {
	Meta FrameMeta
	JPEG []byte
}

// EncodeMediaFrame 按紧凑二进制布局编码媒体帧：
//
//	[u16 meta_json_len BE][meta_json][u8 raw_telemetry_len (0 or 24)][24B binary telemetry][jpeg_bytes]
func EncodeMediaFrame(mf MediaFrame) ([]byte, error) {
	metaBytes, err := json.Marshal(mf.Meta)
	if err != nil {
		return nil, err
	}
	if len(metaBytes) > 0xFFFF {
		return nil, ErrFrameTooLarge
	}
	telLen := 0
	var telFrame protocol.Frame
	if mf.Meta.Telemetry != nil {
		telLen = protocol.TELEMETRY_LEN
		telFrame = protocol.EncodeTelemetry(*mf.Meta.Telemetry, 0)
	}
	total := 2 + len(metaBytes) + 1 + telLen + len(mf.JPEG)
	if total > MaxFrameBytes {
		return nil, ErrFrameTooLarge
	}
	out := make([]byte, total)
	binary.BigEndian.PutUint16(out[0:2], uint16(len(metaBytes)))
	off := 2
	off += copy(out[off:], metaBytes)
	out[off] = byte(telLen)
	off++
	if telLen > 0 {
		off += copy(out[off:], telFrame.Payload[:protocol.TELEMETRY_LEN])
	}
	copy(out[off:], mf.JPEG)
	return out, nil
}

// DecodeMediaFrame 解码紧凑媒体帧：[u16 meta_json_len][meta_json][u8 raw_telemetry_len][24B telemetry][jpeg_bytes]。
func DecodeMediaFrame(raw []byte) (MediaFrame, error) {
	if len(raw) < 3 {
		return MediaFrame{}, errors.New("relay: media frame too short")
	}
	metaLen := int(binary.BigEndian.Uint16(raw[0:2]))
	if metaLen == 0 || 2+metaLen+1 > len(raw) {
		return MediaFrame{}, errors.New("relay: invalid media meta length")
	}
	var mf MediaFrame
	if err := json.Unmarshal(raw[2:2+metaLen], &mf.Meta); err != nil {
		return MediaFrame{}, err
	}
	telLenOff := 2 + metaLen
	telLen := int(raw[telLenOff])
	telStart := telLenOff + 1
	if telStart+telLen > len(raw) {
		return MediaFrame{}, errors.New("relay: truncated binary telemetry in media frame")
	}
	switch telLen {
	case 0:
		mf.Meta.Telemetry = nil
	case protocol.TELEMETRY_LEN:
		fr := protocol.NewFrame(protocol.TYPE_EVT, protocol.DEV_SYSTEM, protocol.CMD_EVT_TELEMETRY, 0, raw[telStart:telStart+telLen])
		tel, ok := protocol.DecodeTelemetry(fr)
		if !ok {
			return MediaFrame{}, errors.New("relay: invalid binary telemetry payload")
		}
		mf.Meta.Telemetry = &tel
	default:
		return MediaFrame{}, errors.New("relay: unsupported binary telemetry length")
	}
	jpegStart := telStart + telLen
	if jpegStart < len(raw) {
		mf.JPEG = raw[jpegStart:]
	}
	return mf, nil
}
