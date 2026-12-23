package relay

import (
	"encoding/binary"
	"encoding/json"
	"errors"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

// VisionBox 是检测框（像素坐标）；Keypoints 可选，每项为 [x, y, conf]（原图像素坐标与单点置信度）。
// 无关键点模型保持 nil + omitempty，零额外线缆开销。
type VisionBox struct {
	X         float64      `json:"x"`
	Y         float64      `json:"y"`
	W         float64      `json:"w"`
	H         float64      `json:"h"`
	Score     float64      `json:"score"`
	Keypoints [][3]float64 `json:"keypoints,omitempty"`
}

// VisionMeta 是视觉插件本帧的检测结果与算法期望输出（Setpoint；非视觉固件时 FrameMeta.Vision 为 nil）。
type VisionMeta struct {
	VisionMode     string      `json:"vision_mode,omitempty"`
	Detector       string      `json:"detector"`
	TrackMode      string      `json:"track_mode"`
	State          string      `json:"state"`
	BlockReason    string      `json:"block_reason,omitempty"`
	FrameW         int         `json:"frame_w"`
	FrameH         int         `json:"frame_h"`
	FPS            float64     `json:"fps"`
	InferMs        float64     `json:"infer_ms"`
	Boxes          []VisionBox `json:"boxes,omitempty"`
	HasSelected    bool        `json:"has_selected"`
	SelectedIndex  int         `json:"selected_index"`
	RawBox         VisionBox   `json:"raw_box,omitempty"`
	SelectedBox    VisionBox   `json:"selected_box,omitempty"`
	TrackLocked    bool        `json:"track_locked"`
	HorizErr       float64     `json:"horiz_err"`
	VertErr        float64     `json:"vert_err"`
	Deadzone       float64     `json:"deadzone"`
	VertDeadzone   float64     `json:"vert_deadzone"`
	BoxDistMM      float64     `json:"box_dist_mm"`
	PitchDistMM    float64     `json:"pitch_dist_mm"`
	YawOffsetDeg   float64     `json:"yaw_offset_deg"`
	TargetThrottle int8        `json:"target_throttle"`
	TargetTurn     int8        `json:"target_turn"`
	TargetPitch    int         `json:"target_pitch"`
	TargetYawSet   bool        `json:"target_yaw_set,omitempty"`
	TargetYaw      int         `json:"target_yaw"`
	YawKp          float64     `json:"yaw_kp"`
	YawKd          float64     `json:"yaw_kd"`
	PitchKp        float64     `json:"pitch_kp"`
	PitchKd        float64     `json:"pitch_kd"`
}

// FrameMeta 是 MEDIA_FRAME 的结构化元数据头：
//   - Telemetry：下位机 STM32 实际状态反馈（单一真相源 pkg/protocol.Telemetry）；
//   - Vision：树莓派视觉本帧检测与算法期望输出（无视觉插件时为 nil）。
type FrameMeta struct {
	TimestampMs int64               `json:"ts_ms"`
	Owner       Owner               `json:"owner"`
	Telemetry   *protocol.Telemetry `json:"telemetry,omitempty"`
	Vision      *VisionMeta         `json:"vision,omitempty"`
}

// MediaFrame 是逻辑层一帧完整同步数据：元数据 + 可选原始 JPEG 字节（零 Base64 膨胀）。
type MediaFrame struct {
	Meta FrameMeta
	JPEG []byte
}

// EncodeMediaFrame 编码为 [4B metaLen BE][JSON Meta][原始 JPEG 字节]。
func EncodeMediaFrame(mf MediaFrame) ([]byte, error) {
	metaBytes, err := json.Marshal(mf.Meta)
	if err != nil {
		return nil, err
	}
	if 4+len(metaBytes)+len(mf.JPEG) > MaxFrameBytes {
		return nil, ErrFrameTooLarge
	}
	out := make([]byte, 4+len(metaBytes)+len(mf.JPEG))
	binary.BigEndian.PutUint32(out[0:4], uint32(len(metaBytes)))
	copy(out[4:4+len(metaBytes)], metaBytes)
	copy(out[4+len(metaBytes):], mf.JPEG)
	return out, nil
}

// DecodeMediaFrame 从逻辑帧字节流解析出 Meta 与原始 JPEG 切片。
func DecodeMediaFrame(raw []byte) (MediaFrame, error) {
	if len(raw) < 4 {
		return MediaFrame{}, errors.New("relay: media frame too short")
	}
	metaLenU32 := binary.BigEndian.Uint32(raw[0:4])
	if metaLenU32 == 0 || uint64(metaLenU32) > uint64(len(raw)-4) {
		return MediaFrame{}, errors.New("relay: invalid media meta length")
	}
	metaLen := int(metaLenU32)
	var mf MediaFrame
	if err := json.Unmarshal(raw[4:4+metaLen], &mf.Meta); err != nil {
		return MediaFrame{}, err
	}
	if 4+metaLen < len(raw) {
		mf.JPEG = raw[4+metaLen:]
	}
	return mf, nil
}
