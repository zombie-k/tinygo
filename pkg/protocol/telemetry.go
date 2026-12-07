// 本文件定义 System.Telemetry 事件的 24 字节定长载荷（TYPE_EVT / DEV_SYSTEM /
// CMD_EVT_TELEMETRY）。前 16 字节与 v1 布局完全一致，后 8 字节补充故障原因、
// 速度档、扩展标志、实际左右轮 PWM 及俯仰/水平/声呐舵机当前角度。
// 多字节字段一律大端序，有符号字段用补码表示。编解码均为纯函数、零堆分配。
//
// 安全与兼容边界：
//   - 距离 0xFFFF 表示本次超声读数无效；
//   - 舵机角度 0xFF（ANGLE_INVALID）表示该车型无此舵机或尚未就绪；
//   - DecodeTelemetry 同时兼容旧固件 16 字节（TELEMETRY_V1_LEN）与新固件 24 字节
//     （TELEMETRY_LEN），确保新上位机无缝读取未重刷的旧固件。
package protocol

const (
	// TELEMETRY_V1_LEN 是旧版基础遥测长度（16 字节，保留向后兼容解码）。
	TELEMETRY_V1_LEN = 16
	// TELEMETRY_LEN 是当前完整遥测载荷长度（24 字节，仍低于 MAX_PAYLOAD=32）。
	TELEMETRY_LEN = 24

	// ANGLE_INVALID 表示无此舵机轴或角度未知。
	ANGLE_INVALID uint8 = 0xFF
)

// Telemetry 是 System.Telemetry 事件承载的 STM32 全局遥测快照（同时也是 pkg/relay JSON Meta 的唯一真相源）。
//
// 字段布局（总计 24 字节，大端序）：
//
//	偏移   类型  字段
//	0      u8    Mode（0 RC / 1 AutoLine / 2 AutoAvoid / 3 Offboard）
//	1      u8    Flags（bit0 armed, bit1 PS2, bit2 avoid, bit3 obstacle, bit4 IMU, bit5 line, bit6 link, bit7 failsafe）
//	2      i8    Throttle（期望油门 -100..100）
//	3      i8    Turn（期望转向 -100..100）
//	4-5    u16   DistanceMM（超声距离 mm，0xFFFF 无效）
//	6-7    u16   IRMask（bit0 左红外，bit1 右红外）
//	8-9    u16   LineMask（低 5 位循迹阵列）
//	10-11  i16   YawCenti（IMU 偏航 0.01°）
//	12-13  i16   EncL（左编码器速度 counts/s）
//	14-15  i16   EncR（右编码器速度 counts/s）
//	--- 以下 8 字节为扩展段（v1 16B 帧解码时自动填安全默认值） ---
//	16     u8    FailsafeReason（与 control.FailsafeReason 编号一致）
//	17     u8    Level（当前速度档 0..90）
//	18     u8    Flags2（FLAG2_* 位定义）
//	19     i8    PWML（实际输出到 TB6612 左轮占空比 -100..100）
//	20     i8    PWMR（实际输出到 TB6612 右轮占空比 -100..100）
//	21     u8    PitchDeg（俯仰/转向舵机当前角 0..180°，0xFF 无）
//	22     u8    YawDeg（水平云台当前角 0..180°，0xFF 无）
//	23     u8    SonarDeg（声呐扫描舵机当前角 0..180°，0xFF 无）
type Telemetry struct {
	Mode           Mode           `json:"mode"`
	Flags          uint8          `json:"flags"`
	Throttle       int8           `json:"throttle"`
	Turn           int8           `json:"turn"`
	DistanceMM     uint16         `json:"distance_mm"`
	IRMask         uint16         `json:"ir_mask"`
	LineMask       uint16         `json:"line_mask"`
	YawCenti       int16          `json:"yaw_cdeg"`
	EncL           int16          `json:"enc_l"`
	EncR           int16          `json:"enc_r"`
	FailsafeReason FailsafeReason `json:"failsafe_reason"`
	Level          uint8          `json:"level"`
	Flags2         uint8          `json:"flags2"`
	PWML           int8           `json:"pwm_l"`
	PWMR           int8           `json:"pwm_r"`
	PitchDeg       uint8          `json:"pitch_deg"`
	YawDeg         uint8          `json:"yaw_deg"`
	SonarDeg       uint8          `json:"sonar_deg"`
}

// EncodeTelemetry 将 t 序列化为序号 seq 的 24 字节 TYPE_EVT System.Telemetry 帧，零堆分配。
func EncodeTelemetry(t Telemetry, seq uint8) Frame {
	var p [TELEMETRY_LEN]byte
	p[0] = byte(t.Mode)
	p[1] = t.Flags
	p[2] = byte(t.Throttle)
	p[3] = byte(t.Turn)
	p[4] = byte(t.DistanceMM >> 8)
	p[5] = byte(t.DistanceMM)
	p[6] = byte(t.IRMask >> 8)
	p[7] = byte(t.IRMask)
	p[8] = byte(t.LineMask >> 8)
	p[9] = byte(t.LineMask)
	p[10] = byte(uint16(t.YawCenti) >> 8)
	p[11] = byte(t.YawCenti)
	p[12] = byte(uint16(t.EncL) >> 8)
	p[13] = byte(t.EncL)
	p[14] = byte(uint16(t.EncR) >> 8)
	p[15] = byte(t.EncR)
	p[16] = byte(t.FailsafeReason)
	p[17] = t.Level
	p[18] = t.Flags2
	p[19] = byte(t.PWML)
	p[20] = byte(t.PWMR)
	p[21] = t.PitchDeg
	p[22] = t.YawDeg
	p[23] = t.SonarDeg
	return NewFrame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, seq, p[:])
}

// DecodeTelemetry 解析遥测帧，兼容旧版 16 字节与当前 24 字节。
func DecodeTelemetry(f Frame) (Telemetry, bool) {
	if f.Type != TYPE_EVT || f.Dev != DEV_SYSTEM || f.Cmd != CMD_EVT_TELEMETRY {
		return Telemetry{}, false
	}
	if f.Len != TELEMETRY_V1_LEN && f.Len != TELEMETRY_LEN {
		return Telemetry{}, false
	}
	p := f.Payload[:f.Len]
	t := Telemetry{
		Mode:       Mode(p[0]),
		Flags:      p[1],
		Throttle:   int8(p[2]),
		Turn:       int8(p[3]),
		DistanceMM: uint16(p[4])<<8 | uint16(p[5]),
		IRMask:     uint16(p[6])<<8 | uint16(p[7]),
		LineMask:   uint16(p[8])<<8 | uint16(p[9]),
		YawCenti:   int16(uint16(p[10])<<8 | uint16(p[11])),
		EncL:       int16(uint16(p[12])<<8 | uint16(p[13])),
		EncR:       int16(uint16(p[14])<<8 | uint16(p[15])),
		PitchDeg:   ANGLE_INVALID,
		YawDeg:     ANGLE_INVALID,
		SonarDeg:   ANGLE_INVALID,
	}
	if f.Len == TELEMETRY_LEN {
		t.FailsafeReason = FailsafeReason(p[16])
		t.Level = p[17]
		t.Flags2 = p[18]
		t.PWML = int8(p[19])
		t.PWMR = int8(p[20])
		t.PitchDeg = p[21]
		t.YawDeg = p[22]
		t.SonarDeg = p[23]
	}
	return t, true
}
