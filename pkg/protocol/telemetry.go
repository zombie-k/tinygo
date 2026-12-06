// 本文件定义 System.Telemetry 事件的 16 字节定长载荷（TYPE_EVT / DEV_SYSTEM /
// CMD_EVT_TELEMETRY）。多字节字段一律大端序，与帧头字节序一致；有符号字段
// 用补码表示。遥测是单向事件：控制 tick 填充快照，UART 发送侧编码，上位机
// 解码，不产生响应。编解码均为纯函数，不分配内存。
// 安全边界：距离 0xFFFF 表示本次读数无效；编码器速度在采样侧饱和到 int16。

package protocol

// Telemetry 是 System.Telemetry 事件携带的 16 字节载荷，字段布局：
//
//	偏移  类型  字段
//	0     u8    mode
//	1     u8    flags（位定义见下）
//	2     i8    throttle
//	3     i8    turn
//	4-5   u16   distance，单位 mm，0xFFFF 表示无效
//	6-7   u16   IR mask
//	8-9   u16   line mask（仅低 5 位有效）
//	10-11 i16   yaw，单位 0.01 度
//	12-13 i16   左编码器速度，counts/s（已饱和）
//	14-15 i16   右编码器速度，counts/s（已饱和）
//
// flags 位定义：bit0 armed、bit1 PS2 正常、bit2 避障进行中、bit3 有障碍、
// bit4 IMU 有效、bit5 循迹见线、bit6 Link 模式、bit7 failsafe 锁存。
type Telemetry struct {
	Mode, Flags                  uint8
	Throttle, Turn               int8
	DistanceMM, IRMask, LineMask uint16
	YawCenti, EncL, EncR         int16
}

const TELEMETRY_LEN = 16

// EncodeTelemetry 将 t 序列化为序号 seq 的 TYPE_EVT System.Telemetry 帧，
// 返回固定数组承载的 Frame（不分配内存）。16 位字段按大端序拆分，有符号
// 字段先转无符号再取字节，保持补码位模式。
func EncodeTelemetry(t Telemetry, seq uint8) Frame {
	var p [TELEMETRY_LEN]byte
	p[0] = t.Mode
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
	return NewFrame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, seq, p[:])
}

// DecodeTelemetry 解析遥测帧。仅当帧头为 TYPE_EVT/DEV_SYSTEM/CMD_EVT_TELEMETRY
// 且 f.Len 恰好为 16 时返回 (t, true)，避免把其他 16 字节帧或截断载荷误判为遥测。
func DecodeTelemetry(f Frame) (Telemetry, bool) {
	if f.Type != TYPE_EVT || f.Dev != DEV_SYSTEM || f.Cmd != CMD_EVT_TELEMETRY || f.Len != TELEMETRY_LEN {
		return Telemetry{}, false
	}
	p := f.Payload[:TELEMETRY_LEN]
	return Telemetry{
		Mode:       p[0],
		Flags:      p[1],
		Throttle:   int8(p[2]),
		Turn:       int8(p[3]),
		DistanceMM: uint16(p[4])<<8 | uint16(p[5]),
		IRMask:     uint16(p[6])<<8 | uint16(p[7]),
		LineMask:   uint16(p[8])<<8 | uint16(p[9]),
		YawCenti:   int16(uint16(p[10])<<8 | uint16(p[11])),
		EncL:       int16(uint16(p[12])<<8 | uint16(p[13])),
		EncR:       int16(uint16(p[14])<<8 | uint16(p[15])),
	}, true
}
