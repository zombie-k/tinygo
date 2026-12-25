// Package protocol 实现小车固件、边缘代理与上位机共用的 Protocol v2 二进制帧编解码。
//
// 帧格式（多字节字段均为大端序，PAYLOAD 内部字段由各命令/遥测布局定义）：
//
//	偏移  字段     长度  说明
//	0     SYNC0    1     固定 0xAA
//	1     SYNC1    1     固定 0x55
//	2     VER      1     协议版本，固定 0x02（Protocol v2）
//	3     TYPE     1     0x01 请求 / 0x02 响应 / 0x03 事件
//	4     DEV      1     设备编号（见 generated_gen.go）
//	5     CMD      1     命令编号（见 generated_gen.go）
//	6     SEQ      1     序号，响应原样回显
//	7     LEN      1     PAYLOAD 长度，0..32
//	8..   PAYLOAD  LEN   载荷
//	N+1   CRC8     1     多项式 0x07、初值 0，覆盖 VER..PAYLOAD
//	N+2   TAIL     1     固定 0xED
//
// 并发与零分配约束：
//   - Encode / Decoder.Feed / EncodeTelemetry / DecodeTelemetry 热路径严格 0 allocs/op；
//   - Decoder 无共享状态，单 goroutine/单主循环持有；Mailbox 为无锁 SPSC 队列；
//   - 本包不导入 machine / time / fmt / unsafe，可同时编译到 TinyGo Cortex-M3 与宿主机 Go。
package protocol

// Frame 表示一帧解析后的协议数据。Len 为 Payload 有效字节数（0..MAX_PAYLOAD）；
// 采用固定长度数组以避免堆分配。
type Frame struct {
	Type    uint8
	Dev     uint8
	Cmd     uint8
	Seq     uint8
	Len     uint8
	Payload [MAX_PAYLOAD]byte
}

// NewFrame 构造 Frame 并将 payload 拷贝到固定数组；超长部分按 MAX_PAYLOAD 截断。
func NewFrame(typ, dev, cmd, seq uint8, payload []byte) Frame {
	f := Frame{Type: typ, Dev: dev, Cmd: cmd, Seq: seq}
	n := len(payload)
	if n > MAX_PAYLOAD {
		n = MAX_PAYLOAD
	}
	f.Len = uint8(n)
	copy(f.Payload[:], payload[:n])
	return f
}

// Encode 将 f 编码写入 dst，返回写入字节数（HEADER_LEN+Len+2）。
// 当 f.Len > MAX_PAYLOAD 或 len(dst) 不足时返回 0 且不修改 dst。
// 热路径零堆分配。
func Encode(f Frame, dst []byte) int {
	if f.Len > MAX_PAYLOAD {
		return 0
	}
	n := int(f.Len)
	total := HEADER_LEN + n + 2
	if len(dst) < total {
		return 0
	}
	dst[0] = SYNC0
	dst[1] = SYNC1
	dst[2] = VERSION
	dst[3] = f.Type
	dst[4] = f.Dev
	dst[5] = f.Cmd
	dst[6] = f.Seq
	dst[7] = f.Len
	copy(dst[HEADER_LEN:HEADER_LEN+n], f.Payload[:n])
	dst[HEADER_LEN+n] = CRC8(dst[2 : HEADER_LEN+n])
	dst[HEADER_LEN+n+1] = TAIL
	return total
}

// CRC8 计算 CRC-8（多项式 0x07、初值 0、不反射、无最终异或）。
// 使用按位计算避免查表占用固件 Flash；标准校验值 CRC8("123456789") == 0xF4。
func CRC8(data []byte) byte {
	var crc byte
	for _, b := range data {
		crc = crc8Update(crc, b)
	}
	return crc
}

func crc8Update(crc, b byte) byte {
	crc ^= b
	for i := 0; i < 8; i++ {
		if crc&0x80 != 0 {
			crc = crc<<1 ^ CRC_POLY
		} else {
			crc <<= 1
		}
	}
	return crc
}

// Decoder 状态机枚举。
const (
	stSync0 uint8 = iota
	stSync1
	stVer
	stType
	stDev
	stCmd
	stSeq
	stLen
	stPayload
	stCRC
	stTail
)

// Decoder 是带零分配滑动窗口重同步的逐字节帧解码器。
// 任意校验失败（VER/TYPE/LEN/CRC/TAIL）时，从候选缓冲下标 1 起重扫下一组 AA 55
// 并回放已收字节，防止坏帧/截断帧吞掉紧随其后的合法帧（例如紧急 Stop）。
// 零值即可使用；每个实例仅供单消费者使用。
type Decoder struct {
	state uint8
	f     Frame
	n     uint8
	crc   byte
	raw   [MAX_FRAME]byte
	rawN  uint8
}

// NewDecoder 返回可立即使用的解码器（等价于零值）。
func NewDecoder() Decoder {
	return Decoder{}
}

// Feed 喂入单个字节；收齐并校验通过一整帧时返回 (frame, true)。
// 对任意字节流不 panic、不分配内存。
func (d *Decoder) Feed(b byte) (Frame, bool) {
	if f, ok, failed := d.step(b); ok {
		return f, true
	} else if !failed {
		return Frame{}, false
	}
	return d.resyncFromRaw()
}

func (d *Decoder) pushRaw(b byte) {
	if int(d.rawN) < len(d.raw) {
		d.raw[d.rawN] = b
		d.rawN++
	}
}

func (d *Decoder) step(b byte) (Frame, bool, bool) {
	switch d.state {
	case stSync0:
		if b == SYNC0 {
			d.raw[0] = b
			d.rawN = 1
			d.state = stSync1
		}
	case stSync1:
		switch b {
		case SYNC1:
			d.raw[1] = b
			d.rawN = 2
			d.crc = 0
			d.state = stVer
		case SYNC0:
			// 处理 AA AA 55 重叠同步前缀。
			d.raw[0] = b
			d.rawN = 1
		default:
			d.rawN = 0
			d.state = stSync0
		}
	case stVer:
		d.pushRaw(b)
		if b != VERSION {
			return Frame{}, false, true
		}
		d.crc = crc8Update(d.crc, b)
		d.state = stType
	case stType:
		d.pushRaw(b)
		if b != TYPE_REQ && b != TYPE_RSP && b != TYPE_EVT {
			return Frame{}, false, true
		}
		d.f.Type = b
		d.crc = crc8Update(d.crc, b)
		d.state = stDev
	case stDev:
		d.pushRaw(b)
		d.f.Dev = b
		d.crc = crc8Update(d.crc, b)
		d.state = stCmd
	case stCmd:
		d.pushRaw(b)
		d.f.Cmd = b
		d.crc = crc8Update(d.crc, b)
		d.state = stSeq
	case stSeq:
		d.pushRaw(b)
		d.f.Seq = b
		d.crc = crc8Update(d.crc, b)
		d.state = stLen
	case stLen:
		d.pushRaw(b)
		if b > MAX_PAYLOAD {
			return Frame{}, false, true
		}
		d.f.Len = b
		d.n = 0
		d.crc = crc8Update(d.crc, b)
		if b == 0 {
			d.state = stCRC
		} else {
			d.state = stPayload
		}
	case stPayload:
		d.pushRaw(b)
		d.f.Payload[d.n] = b
		d.n++
		d.crc = crc8Update(d.crc, b)
		if d.n == d.f.Len {
			d.state = stCRC
		}
	case stCRC:
		d.pushRaw(b)
		if b != d.crc {
			return Frame{}, false, true
		}
		d.state = stTail
	case stTail:
		d.pushRaw(b)
		if b != TAIL {
			return Frame{}, false, true
		}
		f := d.f
		d.state = stSync0
		d.rawN = 0
		return f, true, false
	}
	return Frame{}, false, false
}

// resyncFromRaw 丢弃 raw[0] 并在剩余候选字节中重新查找下一个 SYNC0..SYNC1 同步头。
func (d *Decoder) resyncFromRaw() (Frame, bool) {
	var scratch [MAX_FRAME]byte
	n := int(d.rawN)
	copy(scratch[:n], d.raw[:n])
	start := 1
	for start < n {
		for start < n && scratch[start] != SYNC0 {
			start++
		}
		if start >= n {
			break
		}
		d.state = stSync0
		d.rawN = 0
		failed := false
		for i := start; i < n; i++ {
			f, ok, bad := d.step(scratch[i])
			if ok {
				return f, true
			}
			if bad {
				failed = true
				break
			}
		}
		if !failed {
			return Frame{}, false
		}
		start++
	}
	d.state = stSync0
	d.rawN = 0
	return Frame{}, false
}
