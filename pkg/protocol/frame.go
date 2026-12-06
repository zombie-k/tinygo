// Package protocol 实现小车固件与上位机共用的帧编解码。
//
// 帧格式（多字节字段均为大端序，PAYLOAD 内部的多字节字段由各命令自行约定）：
//
//	偏移  字段     长度  说明
//	0     SYNC0    1     固定 0xAA
//	1     SYNC1    1     固定 0x55
//	2     VER      1     协议版本，当前 0x01
//	3     TYPE     1     0x01 请求 / 0x02 响应 / 0x03 事件
//	4     DEV      1     设备类型（见 commands.go）
//	5     CMD      1     命令号（见 commands.go）
//	6     SEQ      1     序号，响应与遥测原样回显
//	7     LEN      1     PAYLOAD 长度，0..32
//	8..   PAYLOAD  LEN   载荷
//	N+1   CRC8     1     多项式 0x07、初值 0，覆盖 VER..PAYLOAD
//	N+2   TAIL     1     固定 0xED
//
// 数据流：Encode → UART 字节流 → Decoder.Feed 逐字节状态机 → Mailbox
// （单生产者单消费者队列，见 mailbox.go）。本包只处理字节，不含时间或
// 物理单位。
//
// 并发/内存顺序：编解码器无共享状态，每个 goroutine 各持一个 Decoder 即可；
// Mailbox 用 atomic 发布/获取，细节集中写在 mailbox.go。
//
// 安全边界：LEN 上限 MAX_PAYLOAD=32（整帧上限 MAX_FRAME=42）；VER/LEN/CRC/TAIL
// 任一校验失败都会丢弃当前帧并重新搜索 AA 55 同步头，噪声或截断流不会把
// 解码器卡死。本包不 import machine/time/unsafe，热路径零堆分配，因此同一
// 份代码可在 TinyGo 固件与主机侧 Go 程序中使用。
package protocol

const (
	SYNC0   = 0xAA // 同步头第 1 字节
	SYNC1   = 0x55 // 同步头第 2 字节
	VERSION = 0x01 // 当前协议版本，编码时写入 VER 字段，解码时校验

	TYPE_REQ = 0x01 // 上位机 → 小车的请求
	TYPE_RSP = 0x02 // 小车 → 上位机的响应
	TYPE_EVT = 0x03 // 小车主动上报的事件（遥测/障碍等）

	TAIL = 0xED // 帧尾固定字节

	MAX_PAYLOAD = 32 // PAYLOAD 最大字节数；LEN 超过即判为坏帧
	MAX_FRAME   = 42 // 8 字节头 + MAX_PAYLOAD + CRC + TAIL
)

const (
	HEADER_LEN = 8    // SYNC0..LEN 共 8 字节，PAYLOAD 紧随其后
	CRC_POLY   = 0x07 // CRC-8 多项式 x^8+x^2+x+1
)

// Frame 是一帧解析后的协议数据。Len 是 Payload 中的有效字节数（0..32）；
// Payload 用固定长度数组避免堆分配，Len 之后的内容无意义。
// Type/Dev/Cmd/Seq 的语义见包注释中的帧布局表。
type Frame struct {
	Type    uint8
	Dev     uint8
	Cmd     uint8
	Seq     uint8
	Len     uint8
	Payload [MAX_PAYLOAD]byte
}

// NewFrame 构造 Frame 并把 payload 深拷贝进固定数组。payload 超过
// MAX_PAYLOAD 的部分被截断，Len 记录截断后的长度；payload 为 nil 时得到
// 空载荷帧。拷贝完成后调用方可安全复用 payload 的底层数组。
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

// Encode 将 f 编码写入 dst，返回写入的字节数 HEADER_LEN+Len+2。dst 容量不足
// 或 f.Len>MAX_PAYLOAD 时返回 0 且不写 dst。CRC 覆盖 dst[2:8+Len]，即从
// VER 到 PAYLOAD（含 LEN，不含 SYNC 与 CRC/TAIL）。Encode 不分配内存，
// 可直接用于 UART 发送热路径。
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

// CRC8 计算 CRC-8：多项式 0x07、初值 0、不反射、无最终异或，用位运算实现
// （不建查表，节省固件 ROM）。对同一字节流，逐字节调用 crc8Update 与一次性
// 调用 CRC8 的结果等价。标准校验值：CRC8("123456789") == 0xF4。
func CRC8(data []byte) byte {
	var crc byte
	for _, b := range data {
		crc = crc8Update(crc, b)
	}
	return crc
}

// crc8Update 是 CRC-8 的单字节更新：先异或输入字节，再左移 8 次；每次若
// 移出的最高位为 1 就异或多项式 0x07，否则只左移。这是 MSB-first 的
// bitwise 算法，结果与常见查表法一致。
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

// Decoder 状态机的状态。字节流按 SYNC0 → SYNC1 → VER → TYPE → DEV → CMD →
// SEQ → LEN → PAYLOAD（LEN 个字节）→ CRC → TAIL 的顺序推进。
const (
	ST_SYNC0 uint8 = iota
	ST_SYNC1
	ST_VER
	ST_TYPE
	ST_DEV
	ST_CMD
	ST_SEQ
	ST_LEN
	ST_PAYLOAD
	ST_CRC
	ST_TAIL
)

// Decoder 是带零分配回退重同步缓冲的逐字节帧解码器。
// 任意校验失败（VER/TYPE/LEN/CRC/TAIL）时，从候选缓冲下标 1 起重新扫描下一组
// AA 55 并回放已缓冲字节，避免截断或噪声帧吞掉紧随其后的合法帧（例如紧急 Stop）。
// 零值即可使用；每个解码器只允许单个 goroutine 使用。
type Decoder struct {
	state uint8
	f     Frame
	n     uint8 // payload bytes received so far
	crc   byte  // running CRC over VER..received payload
	raw   [MAX_FRAME]byte
	rawN  uint8
}

// NewDecoder 返回一个可立即喂字节的解码器（等价于零值）。
func NewDecoder() Decoder {
	return Decoder{}
}

// Feed 消费一个字节。收齐并校验通过一整帧时返回 (frame, true)，否则返回
// (Frame{}, false)。对任意字节值都不会 panic、不会分配内存。调用方应在
// UART 接收循环中对每个字节调用一次。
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
	case ST_SYNC0:
		if b == SYNC0 {
			d.raw[0] = b
			d.rawN = 1
			d.state = ST_SYNC1
		}
	case ST_SYNC1:
		switch b {
		case SYNC1:
			d.raw[1] = b
			d.rawN = 2
			d.crc = 0
			d.state = ST_VER
		case SYNC0:
			// 保持武装：处理 AA AA 55 这类重叠同步序列。
			d.raw[0] = b
			d.rawN = 1
		default:
			d.rawN = 0
			d.state = ST_SYNC0
		}
	case ST_VER:
		d.pushRaw(b)
		if b != VERSION {
			return Frame{}, false, true
		}
		d.crc = crc8Update(d.crc, b)
		d.state = ST_TYPE
	case ST_TYPE:
		d.pushRaw(b)
		if b != TYPE_REQ && b != TYPE_RSP && b != TYPE_EVT {
			return Frame{}, false, true
		}
		d.f.Type = b
		d.crc = crc8Update(d.crc, b)
		d.state = ST_DEV
	case ST_DEV:
		d.pushRaw(b)
		d.f.Dev = b
		d.crc = crc8Update(d.crc, b)
		d.state = ST_CMD
	case ST_CMD:
		d.pushRaw(b)
		d.f.Cmd = b
		d.crc = crc8Update(d.crc, b)
		d.state = ST_SEQ
	case ST_SEQ:
		d.pushRaw(b)
		d.f.Seq = b
		d.crc = crc8Update(d.crc, b)
		d.state = ST_LEN
	case ST_LEN:
		d.pushRaw(b)
		// LEN 超过 32 直接判坏帧，不能把它当长度去吞后续噪声。
		if b > MAX_PAYLOAD {
			return Frame{}, false, true
		}
		d.f.Len = b
		d.n = 0
		d.crc = crc8Update(d.crc, b)
		if b == 0 {
			d.state = ST_CRC
		} else {
			d.state = ST_PAYLOAD
		}
	case ST_PAYLOAD:
		d.pushRaw(b)
		d.f.Payload[d.n] = b
		d.n++
		d.crc = crc8Update(d.crc, b)
		if d.n == d.f.Len {
			d.state = ST_CRC
		}
	case ST_CRC:
		d.pushRaw(b)
		if b != d.crc {
			return Frame{}, false, true
		}
		d.state = ST_TAIL
	case ST_TAIL:
		d.pushRaw(b)
		if b != TAIL {
			return Frame{}, false, true
		}
		f := d.f
		d.state = ST_SYNC0
		d.rawN = 0
		return f, true, false
	}
	return Frame{}, false, false
}

// resyncFromRaw 在当前候选帧失败后，丢弃 raw[0] 并重放剩余候选字节，
// 确保嵌在坏帧/截断帧内部的合法帧（如紧随其后的紧急 Stop）不会被吞掉。
func (d *Decoder) resyncFromRaw() (Frame, bool) {
	var scratch [MAX_FRAME]byte
	n := int(d.rawN)
	copy(scratch[:n], d.raw[:n])
	start := 1
	for start < n {
		// 跳到下一个 SYNC0
		for start < n && scratch[start] != SYNC0 {
			start++
		}
		if start >= n {
			break
		}
		d.state = ST_SYNC0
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
			// 已停在某个合法前缀状态，等待后续新字节
			return Frame{}, false
		}
		start++
	}
	d.state = ST_SYNC0
	d.rawN = 0
	return Frame{}, false
}
