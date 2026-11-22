// Package protocol 实现上位机与 STM32 小车之间的二进制串口通信协议，
// 负责数据包的构造、编码、逐字节解析以及遥测载荷的编解码。
//
// # 帧格式
//
// 一帧报文由同步头、头字段、变长载荷、校验和帧尾组成，总长为
// FrameOverhead(10) + LEN 字节，最大 MaxFrameLen(42) 字节：
//
//	偏移  0     1     2     3     4     5     6     7     8..8+LEN-1  8+LEN  9+LEN
//	字段  AA    55    VER   TYPE  DEV   CMD   SEQ   LEN   PAYLOAD     CRC8   ED
//	      └同步头┘    └────────────── 参与 CRC 计算 ──────────────┘  校验   帧尾
//
// 同步头固定为 0xAA 0x55；VER 为协议版本（当前 0x01）；TYPE 区分请求/
// 应答/事件；DEV 指明逻辑设备；CMD 为设备内的命令号；SEQ 用于请求与
// 应答配对及丢包统计；LEN 为载荷长度（0..MaxPayload）；帧尾固定 0xED。
//
// # CRC-8/ATM 校验
//
// CRC 采用 CRC-8/ATM：多项式 x^8+x^2+x+1（0x07），初值 0，不反射，
// 无输出异或。逐字节计算：先把数据字节异或进 CRC，再循环 8 次——最高位
// 为 1 时左移并异或 0x07，否则仅左移。这就是对“当前值左移一位再补齐
// 8 位”的模 2 多项式除法求余，每次处理 1 bit。
//
// CRC 覆盖从 VER 到 PAYLOAD 的全部字节，不含同步头与帧尾：同步头只用于
// 帧定位，不携带信息；把 VER/TYPE/DEV/CMD/SEQ/LEN 也纳入校验，可保证
// 长度、路由等控制字段被篡改或串扰时同样能检出。校验和位于载荷之后、
// 帧尾之前，接收端先确认帧尾 0xED 再比对 CRC。
//
// # 逐字节解析与重同步
//
// Parser 是一个 11 状态的状态机（psSync0..psTail），每收到一个字节推进
// 一步，凑齐一帧后返回。任何非法输入（VER 不匹配、LEN 超限、帧尾错误、
// CRC 不匹配）都会调用 reset 回到搜索同步头的状态；reset 会检查当前字节
// 本身是否为 0xAA，若是则直接进入 psSync1，这样像 AA AA 55 这样的重叠
// 同步序列不会被漏掉，坏帧之后也能立即重新锁定下一帧。
//
// # 零堆分配
//
// Packet.Payload 使用定长数组 [MaxPayload]byte 而非切片，Parser 内嵌一个
// Packet 作为接收缓冲，Encode 写入调用方提供的 dst。整个收发路径不产生
// 堆分配，适合在 MCU 上长期运行的串口中断/协程。
package protocol

import "encoding/binary"

// 帧结构与长度常量。
const (
	Sync0   = 0xAA // 帧同步头第 1 字节
	Sync1   = 0x55 // 帧同步头第 2 字节
	Version = 0x01 // 协议版本号，参与 CRC
	Tail    = 0xED // 帧尾，用于快速判定帧结束

	// MaxPayload 是单帧最大载荷字节数。虽然 LEN 字段可表示 0..255，
	// 但 32 字节足以承载所有命令参数，同时让 Packet 保持很小，便于
	// 在 MCU 的栈/静态区中放多个接收缓冲。
	MaxPayload = 32
	// FrameOverhead 是固定开销：2(同步) + 1(VER) + 1(TYPE) + 1(DEV) +
	// 1(CMD) + 1(SEQ) + 1(LEN) + 1(CRC) + 1(ED) = 10 字节。
	FrameOverhead = 10
	// MaxFrameLen 是理论最大帧长：10 + 32 = 42 字节。
	MaxFrameLen = FrameOverhead + MaxPayload

	// InvalidDistance 是“距离无效”的哨兵值（例如超声波无回波）。
	InvalidDistance = 0xFFFF
)

// 报文类型：请求由上位机发往设备，应答由设备返回，事件由设备主动上报。
const (
	TypeReq uint8 = 0x01 // 请求（上位机 -> 设备）
	TypeRsp uint8 = 0x02 // 应答（设备 -> 上位机）
	TypeEvt uint8 = 0x03 // 事件（设备主动上报，如遥测）
)

// 设备号：标识命令/事件所属的逻辑设备，命令字在各设备内独立编码。
const (
	DevSystem   uint8 = 0x00 // 系统（模式、遥测、复位）
	DevChassis  uint8 = 0x01 // 底盘（差速驱动、编码器闭环）
	DevSteering uint8 = 0x02 // 舵机转向
	DevSonar    uint8 = 0x03 // 超声波测距
	DevTracker  uint8 = 0x04 // 循迹传感器
	DevIMU      uint8 = 0x05 // 姿态传感器
)

// 系统命令字。0x00..0x0F 为动作命令，0x10..0x7F 为参数配置，0xFF 为复位。
const (
	CmdSystemStop         uint8 = 0x00 // 停止所有执行器
	CmdSystemPing         uint8 = 0x01 // 心跳/探活，应答 ResultOK
	CmdSystemStatus       uint8 = 0x02 // 查询系统状态
	CmdSystemSetMode      uint8 = 0x10 // 设置运行模式（手动/自动/避障等）
	CmdSystemSetTelemetry uint8 = 0x11 // 设置遥测上报周期/开关
	CmdSystemSetReady     uint8 = 0x12 // 设置“就绪”标志
	CmdSystemReset        uint8 = 0xFF // 软复位
)

// 底盘命令字。
const (
	CmdChassisStop     uint8 = 0x00 // 停止电机
	CmdChassisSetDrive uint8 = 0x01 // 设置差速驱动（线速度 + 转向）
	CmdChassisSetWheel uint8 = 0x02 // 分别设置左/右轮目标速度
	CmdChassisSetPID   uint8 = 0x03 // 设置位置式 PID 参数
	CmdChassisSetLevel uint8 = 0x04 // 设置速度档位
	// 编码器闭环速度环参数。
	CmdChassisSetSpeedPID   uint8 = 0x05 // 设置速度环 PID 参数
	CmdChassisSetClosedLoop uint8 = 0x06 // 开/关编码器闭环
	CmdChassisSetMaxPulses  uint8 = 0x07 // 设置单周期最大脉冲数（占空比上限）
)

// 舵机转向命令字。
const (
	CmdSteeringSetAngle uint8 = 0x01 // 按角度设置转向
	CmdSteeringSetPulse uint8 = 0x02 // 按 PWM 脉宽设置转向
	CmdSteeringCenter   uint8 = 0x03 // 回中
)

// 超声波命令字。
const (
	CmdSonarRead          uint8 = 0x01 // 触发一次测距并返回距离
	CmdSonarSetServoAngle uint8 = 0x02 // 设置云台舵机角度
)

// 循迹命令字。
const (
	CmdTrackerRead uint8 = 0x01 // 读取循迹传感器位图
)

// IMU 命令字。
const (
	CmdIMUReadYaw  uint8 = 0x01 // 读取航向角
	CmdIMUResetYaw uint8 = 0x02 // 航向角清零
)

// 事件命令字（TYPE=TypeEvt 时 CMD 的含义）。
const (
	EvtTelemetry   uint8 = 0x20 // 周期性遥测
	EvtObstacle    uint8 = 0x21 // 检测到障碍
	EvtModeChanged uint8 = 0x22 // 运行模式变化
	EvtError       uint8 = 0x23 // 系统错误
)

// 应答结果码。0 表示成功，非 0 按错误类别区分，便于上位机决定是否重试。
const (
	ResultOK       uint8 = 0 // 成功
	ResultBadFrame uint8 = 1 // 帧格式/校验错误
	ResultBadCmd   uint8 = 2 // 未知命令
	ResultBadArg   uint8 = 3 // 参数非法
	ResultBusy     uint8 = 4 // 设备忙，可稍后重试
	ResultNotReady uint8 = 5 // 设备未就绪
)

// Telemetry.Flags 的位定义，每位表示一个布尔状态。
const (
	FlagReady      uint8 = 1 << 0 // 系统已就绪
	FlagPS2        uint8 = 1 << 1 // PS2 遥控已连接/生效
	FlagAvoiding   uint8 = 1 << 2 // 正在自动避障
	FlagObstacle   uint8 = 1 << 3 // 当前检测到障碍
	FlagIMU        uint8 = 1 << 4 // IMU 数据有效
	FlagLineActive uint8 = 1 << 5 // 循迹传感器有效
	FlagLink       uint8 = 1 << 6 // 通信链路正常
	FlagError      uint8 = 1 << 7 // 系统处于错误状态
)

// Packet 是一帧协议数据（不含同步头、CRC 和帧尾，这些由 Encode 生成）。
// Payload 为定长数组以避免堆分配：只有前 Len 个字节有效。
type Packet struct {
	Type    uint8            // 报文类型，TypeReq/TypeRsp/TypeEvt
	Dev     uint8            // 设备号，DevSystem 等
	Cmd     uint8            // 命令字或事件字
	Seq     uint8            // 序号，用于请求/应答配对
	Len     uint8            // 有效载荷字节数，0..MaxPayload
	Payload [MaxPayload]byte // 载荷缓冲，定长数组，零堆分配
}

// NewPacket 构造数据包。payload 超过 MaxPayload 时只拷贝前 32 字节，
// Len 也随之截断，保证 Packet 始终可被 Encode 编码。
func NewPacket(typ, dev, cmd, seq uint8, payload []byte) Packet {
	p := Packet{Type: typ, Dev: dev, Cmd: cmd, Seq: seq}
	n := len(payload)
	if n > MaxPayload {
		n = MaxPayload
	}
	p.Len = uint8(n)
	copy(p.Payload[:], payload[:n])
	return p
}

// crc8Update 把单字节 b 并入 CRC（CRC-8/ATM 的逐位实现）。
// 先把 b 异或进当前 CRC，再逐位处理 8 个 bit：最高位为 1 说明除法余数
// 需要归约，左移后异或生成多项式 0x07（x^8+x^2+x+1 的低 8 位）；最高位
// 为 0 时仅左移。byte 左移会自然丢弃溢出位，等效于模 2 除法。
func crc8Update(crc, b byte) byte {
	crc ^= b
	for i := 0; i < 8; i++ {
		if crc&0x80 != 0 {
			crc = (crc << 1) ^ 0x07
		} else {
			crc <<= 1
		}
	}
	return crc
}

// CRC8 计算 CRC-8/ATM（多项式 0x07，初值 0）。
// 标准校验向量：CRC8([]byte("123456789")) == 0xF4。
func CRC8(data []byte) byte {
	var crc byte
	for _, b := range data {
		crc = crc8Update(crc, b)
	}
	return crc
}

// packetCRC 计算一帧的 CRC，覆盖 VER、TYPE、DEV、CMD、SEQ、LEN 和载荷。
// 起始输入是 Version 而非 0：VER 固定为 0x01 且不保存在 Packet 中，
// 这里把它作为第一个字节参与计算，使校验范围与线上帧的 VER..PAYLOAD
// 完全一致（同步头与帧尾不参与）。
func packetCRC(p Packet) byte {
	crc := crc8Update(0, Version)
	crc = crc8Update(crc, p.Type)
	crc = crc8Update(crc, p.Dev)
	crc = crc8Update(crc, p.Cmd)
	crc = crc8Update(crc, p.Seq)
	crc = crc8Update(crc, p.Len)
	for i := 0; i < int(p.Len); i++ {
		crc = crc8Update(crc, p.Payload[i])
	}
	return crc
}

// Encode 把数据包序列化为完整帧写入 dst，返回写入字节数 n。
// 帧布局：AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD CRC8 ED，
// n = FrameOverhead + Len。dst 容量不足或 Len 越界时返回 0（不写任何数据）。
func (p *Packet) Encode(dst []byte) int {
	if p.Len > MaxPayload {
		return 0
	}
	n := FrameOverhead + int(p.Len)
	if len(dst) < n {
		return 0
	}
	dst[0] = Sync0
	dst[1] = Sync1
	dst[2] = Version
	dst[3] = p.Type
	dst[4] = p.Dev
	dst[5] = p.Cmd
	dst[6] = p.Seq
	dst[7] = p.Len
	copy(dst[8:], p.Payload[:p.Len])
	dst[8+int(p.Len)] = packetCRC(*p)
	dst[9+int(p.Len)] = Tail
	return n
}

// 解析器状态机的状态，与帧字段顺序一一对应。
const (
	psSync0   = iota // 等待同步头第 1 字节 0xAA
	psSync1          // 等待同步头第 2 字节 0x55
	psVersion        // 校验 VER
	psType           // 读取 TYPE
	psDev            // 读取 DEV
	psCmd            // 读取 CMD
	psSeq            // 读取 SEQ
	psLen            // 读取 LEN 并校验上限
	psPayload        // 逐字节收取载荷
	psCRC            // 暂存 CRC8
	psTail           // 校验帧尾并比对 CRC
)

// Parser 是逐字节协议解析器：Feed 每输入一个字节推进状态机一步，
// 凑齐且校验通过一帧时返回 Packet。Parser 内含接收缓冲，不可并发调用，
// 但可在同一个 goroutine 或中断上下文中长期复用。
type Parser struct {
	state uint8  // 当前状态，psSync0..psTail
	pkt   Packet // 正在组装的帧
	idx   int    // 已收取的载荷字节数
	crc   byte   // 接收到的 CRC8
}

// NewParser 创建处于帧起始搜索状态（psSync0）的解析器。
func NewParser() *Parser {
	return &Parser{state: psSync0}
}

// reset 让解析器回到搜索同步头的状态。
// 特殊处理 b == Sync0：当前字节可能就是下一帧同步头的第一字节
// （例如 AA AA 55 ... 或坏帧后紧跟好帧），此时直接进入 psSync1，
// 把它当作同步头保留，从而实现无丢失的快速重同步。
func (p *Parser) reset(b byte) {
	p.state = psSync0
	if b == Sync0 {
		p.state = psSync1
	}
}

// Feed 输入一个字节并推进解析状态机；当该字节恰好补全一帧且帧尾、
// CRC 均校验通过时，返回完整的数据包和 true，否则返回零值和 false。
// 调用方通常每次串口读到 1 字节就调用一次。
func (p *Parser) Feed(b byte) (Packet, bool) {
	switch p.state {
	case psSync0:
		if b == Sync0 {
			p.state = psSync1
		}
	case psSync1:
		if b == Sync1 {
			// 同步头凑齐，清空上一帧残留后开始接收头字段。
			p.pkt = Packet{}
			p.state = psVersion
		} else if b != Sync0 {
			// 不是 AA AA 55 的重叠形式，回到最初状态。
			p.state = psSync0
		}
	case psVersion:
		if b != Version {
			p.reset(b) // 版本不符：可能是噪声或别的协议，重新找同步头
			return Packet{}, false
		}
		p.state = psType
	case psType:
		p.pkt.Type = b
		p.state = psDev
	case psDev:
		p.pkt.Dev = b
		p.state = psCmd
	case psCmd:
		p.pkt.Cmd = b
		p.state = psSeq
	case psSeq:
		p.pkt.Seq = b
		p.state = psLen
	case psLen:
		if b > MaxPayload {
			// 长度字段超限：拒绝该帧，防止写越界并立即重同步。
			p.reset(b)
			return Packet{}, false
		}
		p.pkt.Len = b
		p.idx = 0
		if b == 0 {
			p.state = psCRC // 空载荷帧直接进入校验
		} else {
			p.state = psPayload
		}
	case psPayload:
		p.pkt.Payload[p.idx] = b
		p.idx++
		if p.idx >= int(p.pkt.Len) {
			p.state = psCRC
		}
	case psCRC:
		p.crc = b
		p.state = psTail
	case psTail:
		// 帧尾和 CRC 同时正确才交付；否则丢弃并尝试从当前字节重同步。
		if b == Tail && p.crc == packetCRC(p.pkt) {
			pkt := p.pkt
			p.state = psSync0 // 连续帧：下一字节重新找同步头
			return pkt, true
		}
		p.reset(b)
	}
	return Packet{}, false
}

// Telemetry 是遥测载荷的 Go 结构，固定编码为 16 字节，多字节字段大端：
//
//	偏移  0     1      2         3      4..5        6..7     8..9          10..11       12..13   14..15
//	字段  Mode  Flags  Throttle  Turn   DistanceMM  IRMask   TrackerMask   YawCentiDeg  SpeedL   SpeedR
//
// Throttle/Turn 为有符号 int8（-128..127，约等于百分比油门/转向）；
// YawCentiDeg 为有符号 int16（单位 0.01 度，例如 -9000 表示 -90.00°）；
// SpeedL/SpeedR 为有符号 int16（每采样周期的编码器脉冲数，可正可负）。
// 有符号字段编码时按补码写入无符号容器，解析时再强转回 int8/int16 还原
// 符号；DistanceMM、IRMask、TrackerMask 为无符号量。
type Telemetry struct {
	Mode        uint8  // 当前运行模式
	Flags       uint8  // 状态位，见 Flag* 常量
	Throttle    int8   // 油门/线速度指令，有符号
	Turn        int8   // 转向指令，有符号
	DistanceMM  uint16 // 前方距离，毫米
	IRMask      uint16 // 红外/避障传感器位图
	TrackerMask uint16 // 循迹传感器位图
	YawCentiDeg int16  // 航向角，单位 0.01 度
	SpeedL      int16  // 左轮速度（脉冲/周期）
	SpeedR      int16  // 右轮速度（脉冲/周期）
}

// Payload 把遥测编码为 16 字节大端载荷。
// 注意：有符号字段先转成同宽无符号类型再写入，保持二进制补码表示。
func (t Telemetry) Payload() [16]byte {
	var p [16]byte
	p[0] = t.Mode
	p[1] = t.Flags
	p[2] = byte(t.Throttle)
	p[3] = byte(t.Turn)
	binary.BigEndian.PutUint16(p[4:6], t.DistanceMM)
	binary.BigEndian.PutUint16(p[6:8], t.IRMask)
	binary.BigEndian.PutUint16(p[8:10], t.TrackerMask)
	binary.BigEndian.PutUint16(p[10:12], uint16(t.YawCentiDeg))
	binary.BigEndian.PutUint16(p[12:14], uint16(t.SpeedL))
	binary.BigEndian.PutUint16(p[14:16], uint16(t.SpeedR))
	return p
}

// NewTelemetryPacket 构造 EVT/System/Telemetry 帧（设备主动上报的遥测）。
func NewTelemetryPacket(seq uint8, t Telemetry) Packet {
	p := t.Payload()
	return NewPacket(TypeEvt, DevSystem, EvtTelemetry, seq, p[:])
}

// ParseTelemetry 解析 16 字节遥测载荷。载荷不足 16 字节时返回 false，
// 避免读越界；调用方应先保证 Packet 已通过 CRC 校验。
func ParseTelemetry(p Packet) (Telemetry, bool) {
	if p.Len < 16 {
		return Telemetry{}, false
	}
	return Telemetry{
		Mode:        p.Payload[0],
		Flags:       p.Payload[1],
		Throttle:    int8(p.Payload[2]),
		Turn:        int8(p.Payload[3]),
		DistanceMM:  binary.BigEndian.Uint16(p.Payload[4:6]),
		IRMask:      binary.BigEndian.Uint16(p.Payload[6:8]),
		TrackerMask: binary.BigEndian.Uint16(p.Payload[8:10]),
		YawCentiDeg: int16(binary.BigEndian.Uint16(p.Payload[10:12])),
		SpeedL:      int16(binary.BigEndian.Uint16(p.Payload[12:14])),
		SpeedR:      int16(binary.BigEndian.Uint16(p.Payload[14:16])),
	}, true
}
