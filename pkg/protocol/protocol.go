// Package protocol 实现 STM32 双车 v1 串口协议：帧编解码、CRC、流式解析与遥测。
//
// 为避免 gofmt 重排包级 doc 注释里的 ASCII 表，完整协议总表放在 package
// 声明之后（普通块注释）。先看总表，再看字段/命令/解析器实现。
package protocol

/*
================================================================================
STM32 双车 v1 串口协议总表
================================================================================

一、帧格式（所有多字节字段均为大端序；总长 = 10 + LEN，LEN ≤ 32）
--------------------------------------------------------------------------------
偏移      长度   字段       取值 / 说明
0         1      SYNC0      0xAA，同步头第 1 字节
1         1      SYNC1      0x55，同步头第 2 字节
2         1      VER        0x01，协议版本；参与 CRC
3         1      TYPE       0x01 = REQ（上位机 → 设备）
                           0x02 = RSP（设备 → 上位机）
                           0x03 = EVT（设备主动上报）
4         1      DEV        0x00 System / 0x01 Chassis / 0x02 Steering /
                           0x03 Sonar / 0x04 Tracker / 0x05 IMU
5         1      CMD        设备内命令号（见第三节）
6         1      SEQ        请求/应答配对序号，0..255 回绕
7         1      LEN        载荷长度 0..32
8         LEN    PAYLOAD    命令参数或遥测数据
8+LEN     1      CRC8       CRC-8/ATM，覆盖 VER..PAYLOAD
9+LEN     1      TAIL       0xED，帧尾
--------------------------------------------------------------------------------
最小帧 10 字节（LEN=0），最大帧 42 字节（LEN=32）。
CRC 覆盖：[VER, TYPE, DEV, CMD, SEQ, LEN, PAYLOAD...]
CRC 不覆盖：SYNC0、SYNC1、CRC、TAIL。
CRC 参数：poly=0x07，init=0x00，refin=false，refout=false，xorout=0x00。
载荷不加转义；接收端完全依赖 LEN 定界，再由 CRC/TAIL 确认。

二、CRC-8/ATM 计算（逐位模 2 除法）
--------------------------------------------------------------------------------
crc = 0x00
for b in data:                 // data = VER..PAYLOAD
    crc ^= b
    for 8 次:
        if crc & 0x80: crc = (crc << 1) ^ 0x07
        else:          crc = (crc << 1)
        crc &= 0xFF
--------------------------------------------------------------------------------
等价于：把数据当作大端位流，对生成多项式 x^8+x^2+x+1 做模 2 除法取余。
校验通过示例：CRC8("123456789") = 0xF4。

三、命令总表（TYPE=REQ；RSP 载荷首字节为结果码）
--------------------------------------------------------------------------------
DEV=0x00 System
  CMD  名称              请求载荷                 应答载荷
  0x00 Stop              -                        结果码
  0x01 Ping              -                        结果码
  0x02 GetStatus         -                        结果码 + 16B Telemetry
  0x10 SetMode           u8 mode                  结果码
  0x11 SetTelemetry      u16 period_ms            结果码
  0x12 SetReady          u8 ready(0/1)            结果码
  0xFF Reset             -                        结果码

DEV=0x01 Chassis
  CMD  名称              请求载荷                 说明
  0x00 Stop              -                        停车
  0x01 SetDrive          i8 throttle, i8 turn     差速/阿克曼混控
  0x02 SetWheel          i8 left, i8 right        左右轮目标百分比
  0x03 SetPID            3×i16 Kp,Ki,Kd           循迹 PID（原始系数）
  0x04 SetLevel          u8 level                 0..100，固件再按 MaxLevel 限幅
  0x05 SetSpeedPID       3×i16 Kp,Ki,Kd           编码器速度环 PID
  0x06 SetClosedLoop     u8 0/1                   开/关编码器闭环
  0x07 SetMaxPulses      u16 left, u16 right      50ms 满速脉冲数（实车标定）

DEV=0x02 Steering
  CMD  名称              请求载荷                 说明
  0x01 SetAngle          u8 channel, u8 angle     0..180
  0x02 SetPulse          u8 channel, u16 pulse_us 500..2500 µs（固件 ×1000 转 ns）
  0x03 Center            u8 channel               回中（通常 90°）

DEV=0x03 Sonar
  CMD  名称              请求载荷                 应答载荷
  0x01 Read              -                        u16 距离 mm；0xFFFF=无效
  0x02 SetServoAngle     u8 angle                 结果码

DEV=0x04 Tracker
  CMD  名称              请求载荷                 应答载荷
  0x01 Read              -                        i16 error, u16 mask

DEV=0x05 IMU（仅 akeman）
  CMD  名称              请求载荷                 应答载荷
  0x01 ReadYaw           -                        i32 偏航 0.01°
  0x02 ResetYaw          -                        结果码

TYPE=EVT 事件（当前只实现 Telemetry）
  DEV   CMD   名称           载荷
  0x00  0x20  Telemetry      16 字节，见第四节
  0x00  0x21  Obstacle       预留
  0x00  0x22  ModeChanged    预留
  0x00  0x23  Error          预留

四、遥测载荷（16 字节，GetStatus 与 EVT Telemetry 共用）
--------------------------------------------------------------------------------
偏移   类型   字段              说明
0      u8     mode             0 Manual / 1 Tracker / 2 Auto / 3 Link
1      u8     flags            bit0 ready, bit1 ps2, bit2 avoiding,
                              bit3 obstacle, bit4 imu, bit5 line,
                              bit6 link, bit7 error
2      i8     throttle         -100..100
3      i8     turn             -100..100
4..5   u16    distance_mm      0xFFFF = 无效
6..7   u16    ir_mask          bit0 左红外，bit1 右红外
8..9   u16    tracker_mask     bit0..bit4 对应 5 路循迹
10..11 i16    yaw_centideg     0.01°；无 IMU 或 arcade 为 0
12..13 i16    speed_l          左轮实际脉冲/50ms（速度环缓存）
14..15 i16    speed_r          右轮实际脉冲/50ms（速度环缓存）
--------------------------------------------------------------------------------

五、真实金帧示例
--------------------------------------------------------------------------------
Ping 请求（seq=1，无载荷）：
  AA 55 01 01 00 01 01 00 35 ED
Ping 成功应答（seq=1，结果码 0）：
  AA 55 01 02 00 01 01 01 00 E5 ED
进入 Link（SetMode(3)，seq=2）：
  AA 55 01 01 00 10 02 01 03 5B ED
SetDrive(throttle=50, turn=20)，seq=3：
  AA 55 01 01 01 01 03 02 32 14 D4 ED
遥测事件（seq=5，16 字节载荷）：
  AA 55 01 03 00 20 05 10 02 07 DD 2A 04 D2 00 03 00 11
  DC D8 00 0C FF F8 8A ED
--------------------------------------------------------------------------------

六、解析器状态机（Parser）
--------------------------------------------------------------------------------
状态        收到字节        动作 / 下一状态
Sync0       0xAA            -> Sync1
Sync1       0x55            -> Version；若为 0xAA 保持 Sync1；其他 -> Sync0
Version     != 0x01         reset（回 Sync0，若当前字节 0xAA 则进 Sync1）
Type/Dev/Cmd/Seq  任意      记录字段
Len         > 32            reset
Payload     任意            收到 LEN 个字节后 -> CRC
CRC         任意            -> Tail
Tail        0xED 且 CRC 对  输出 Packet；否则 reset
--------------------------------------------------------------------------------
任何失败都重新寻找同步头；reset 会保留当前字节作为新的潜在 0xAA，
因此 AA AA 55、坏帧后紧跟好帧等序列都能正确重同步，不会死锁。

七、Link 模式时序（上位机主动控制）
--------------------------------------------------------------------------------
上位机                                    固件
SetMode(3)  --------------------------->  mode=Link，ready=true
SetReady(1) --------------------------->  ready=true（可省略）
SetDrive/SetWheel（每 150ms） --------->  刷新 lastLink；>500ms 无续期自动停车
<------------------------------ EVT Telemetry（默认 100ms）
PS2 L1/L2/Square/SELECT  -------------->  切出 Link；后续 SetDrive 返回 NotReady
--------------------------------------------------------------------------------
SetDrive/SetWheel 只在该模式下生效；ready=false 时命令被接受并刷新
lastLink，但不产生运动。上位机收到 ResultNotReady 应及时停止保活。

八、实现约定
--------------------------------------------------------------------------------
- 本包不导入 machine，不依赖硬件；Encode/Feed/ParseTelemetry 不分配堆内存。
- Packet.Payload 使用定长 [32]byte；Parser 内嵌 Packet，适合 MCU 长期运行。
- 帧/命令/遥测细节必须与 host/desktop/protocol.py、host/ioctrl、docs/protocol.md 同步。
================================================================================
*/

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
