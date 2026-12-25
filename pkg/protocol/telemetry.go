// 本文件定义 Protocol v2 的 24 字节紧凑遥测载荷（TYPE_EVT / DEV_SYSTEM / CMD_EVT_TELEMETRY）。
// 布局设计要点：
//   - 将 IR(2b) + Line(5b) 打包进单字节 SensorBits；
//   - 独立 SteerDeg 与 GimbalPitchDeg，确保阿克曼前轮转角与二维云台俯仰角并行可观测；
//   - 内置固件单调时间戳 UptimeMs16（供 Auto-Tune 消除无线链路抖动）与 OdomDelta（平均里程脉冲增量）；
//   - 在 Flags2 嵌入 ManeuverState 与 Mailbox 溢出告警位。
//
// 多字节字段统一大端序，有符号量使用补码表示；编解码均为纯函数、零堆分配。
package protocol

// Telemetry 是 STM32 周期上报的 24 字节全局遥测快照（Protocol v2 唯一真相源）。
//
// 字节布局（大端序，总计 24 字节 = TELEMETRY_LEN）：
//
//	偏移    类型   字段             单位 / 语义
//	0       u8     Mode             0=RC, 1=AUTO_LINE, 2=AUTO_AVOID, 3=OFFBOARD
//	1       u8     Flags            b0:ARMED b1:PS2_OK b2:AVOIDING b3:OBSTACLE b4:IMU_OK b5:LINE_ACTIVE b6:CLOSED_LOOP b7:FAILSAFE
//	2       u8     Flags2           b0:STEER_ACKERMANN b1:MAILBOX_OVF b2..3:MANEUVER_STATE(0..3)
//	3       u8     FailsafeReason   0=NONE, 1=DISARMED, 2=PS2_LOST, 3=LINK_LOST, 4=MODE_CHANGE, 5=STALL
//	4       i8     Throttle         -100..+100 %（实际下发油门，含避障/机动）
//	5       i8     Turn             -100..+100 %（实际下发转向）
//	6..7    u16    DistanceMM       超声滤波距离 mm（0 = DISTANCE_INVALID）
//	8       u8     SensorBits       b0:IR_L, b1:IR_R, b2..6:LINE_1..5
//	9       u8     Level            当前速度档 0..90 %
//	10..11  i16    YawCentiDeg      IMU 偏航角 0.01°（CCW 为正）
//	12..13  i16    SpeedL           左轮速度 counts/s
//	14..15  i16    SpeedR           右轮速度 counts/s
//	16      u8     SteerDeg         前轮转向舵机角 0..180°（0xFF = ANGLE_INVALID）
//	17      u8     SonarDeg         声呐扫描舵机角 0..180°（0xFF = ANGLE_INVALID）
//	18      u8     GimbalYawDeg     云台水平角 0..180°（0xFF = ANGLE_INVALID）
//	19      u8     GimbalPitchDeg   云台俯仰角 0..180°（0xFF = ANGLE_INVALID）
//	20..21  u16    UptimeMs16       固件本地单调毫秒时钟低 16 位（0..65535 ms 回绕）
//	22..23  i16    OdomDelta        自上次遥测以来左右轮平均编码器脉冲增量
type Telemetry struct {
	Mode           Mode           `json:"mode"`
	Flags          uint8          `json:"flags"`
	Flags2         uint8          `json:"flags2"`
	FailsafeReason FailsafeReason `json:"failsafe_reason"`
	Throttle       int8           `json:"throttle"`
	Turn           int8           `json:"turn"`
	DistanceMM     uint16         `json:"distance_mm"`
	SensorBits     uint8          `json:"sensor_bits"`
	Level          uint8          `json:"level"`
	YawCentiDeg    int16          `json:"yaw_cdeg"`
	SpeedL         int16          `json:"speed_l"`
	SpeedR         int16          `json:"speed_r"`
	SteerDeg       uint8          `json:"steer_deg"`
	SonarDeg       uint8          `json:"sonar_deg"`
	GimbalYawDeg   uint8          `json:"gimbal_yaw_deg"`
	GimbalPitchDeg uint8          `json:"gimbal_pitch_deg"`
	UptimeMs16     uint16         `json:"uptime_ms16"`
	OdomDelta      int16          `json:"odom_delta"`
}

// PackSensorBits 将左右红外掩码（低 2 位）与 5 路循迹掩码（低 5 位）打包为单字节 SensorBits。
func PackSensorBits(irMask, lineMask uint8) uint8 {
	return (irMask & (SENSOR_IR_LEFT | SENSOR_IR_RIGHT)) | ((lineMask & 0x1F) << SENSOR_LINE_SHIFT)
}

// PackFlags2 打包 Flags2 扩展标志字节（阿克曼标志、邮箱溢出告警、机动状态）。
func PackFlags2(ackermann, mailboxOvf bool, ms ManeuverState) uint8 {
	var f uint8
	if ackermann {
		f |= FLAG2_STEER_ACKERMANN
	}
	if mailboxOvf {
		f |= FLAG2_MAILBOX_OVF
	}
	f |= (uint8(ms) << FLAG2_MANEUVER_SHIFT) & FLAG2_MANEUVER_MASK
	return f
}

// IRMask 提取左右前向红外障碍掩码（bit0=左红外，bit1=右红外）。
func (t Telemetry) IRMask() uint8 {
	return t.SensorBits & (SENSOR_IR_LEFT | SENSOR_IR_RIGHT)
}

// LineMask 提取 5 路红外循迹阵列掩码（低 5 位 bit0..4）。
func (t Telemetry) LineMask() uint8 {
	return (t.SensorBits & SENSOR_LINE_MASK) >> SENSOR_LINE_SHIFT
}

// ManeuverState 提取当前闭环机动原语状态（IDLE / RUNNING / DONE / ABORTED）。
func (t Telemetry) ManeuverState() ManeuverState {
	return ManeuverState((t.Flags2 & FLAG2_MANEUVER_MASK) >> FLAG2_MANEUVER_SHIFT)
}

// OffboardHealthy 在遥测处于可驾驶的 Offboard 状态（MODE_OFFBOARD + ARMED 且无 FAILSAFE）时返回真。
func (t Telemetry) OffboardHealthy() bool {
	return t.Mode == MODE_OFFBOARD &&
		t.Flags&FLAG_ARMED != 0 &&
		t.Flags&FLAG_FAILSAFE == 0
}

// EncodeTelemetry 将 t 序列化为序号 seq 的 24 字节 Protocol v2 遥测事件帧（零堆分配）。
func EncodeTelemetry(t Telemetry, seq uint8) Frame {
	var p [TELEMETRY_LEN]byte
	p[0] = byte(t.Mode)
	p[1] = t.Flags
	p[2] = t.Flags2
	p[3] = byte(t.FailsafeReason)
	p[4] = byte(t.Throttle)
	p[5] = byte(t.Turn)
	putBEU16(p[6:], t.DistanceMM)
	p[8] = t.SensorBits
	p[9] = t.Level
	putBE16(p[10:], t.YawCentiDeg)
	putBE16(p[12:], t.SpeedL)
	putBE16(p[14:], t.SpeedR)
	p[16] = t.SteerDeg
	p[17] = t.SonarDeg
	p[18] = t.GimbalYawDeg
	p[19] = t.GimbalPitchDeg
	putBEU16(p[20:], t.UptimeMs16)
	putBE16(p[22:], t.OdomDelta)
	return NewFrame(TYPE_EVT, DEV_SYSTEM, CMD_EVT_TELEMETRY, seq, p[:])
}

// DecodeTelemetry 严格解析 24 字节 Protocol v2 遥测事件帧（不接受非 24B 载荷）。
func DecodeTelemetry(f Frame) (Telemetry, bool) {
	if f.Type != TYPE_EVT || f.Dev != DEV_SYSTEM || f.Cmd != CMD_EVT_TELEMETRY || f.Len != TELEMETRY_LEN {
		return Telemetry{}, false
	}
	p := f.Payload[:TELEMETRY_LEN]
	return Telemetry{
		Mode:           Mode(p[0]),
		Flags:          p[1],
		Flags2:         p[2],
		FailsafeReason: FailsafeReason(p[3]),
		Throttle:       int8(p[4]),
		Turn:           int8(p[5]),
		DistanceMM:     getBEU16(p[6:]),
		SensorBits:     p[8],
		Level:          p[9],
		YawCentiDeg:    getBE16(p[10:]),
		SpeedL:         getBE16(p[12:]),
		SpeedR:         getBE16(p[14:]),
		SteerDeg:       p[16],
		SonarDeg:       p[17],
		GimbalYawDeg:   p[18],
		GimbalPitchDeg: p[19],
		UptimeMs16:     getBEU16(p[20:]),
		OdomDelta:      getBE16(p[22:]),
	}, true
}
