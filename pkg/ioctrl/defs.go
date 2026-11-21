package ioctrl

/*
线路帧（固定 22 字节，115200 UART 友好）：

  偏移  字段         说明
  0     Magic0       0x55
  1     Magic1       方向：
                       0xAA Request  Host → Device
                       0xAB Response Device → Host（含周期遥测）
                       0xAC Error    Device → Host
  2     DeviceType   见 Dev*
  3     Command      见各 Cmd*
  4-19  Payload      16 字节，大端
  20    Checksum     XOR(Type, Cmd, Payload…) = XOR(buf[2:20])
  21    Tail         0xED

遥测 Payload v1（DeviceType=DevSensorTelemetry, Cmd=TeleCmdPush）：

  [0:2]   DistMM     u16   毫米；Flags.FlagDistValid=0 时忽略
  [2:4]   YawCenti   i16   0.01°
  [4:6]   EncLeft    i16
  [6:8]   EncRight   i16
  [8:12]  DigitalMask u32  位定义见 Bit*
  [12:14] Flags      u16   bit0 DistValid, bit1 Ready, bit4..7 layout, bit8..9 mode
  [14:16] Seq        u16

舵机 SetAngle Payload：
  [0:2] channel u16
  [2:4] angle   u16（度）

电机 SetSpeed / Arcade：
  [0:2] left/throttle  i16 以 u16 位型传输
  [2:4] right/turn     i16
*/

const (
	PacketLen   = 22
	PayloadSize = 16

	Magic0     = 0x55
	Magic1     = 0xAA // Request
	Magic1Resp = 0xAB // Response / telemetry push
	Magic1Err  = 0xAC // Error
	EOF        = 0xED

	// 遥测布局版本（写入 Flags 低 4 位）
	TeleLayoutV1 uint16 = 1
)

// --- Device types ---
const (
	DevSystem          uint8 = 0x00
	DevServo           uint8 = 0x01
	DevMotor           uint8 = 0x02
	DevUltrasonic      uint8 = 0x03
	DevLED             uint8 = 0x04
	DevSensorTelemetry uint8 = 0x05
)

// --- Common ---
const (
	CmdPing       uint8 = 0x00
	CmdReadStatus uint8 = 0x01
	CmdReset      uint8 = 0xFF
)

// TeleCmdPush：设备主动推送遥测（不是对 Read 的应答语义）。
const TeleCmdPush uint8 = 0x10

// --- Servo ---
const (
	ServoCmdSetAngle uint8 = 0x01
	ServoCmdSetPulse uint8 = 0x02
	ServoCmdEnable   uint8 = 0x03
)

// --- Motor ---
const (
	MotorCmdStop           uint8 = 0x00
	MotorCmdReset          uint8 = 0x01
	MotorCmdSetPid         uint8 = 0x02
	MotorCmdSetSpeed       uint8 = 0x03
	MotorCmdSetArcadeDrive uint8 = 0x04
)

// --- Ultrasonic (请求式，可选；周期距离已在遥测里) ---
const (
	SensorUltraCmdRead uint8 = 0x01
	ArgSensorDirRst          = 0x00
	ArgSensorDirRead         = 0x01
	ArgSensorDirWrite        = 0x02
)

// --- Digital mask bits ---
const (
	BitIrFrontLeft  = 0
	BitIrFrontRight = 1
	BitIrBackLeft   = 2
	BitIrBackRight  = 3
	BitCollision    = 4

	BitLineBase  = 8
	BitTracking1 = BitLineBase + 0
	BitTracking2 = BitLineBase + 1
	BitTracking3 = BitLineBase + 2
	BitTracking4 = BitLineBase + 3
	BitTracking5 = BitLineBase + 4

	BitUser1 = 16
)

// Flags（与 device 包对齐，便于单处文档）
const (
	FlagDistValid uint16 = 1 << 0
	FlagReady     uint16 = 1 << 1
	FlagModeShift        = 8
	FlagModeMask  uint16 = 0x3 << FlagModeShift
	// layout 放在 bit4..7，避免覆盖 DistValid/Ready
	FlagLayoutShift = 4
	FlagLayoutMask  = 0xF << FlagLayoutShift
)
