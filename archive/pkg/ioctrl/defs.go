package ioctrl

/* ***************************
字节偏移		字段名		长度			说明
0			Magic0 		1 Byte      0x55
1			Magic1		1 Byte		固定 0xAA，用于帧同步
        						    - 0xAA: Request  (Host -> Device) 请求
         							- 0xAB: Response (Device -> Host) 响应/数据
         							- 0xAC: Error    (Device -> Host) 错误/异常
2			DeviceType	1 Byte		设备类型 (舵机/电机/传感器)
3			Command		1 Byte		具体动作 (设置角度/读取距离)
4-19		Payload 	16 Bytes	参数值 (角度/脉宽/速度)，大端序
20			Checksum	1 Byte		(XOR of 0-10)
21          Tail        1 Byte      0xED

**************************** */

/* ********************************
Payload (16字节)：
0-63 位：用于超声波距离（或者任何模拟量），可存 4 个 uint16。
63-95 位：用于数字传感器掩码（Digital Mask）
32位 :扩展

********************************* */

const (
	// 包头(2) + 类型(1) + 指令(1) + 载荷(16) + 校验(1) + 包尾(1) = 22字节
	PacketLen   = 22
	PayloadSize = 16

	// --- 帧头定义 (Magic Bytes) ---
	Magic0     = 0x55
	Magic1     = 0xAA
	Magic1Resp = 0xAB // 响应帧 (STM32发给上位机，带数据)
	Magic1Err  = 0xAC // 错误帧 (STM32发给上位机，报错)
	EOF        = 0xED
)

// --- 设备类型定义 (Device Types) ---
const (
	DevSystem          uint8 = 0x00 // 系统级 (复位, Ping)
	DevServo           uint8 = 0x01 // 舵机
	DevMotor           uint8 = 0x02 // 直流电机/步进电机
	DevUltrasonic      uint8 = 0x03 // 超声波传感器
	DevLED             uint8 = 0x04 // LED/继电器
	DevSensorTelemetry uint8 = 0x05 // 遥测数据 // ---- 业务层常量
)

// --- 通用命令定义 (Common Commands) ---
const (
	CmdPing       uint8 = 0x00 // 测试连接
	CmdReadStatus uint8 = 0x01
	CmdReset      uint8 = 0xFF // 复位设备
)

// --- 舵机命令 (Servo Commands) ---

const (
	ServoCmdSetAngle uint8 = 0x01 // 设置角度 (Arg: 0-180)
	ServoCmdSetPulse uint8 = 0x02 // 设置脉宽 (Arg: ns)
	ServoCmdEnable   uint8 = 0x03 // 启用/锁力 (Arg: 1/0)
)

// --- 马达命令 (Motor Commands) ---
const (
	MotorCmdStop           uint8 = 0x00 // 急停 (Arg: 0)
	MotorCmdReset          uint8 = 0x01 // Reset
	MotorCmdSetPid         uint8 = 0x02 // 设置PID
	MotorCmdSetSpeed       uint8 = 0x03 // 设置速度 (Arg: -100 到 100)
	MotorCmdSetArcadeDrive uint8 = 0x04 // 设置速度，街机模式，油门+转向
)

// --- 超声波命令 (Sensor Commands) ---
const (
	SensorUltraCmdRead uint8 = 0x01 // 读取距离 (Arg: 0, 返回 mm)
)

// sensor argument
const (
	ArgSensorDirRst   = 0x00
	ArgSensorDirRead  = 0x01
	ArgSensorDirWrite = 0x02
)

// --- 3. 位映射定义 (接收端对照表) ---
const (
	// Bit 0-7: 红外避障/碰撞
	BitIrFrontLeft  = 0
	BitIrFrontRight = 1
	BitIrBackLeft   = 2
	BitIrBackRight  = 3
	BitCollision    = 4

	// Bit 8-15: 循迹
	BitLineBase  = 8
	BitTracking1 = BitLineBase + 0
	BitTracking2 = BitLineBase + 1
	BitTracking3 = BitLineBase + 2
	BitTracking4 = BitLineBase + 3
	BitTracking5 = BitLineBase + 4

	// Bit 16-31: 自定义
	BitUser1 = 16
)
