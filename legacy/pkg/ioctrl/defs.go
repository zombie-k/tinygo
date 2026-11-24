package ioctrl

/* ***************************
字节偏移		字段名		长度			说明
0			MAGIC0 		1 Byte      0x55
1			MAGIC1		1 Byte		固定 0xAA，用于帧同步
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
	PACKET_LEN   = 22
	PAYLOAD_SIZE = 16

	// --- 帧头定义 (Magic Bytes) ---
	MAGIC0      = 0x55
	MAGIC1      = 0xAA
	MAGIC1_RESP = 0xAB // 响应帧 (STM32发给上位机，带数据)
	MAGIC1_ERR  = 0xAC // 错误帧 (STM32发给上位机，报错)
	EOF         = 0xED
)

// --- 设备类型定义 (Device Types) ---
const (
	DEV_SYSTEM           uint8 = 0x00 // 系统级 (复位, Ping)
	DEV_SERVO            uint8 = 0x01 // 舵机
	DEV_MOTOR            uint8 = 0x02 // 直流电机/步进电机
	DEV_ULTRASONIC       uint8 = 0x03 // 超声波传感器
	DEV_LED              uint8 = 0x04 // LED/继电器
	DEV_SENSOR_TELEMETRY uint8 = 0x05 // 遥测数据 // ---- 业务层常量
)

// --- 通用命令定义 (Common Commands) ---
const (
	CMD_PING        uint8 = 0x00 // 测试连接
	CMD_READ_STATUS uint8 = 0x01
	CMD_RESET       uint8 = 0xFF // 复位设备
)

// --- 舵机命令 (Servo Commands) ---

const (
	SERVO_CMD_SET_ANGLE uint8 = 0x01 // 设置角度 (Arg: 0-180)
	SERVO_CMD_SET_PULSE uint8 = 0x02 // 设置脉宽 (Arg: ns)
	SERVO_CMD_ENABLE    uint8 = 0x03 // 启用/锁力 (Arg: 1/0)
)

// --- 马达命令 (Motor Commands) ---
const (
	MOTOR_CMD_STOP             uint8 = 0x00 // 急停 (Arg: 0)
	MOTOR_CMD_RESET            uint8 = 0x01 // Reset
	MOTOR_CMD_SET_PID          uint8 = 0x02 // 设置PID
	MOTOR_CMD_SET_SPEED        uint8 = 0x03 // 设置速度 (Arg: -100 到 100)
	MOTOR_CMD_SET_ARCADE_DRIVE uint8 = 0x04 // 设置速度，街机模式，油门+转向
)

// --- 超声波命令 (Sensor Commands) ---
const (
	SENSOR_ULTRA_CMD_READ uint8 = 0x01 // 读取距离 (Arg: 0, 返回 mm)
)

// sensor argument
const (
	ARG_SENSOR_DIR_RST   = 0x00
	ARG_SENSOR_DIR_READ  = 0x01
	ARG_SENSOR_DIR_WRITE = 0x02
)

// --- 3. 位映射定义 (接收端对照表) ---
const (
	// Bit 0-7: 红外避障/碰撞
	BIT_IR_FRONT_LEFT  = 0
	BIT_IR_FRONT_RIGHT = 1
	BIT_IR_BACK_LEFT   = 2
	BIT_IR_BACK_RIGHT  = 3
	BIT_COLLISION      = 4

	// Bit 8-15: 循迹
	BIT_LINE_BASE = 8
	BIT_TRACKING1 = BIT_LINE_BASE + 0
	BIT_TRACKING2 = BIT_LINE_BASE + 1
	BIT_TRACKING3 = BIT_LINE_BASE + 2
	BIT_TRACKING4 = BIT_LINE_BASE + 3
	BIT_TRACKING5 = BIT_LINE_BASE + 4

	// Bit 16-31: 自定义
	BIT_USER1 = 16
)
