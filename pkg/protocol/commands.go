// 本文件是 DEV/CMD/结果码的唯一编号表，固件与上位机共享。
// 编号一经发布不得复用；新增命令追加到各组末尾。
// 事件命令占用 0x20 起的独立区段，避免与请求命令冲突。
// PAYLOAD 约定：响应 PAYLOAD[0] 总是结果码（见文件末尾）；多字节参数
// 一律大端序；未注明的命令均无 PAYLOAD。
// 权限（是否接受某命令）由固件 comm 层按状态判定，本文件只定义编号。

package protocol

// 帧内 DEV 字段的设备类型。
const (
	DEV_SYSTEM   uint8 = 0x00 // 系统：停车/心跳/状态/模式/武装/遥测开关
	DEV_CHASSIS  uint8 = 0x01 // 底盘：驾驶、轮速、PID、速度档
	DEV_STEERING uint8 = 0x02 // 转向舵机：角度、脉宽、回中
	DEV_SONAR    uint8 = 0x03 // 超声波：测距、扫描舵机
	DEV_LINE     uint8 = 0x04 // 五路循迹
	DEV_IMU      uint8 = 0x05 // MPU6050：读/复位 yaw
)

// System 命令。除注明外均无 PAYLOAD。
const (
	CMD_SYSTEM_STOP          uint8 = 0x00 // 急停：永远接受，总是 disarm
	CMD_SYSTEM_PING          uint8 = 0x01 // 心跳：用于保持 Link 存活
	CMD_SYSTEM_STATUS        uint8 = 0x02 // 查状态，响应 5 字节 [结果,mode,armed,level,flags]
	CMD_SYSTEM_SET_MODE      uint8 = 0x10 // PAYLOAD[0]=mode 0..3
	CMD_SYSTEM_SET_READY     uint8 = 0x11 // PAYLOAD[0]=1 武装 / 0 解除武装
	CMD_SYSTEM_SET_TELEMETRY uint8 = 0x12 // PAYLOAD[0]=1 开 / 0 关遥测
	CMD_SYSTEM_RESET         uint8 = 0xFF // 软复位：当前固件未实现
)

// Chassis 命令。
const (
	CMD_CHASSIS_STOP      uint8 = 0x00 // 同 System.Stop：急停并 disarm
	CMD_CHASSIS_DRIVE     uint8 = 0x01 // PAYLOAD[0]=throttle int8，[1]=turn int8
	CMD_CHASSIS_WHEEL     uint8 = 0x02 // PAYLOAD[0]=left int8，[1]=right int8
	CMD_CHASSIS_SET_PID   uint8 = 0x03 // 6 字节：Kp,Ki,Kd 各 int16 大端，增益 ×1000（循迹 PID）
	CMD_CHASSIS_SET_LEVEL uint8 = 0x04 // PAYLOAD[0]=速度档 0..100，按车型 MaxLevel（两车 90）夹紧
	// 0x05..0x07 是编码器闭环速度环专用命令。参数布局与 SetPID 一致，
	// 但作用对象是 control.SpeedState，不是循迹 PID；权限同为 PERM_TUNE
	//（未武装或 Offboard），武装中调参会返回 BUSY。
	CMD_CHASSIS_SET_SPEED_PID   uint8 = 0x05 // 6 字节：Kp,Ki,Kd 各 int16 大端，增益 ×1000
	CMD_CHASSIS_SET_CLOSED_LOOP uint8 = 0x06 // PAYLOAD[0]=1 开 / 0 关闭环
	CMD_CHASSIS_SET_MAX_PULSES  uint8 = 0x07 // 4 字节：左/右轮满速 50ms 脉冲数各 u16 大端
	CMD_CHASSIS_SET_HEADING_PI  uint8 = 0x08 // 6 字节：Kp,Ki,DeadbandCentiDeg 各 int16 大端（Auto 直行 IMU 航向保持 PI）
)

// Steering 命令。
const (
	CMD_STEERING_ANGLE  uint8 = 0x01 // PAYLOAD[0]=角度 0..180 度
	CMD_STEERING_PULSE  uint8 = 0x02 // PAYLOAD 两字节大端 uint16，线上单位 µs
	CMD_STEERING_CENTER uint8 = 0x03 // 回中，无 PAYLOAD
	CMD_STEERING_GIMBAL uint8 = 0x04 // 二维云台双轴原子角：PAYLOAD[0]=pitch 0..180, PAYLOAD[1]=yaw 0..180
)

// Sonar 命令。
const (
	CMD_SONAR_READ      uint8 = 0x01 // 读一次距离
	CMD_SONAR_SET_SERVO uint8 = 0x02 // PAYLOAD[0]=扫描舵机角 0..180 度
)

// Line 命令。
const (
	CMD_LINE_READ uint8 = 0x01 // 读五路循迹原始电平
)

// IMU 命令。
const (
	CMD_IMU_READ_YAW  uint8 = 0x01 // 读当前 yaw
	CMD_IMU_RESET_YAW uint8 = 0x02 // 清零 yaw，无 PAYLOAD
)

// 小车主动上报的事件（TYPE_EVT），不要求响应。
const (
	CMD_EVT_TELEMETRY    uint8 = 0x20 // PAYLOAD 为 16 字节遥测（见 telemetry.go）
	CMD_EVT_OBSTACLE     uint8 = 0x21 // 避障事件
	CMD_EVT_MODE_CHANGED uint8 = 0x22 // 模式切换通知
	CMD_EVT_ERROR        uint8 = 0x23 // 错误通知
)

// 结果码是响应帧的 PAYLOAD[0]；应答固定回显请求的 DEV/CMD/SEQ。
const (
	RESULT_OK          uint8 = 0 // 成功
	RESULT_BAD_FRAME   uint8 = 1 // 帧格式/长度错误
	RESULT_UNKNOWN_CMD uint8 = 2 // 未知 DEV 或 CMD
	RESULT_BAD_PARAM   uint8 = 3 // 参数长度或取值越界
	RESULT_BUSY        uint8 = 4 // 当前状态不允许（如武装中调参）
	RESULT_NOT_ARMED   uint8 = 5 // 需要先武装
	RESULT_UNSUPPORTED uint8 = 6 // 该车/固件不支持（如 AllowLink=false 时进 Offboard）
)
