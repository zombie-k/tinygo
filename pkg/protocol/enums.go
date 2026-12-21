// 本文件定义所有跨串口/网络传输的线上枚举与遥测位掩码（单一真相源，与 schema.json 强校验）。
// firmware/control 通过 Go 类型别名（type Mode = protocol.Mode）零成本复用，
// 避免在 firmware、pkg/transport、pkg/relay 与 Python 上位机之间重复抄写或退化为裸 uint8。
package protocol

// Mode 是 STM32 顶层运行模式（线上与固件共用同一强类型）：
//   - MODE_RC         (0)：本地实体遥控器（PS2）直接驾驶，前向 IR 只限制前进速度；
//   - MODE_AUTO_LINE  (1)：STM32 板载自主循迹（五路传感器误差 + PID 转向）；
//   - MODE_AUTO_AVOID (2)：STM32 板载自主避障（定速巡航 + 非阻塞扫描避障 FSM，需 AllowAuto）；
//   - MODE_OFFBOARD   (3)：外部主机接管（交权给 PC 或树莓派，只接受外部 DriveSet/WheelSet，需 AllowLink）。
type Mode uint8

const (
	// MODE_RC 本地遥控：实体 PS2 手柄直接驾驶，前向 IR 只限制前进速度。
	MODE_RC Mode = 0
	// MODE_AUTO_LINE 板载自主循迹：五路传感器误差 + PID 转向。
	MODE_AUTO_LINE Mode = 1
	// MODE_AUTO_AVOID 板载自主避障：定速巡航 + 非阻塞扫描避障 FSM（需 AllowAuto）。
	MODE_AUTO_AVOID Mode = 2
	// MODE_OFFBOARD 外部接管：交权给外部主机（PC / 树莓派），只接受外部 DriveSet/WheelSet（需 AllowLink）。
	MODE_OFFBOARD Mode = 3
)

// IsAuto 返回是否为 STM32 板载自主模式（循迹或避障）。
func (m Mode) IsAuto() bool {
	return m == MODE_AUTO_LINE || m == MODE_AUTO_AVOID
}

// FailsafeReason 记录停车/失联/堵转锁存原因（线上与固件共用同一强类型）。
type FailsafeReason uint8

const (
	// FAILSAFE_NONE 无故障。
	FAILSAFE_NONE FailsafeReason = 0
	// FAILSAFE_DISARMED 操作员经 Stop 原语锁存（PS2 SELECT 或上位机 Stop）。
	FAILSAFE_DISARMED FailsafeReason = 1
	// FAILSAFE_PS2_LOST PS2 连续读取失败（曾成功连接过才锁存）。
	FAILSAFE_PS2_LOST FailsafeReason = 2
	// FAILSAFE_LINK_LOST Offboard 模式下上位机超时。
	FAILSAFE_LINK_LOST FailsafeReason = 3
	// FAILSAFE_MODE_CHANGE SetMode 收到越界模式号并回退 RC 时锁存。
	FAILSAFE_MODE_CHANGE FailsafeReason = 4
	// FAILSAFE_PROTOCOL 上位机协议错误。
	FAILSAFE_PROTOCOL FailsafeReason = 5
	// FAILSAFE_STALL 编码器闭环检测到堵转锁存。
	FAILSAFE_STALL FailsafeReason = 6
)

// Telemetry.Flags（8 位）主遥测标志位定义。
const (
	FLAG_ARMED       uint8 = 1 << 0 // 已武装
	FLAG_PS2_OK      uint8 = 1 << 1 // PS2 手柄在线
	FLAG_AVOIDING    uint8 = 1 << 2 // 自动避障状态机激活
	FLAG_OBSTACLE    uint8 = 1 << 3 // 超声或红外检测到障碍
	FLAG_IMU_OK      uint8 = 1 << 4 // IMU 健康（Telemetry 与 GetStatus 同位均表示实时 IMUOK）
	FLAG_LINE_ACTIVE uint8 = 1 << 5 // 循迹传感器见线
	FLAG_LINK        uint8 = 1 << 6 // 处于 Offboard 外部接管模式
	FLAG_FAILSAFE    uint8 = 1 << 7 // 安全锁存激活
)

// Telemetry.Flags2（8 位）扩展遥测标志位定义。
const (
	FLAG2_CLOSED_LOOP     uint8 = 1 << 0 // 编码器速度闭环开启
	FLAG2_STALL           uint8 = 1 << 1 // 速度环堵转锁存
	FLAG2_HAS_GIMBAL_YAW  uint8 = 1 << 2 // 车型具备水平云台轴（如 follow）
	FLAG2_STEER_ACKERMANN uint8 = 1 << 3 // 底盘转向策略：1=阿克曼(AK)，0=差速(AR)
)

// Caps 是编译期外设与模式能力位掩码（firmware/control 通过类型别名零成本复用，
// 经 GetStatus 7 字节响应尾部大端 u16 上报给上位机）。
type Caps uint16

const (
	CAP_STEER_SERVO Caps = 1 << 0 // 前轮转向舵机（PCA9685 ch0）
	CAP_GIMBAL      Caps = 1 << 1 // 二维相机云台（PCA9685 Pitch+Yaw）
	CAP_IMU         Caps = 1 << 2 // MPU6050 偏航传感器（I2C1 0x68）
	CAP_ENCODERS    Caps = 1 << 3 // 左右硬件正交编码器（TIM2/TIM3 + 速度闭环）
	CAP_LINE        Caps = 1 << 4 // 5 路红外循迹阵列
	CAP_IR          Caps = 1 << 5 // 左右前向红外避障开关
	CAP_SONAR_SERVO Caps = 1 << 6 // 超声扫描舵机（PCA9685 ch1）
	CAP_AUTO_AVOID  Caps = 1 << 7 // 自主避障 FSM
	CAP_OFFBOARD    Caps = 1 << 8 // 上位机 UART Offboard 接管
)
