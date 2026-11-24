// Package mpu6050dmp 实现 MPU6050 的 DMP（Digital Motion Processor）接口，
// 适用于 STM32F103 等无 FPU 的 MCU：全程整数运算、无 float、尽量减少 int64。
//
// 参考：jrowberg/i2cdevlib 的 MPU6050_6Axis_MotionApps20。
// DMP 固件来源：InvenSense MotionApps v2 演示代码（见 firmware.go 注释）。
package mpu6050dmp

// ========== MPU6050 寄存器地址（与 InvenSense RM-MPU-6000A 一致）==========

// 电源与时钟
const (
	REG_PWR_MGMT1        = 0x6B // 电源管理 1：复位、睡眠、时钟源
	REG_PWR_MGMT2        = 0x6C // 电源管理 2：各轴待机
	REG_CLK_PLLZ_GYRO    = 0x03 // PWR_MGMT_1 中 CLKSEL[2:0]=3 表示 PLL Z Gyro
	REG_SLEEP_BIT        = 6    // PWR_MGMT_1 的 SLEEP 位
	REG_DEVICE_RESET_BIT = 7    // PWR_MGMT_1 的 DEVICE_RESET 位
	REG_CLK_SEL_BIT      = 2
	REG_CLK_SEL_LEN      = 3
)

// DMP 与内部存储
const (
	REG_BANK_SEL       = 0x6D // 存储区选择（DMP 固件按 bank 写入）
	REG_MEM_START_ADDR = 0x6E // 存储起始地址
	REG_MEM_RW         = 0x6F // 存储读/写数据
	REG_DMP_CFG1       = 0x70
	REG_DMP_CFG2       = 0x71
)

// FIFO
const (
	REG_FIFO_COUNT_H = 0x72 // FIFO 计数高字节
	REG_FIFO_COUNT_L = 0x73 // FIFO 计数低字节
	REG_FIFORW       = 0x74 // FIFO 读/写（连续读从此地址开始）
)

// 用户控制（FIFO/DMP 使能、复位）
const (
	REG_USER_CTRL          = 0x6A
	USER_CTRL_DMP_EN       = 1 << 7 // 使能 DMP
	USER_CTRL_FIFO_EN      = 1 << 6 // 使能 FIFO
	USER_CTRL_DMP_RST      = 1 << 3 // 复位 DMP
	USER_CTRL_FIFO_RST     = 1 << 2 // 复位 FIFO
	USER_CTRL_I2_C_MST_RST = 1 << 1 // 复位 I2C 主机
)

// I2C 从机与主机（DMP 初始化时需配置从机 0 为 0x68 自检）
const (
	REG_I2_C_MST_CTRL  = 0x24
	REG_I2_C_SLV0_ADDR = 0x25
	REG_I2_C_SLV0_REG  = 0x26
	REG_I2_C_SLV0_CTRL = 0x27
	REG_I2_C_MST_DELAY = 0x67
	I2C_MST_EN_BIT     = 5
)

// 中断
const (
	REG_INT_ENABLE = 0x38
	REG_INT_STATUS = 0x3A
	INT_FIFO_OVR   = 1 << 4 // FIFO 溢出
	INT_DMP        = 1 << 1 // DMP 就绪
)

// 设备标识
const (
	REG_WHO_AM_I = 0x75
)

// ========== DMP 常量 ==========

// DMP 固件大小（字节），与 jrowberg 的 MPU6050_DMP_CODE_SIZE 一致
const DMP_CODE_SIZE = 1929

// 每个 FIFO 包长度：四元数(W,X,Y,Z) + 陀螺(X,Y,Z) + 加速度(X,Y,Z) = 42 字节
const DMP_PACKET_SIZE = 42

// 四元数 int16 为 Q30 定点：真实值 = int16 / QUAT_SCALE
const QUAT_SCALE = 16384

// DMP 存储区：每 bank 256 字节，固件按 16 字节块写入
const DMP_BANK_SIZE = 256
const DMP_CHUNK_SIZE = 16
