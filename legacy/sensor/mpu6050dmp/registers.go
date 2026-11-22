// Package mpu6050dmp 实现 MPU6050 的 DMP（Digital Motion Processor）接口，
// 适用于 STM32F103 等无 FPU 的 MCU：全程整数运算、无 float、尽量减少 int64。
//
// 参考：jrowberg/i2cdevlib 的 MPU6050_6Axis_MotionApps20。
// DMP 固件来源：InvenSense MotionApps v2 演示代码（见 firmware.go 注释）。
package mpu6050dmp

// ========== MPU6050 寄存器地址（与 InvenSense RM-MPU-6000A 一致）==========

// 电源与时钟
const (
	regPWRMgmt1  = 0x6B // 电源管理 1：复位、睡眠、时钟源
	regPWRMgmt2  = 0x6C // 电源管理 2：各轴待机
	regClkPLLZGyro = 0x03 // PWR_MGMT_1 中 CLKSEL[2:0]=3 表示 PLL Z Gyro
	regSleepBit    = 6   // PWR_MGMT_1 的 SLEEP 位
	regDeviceResetBit = 7 // PWR_MGMT_1 的 DEVICE_RESET 位
	regClkSelBit  = 2
	regClkSelLen  = 3
)

// DMP 与内部存储
const (
	regBankSel     = 0x6D // 存储区选择（DMP 固件按 bank 写入）
	regMemStartAddr = 0x6E // 存储起始地址
	regMemRW       = 0x6F // 存储读/写数据
	regDMPCfg1     = 0x70
	regDMPCfg2     = 0x71
)

// FIFO
const (
	regFIFOCountH = 0x72 // FIFO 计数高字节
	regFIFOCountL = 0x73 // FIFO 计数低字节
	regFIFORW     = 0x74 // FIFO 读/写（连续读从此地址开始）
)

// 用户控制（FIFO/DMP 使能、复位）
const (
	regUserCtrl     = 0x6A
	userCtrlDMPEn   = 1 << 7 // 使能 DMP
	userCtrlFIFOEn  = 1 << 6 // 使能 FIFO
	userCtrlDMPRst  = 1 << 3 // 复位 DMP
	userCtrlFIFORst = 1 << 2 // 复位 FIFO
	userCtrlI2CMstRst = 1 << 1 // 复位 I2C 主机
)

// I2C 从机与主机（DMP 初始化时需配置从机 0 为 0x68 自检）
const (
	regI2CMstCtrl   = 0x24
	regI2CSlv0Addr  = 0x25
	regI2CSlv0Reg   = 0x26
	regI2CSlv0Ctrl  = 0x27
	regI2CMstDelay  = 0x67
	i2cMstEnBit     = 5
)

// 中断
const (
	regIntEnable = 0x38
	regIntStatus = 0x3A
	intFIFOOvr   = 1 << 4 // FIFO 溢出
	intDMP       = 1 << 1 // DMP 就绪
)

// 设备标识
const (
	regWhoAmI = 0x75
)

// ========== DMP 常量 ==========

// DMP 固件大小（字节），与 jrowberg 的 MPU6050_DMP_CODE_SIZE 一致
const dmpCodeSize = 1929

// 每个 FIFO 包长度：四元数(W,X,Y,Z) + 陀螺(X,Y,Z) + 加速度(X,Y,Z) = 42 字节
const dmpPacketSize = 42

// 四元数 int16 为 Q30 定点：真实值 = int16 / quatScale
const quatScale = 16384

// DMP 存储区：每 bank 256 字节，固件按 16 字节块写入
const dmpBankSize = 256
const dmpChunkSize = 16
