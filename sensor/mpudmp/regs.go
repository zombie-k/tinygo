package mpudmp

// 寄存器与位域（InvenSense RM-MPU-6000A + MotionApps20 用法）
const (
	regSMPLRTDiv   = 0x19
	regConfig      = 0x1A
	regGyroConfig  = 0x1B
	regAccelConfig = 0x1C
	regMotThr      = 0x1F
	regMotDur      = 0x20
	regZrmotThr    = 0x21
	regZrmotDur    = 0x22
	regIntEnable   = 0x38
	regIntStatus   = 0x3A
	regUserCtrl    = 0x6A
	regPWRMgmt1    = 0x6B
	regBankSel     = 0x6D
	regMemStart    = 0x6E
	regMemRW       = 0x6F
	regDMPCfg1     = 0x70
	regDMPCfg2     = 0x71
	regFIFOCountH  = 0x72
	regFIFOCountL  = 0x73
	regFIFORW      = 0x74
	regWhoAmI      = 0x75
	regXGOffsTC    = 0x00 // OTP bank valid 在 bit0
	regI2CSlv0Addr = 0x25
)

const (
	bitDeviceReset = 7
	bitSleep       = 6
	bitClkSel      = 0 // CLKSEL[2:0]
	clkPLLZGyro    = 0x03

	bitFIFOOflowInt = 4
	bitDMPInt       = 1

	userDMPEn   = 1 << 7
	userFIFOEn  = 1 << 6
	userI2CMst  = 1 << 5
	userDMPRst  = 1 << 3
	userFIFORst = 1 << 2
	userI2CRst  = 1 << 1

	gyroFS2000 = 0x18 // GYRO_CONFIG ±2000°/s
	dlpfBW42   = 0x03
	extSyncTemp = 0x08 // CONFIG EXT_SYNC_SET = TEMP_OUT_L[0] → bits[5:3]=001

	dmpCodeSize   = 1929
	dmpPacketSize = 42
	dmpBankSize   = 256
	dmpChunkSize  = 16
	quatScale     = 16384

	// FIFO 输出分频写入固件 bank2@0x16；0x01 ≈ 100Hz 包率（采样 200Hz）
	fifoRateDivisor = 0x01
)
