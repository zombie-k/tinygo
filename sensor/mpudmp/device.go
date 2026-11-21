package mpudmp

import (
	"errors"

	"tinygo.org/x/drivers"
)

// DefaultAddress AD0 接地时的 7 位地址。
const DefaultAddress uint16 = 0x68

var (
	ErrNotConnected = errors.New("mpudmp: WHO_AM_I != 0x68")
	ErrFirmware     = errors.New("mpudmp: firmware load failed")
	ErrNoPacket     = errors.New("mpudmp: no FIFO packet")
)

// Dev 官方 DMP 设备。
type Dev struct {
	bus  drivers.I2C
	addr uint16

	packet [dmpPacketSize]byte
	qw, qx, qy, qz int16

	yawCenti   int32 // 相对偏航 0.01°
	pitchCenti int32
	rollCenti  int32
	yaw0       int32 // ResetYaw 基准
	haveYaw0   bool
	yawSign    int32 // +1 / -1
}

// New 构造对象；bus 须已 Configure。addr==0 则用 0x68。
func New(bus drivers.I2C, addr uint16) *Dev {
	if addr == 0 {
		addr = DefaultAddress
	}
	return &Dev{bus: bus, addr: addr, yawSign: 1}
}

// SetYawSign 偏航符号；左转增大则用 +1，反了用 -1。
func (d *Dev) SetYawSign(sign int32) {
	if sign < 0 {
		d.yawSign = -1
	} else {
		d.yawSign = 1
	}
}

// Connected 读 WHO_AM_I。
func (d *Dev) Connected() bool {
	v, err := d.readReg(regWhoAmI)
	return err == nil && v == 0x68
}

// ResetYaw 把当前偏航记为零点（相对角）。
func (d *Dev) ResetYaw() {
	d.yaw0 = d.yawCenti
	d.haveYaw0 = true
}

// GetYawCentiDeg 相对偏航，单位 0.01°（9000=90°）。
func (d *Dev) GetYawCentiDeg() int32 {
	y := d.yawCenti
	if d.haveYaw0 {
		y -= d.yaw0
	}
	y *= d.yawSign
	// wrap -18000..18000
	for y > 18000 {
		y -= 36000
	}
	for y < -18000 {
		y += 36000
	}
	return y
}

// GetYawDegrees 相对偏航，单位度。
func (d *Dev) GetYawDegrees() int32 { return d.GetYawCentiDeg() / 100 }

// GetPitchRollCentiDeg 俯仰/横滚，单位 0.01°（DMP 四元数）。
func (d *Dev) GetPitchRollCentiDeg() (pitch, roll int32) {
	return d.pitchCenti, d.rollCenti
}

// Quaternion 最近一包 Q30 int16 四元数（真实值 = v/16384）。
func (d *Dev) Quaternion() (w, x, y, z int16) {
	return d.qw, d.qx, d.qy, d.qz
}

// Packet 最近 42 字节 FIFO 包。
func (d *Dev) Packet() []byte { return d.packet[:] }

// GetGyroInt16 包内陀螺原始 int16（DMP 缩放，非 °/s）。
func (d *Dev) GetGyroInt16() (x, y, z int16) {
	p := d.packet[:]
	x = int16(p[16])<<8 | int16(p[17])
	y = int16(p[20])<<8 | int16(p[21])
	z = int16(p[24])<<8 | int16(p[25])
	return
}

// GetAccelInt16 包内加速度 int16。
func (d *Dev) GetAccelInt16() (x, y, z int16) {
	p := d.packet[:]
	x = int16(p[28])<<8 | int16(p[29])
	y = int16(p[32])<<8 | int16(p[33])
	z = int16(p[36])<<8 | int16(p[37])
	return
}
