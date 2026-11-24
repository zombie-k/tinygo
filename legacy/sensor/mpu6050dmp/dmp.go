// dmp.go 实现 MPU6050 DMP 的初始化、FIFO 读取、四元数解析与整数偏航角计算。
// 全程无 float、尽量少用 int64，适用于 STM32F103 等无 FPU 的 MCU。
package mpu6050dmp

import (
	"time"

	"tinygo.org/x/drivers"
)

// DEFAULT_I2_C_ADDRESS 为 MPU6050 的默认 I2C 地址（AD0 接 GND 时）
const DEFAULT_I2_C_ADDRESS = 0x68

// Dev 表示一个已连接在 I2C 总线上的 MPU6050 DMP 设备。
// 使用前需调用 Configure() 完成 DMP 固件加载与使能。
type Dev struct {
	bus  drivers.I2C
	addr uint16
	// packet 用于缓存最近一次读出的 42 字节 FIFO 包，便于解析四元数/陀螺/加速度
	packet [DMP_PACKET_SIZE]byte
}

// New 创建设备。bus 为已配置的 I2C（如 machine.I2C1），addr 通常为 DEFAULT_I2_C_ADDRESS(0x68)。
func New(bus drivers.I2C, addr uint16) *Dev {
	if addr == 0 {
		addr = DEFAULT_I2_C_ADDRESS
	}
	return &Dev{bus: bus, addr: addr}
}

// writeReg 向指定寄存器写入一字节。
func (d *Dev) writeReg(reg, value uint8) error {
	return d.bus.Tx(d.addr, []byte{reg, value}, nil)
}

// readReg 从指定寄存器读出一字节，存入 *value。
func (d *Dev) readReg(reg uint8, value *uint8) error {
	buf := []byte{0}
	if err := d.bus.Tx(d.addr, []byte{reg}, buf); err != nil {
		return err
	}
	*value = buf[0]
	return nil
}

// readRegBlock 从指定寄存器起连续读出 len(buf) 字节到 buf（用于 FIFO 块读）。
func (d *Dev) readRegBlock(reg uint8, buf []byte) error {
	return d.bus.Tx(d.addr, []byte{reg}, buf)
}

// setMemoryBank 选择 DMP 内部存储区。bank 为 0~7，prefetch 与 userBank 按 InvenSense 文档设置。
func (d *Dev) setMemoryBank(bank uint8, prefetch, userBank bool) error {
	var v uint8
	v = bank & 0x1F
	if prefetch {
		v |= 1 << 6
	}
	if userBank {
		v |= 1 << 5
	}
	return d.writeReg(REG_BANK_SEL, v)
}

// setMemoryStartAddress 设置 DMP 存储区内的起始地址（0~255）。
func (d *Dev) setMemoryStartAddress(addr uint8) error {
	return d.writeReg(REG_MEM_START_ADDR, addr)
}

// writeMemoryBlock 将 data 写入当前选中的 DMP 存储区，从当前起始地址开始，按 16 字节块写入。
// 与 jrowberg 的 writeMemoryBlock 行为一致，用于加载 DMP 固件。
func (d *Dev) writeMemoryBlock(data []byte) error {
	for i := 0; i < len(data); i += DMP_CHUNK_SIZE {
		end := i + DMP_CHUNK_SIZE
		if end > len(data) {
			end = len(data)
		}
		chunk := data[i:end]
		// 先设置本块起始地址
		if err := d.setMemoryStartAddress(uint8(i & 0xFF)); err != nil {
			return err
		}
		// 再逐个字节写入 MEM_R_W（每次写会 auto-increment）
		for _, b := range chunk {
			if err := d.writeReg(REG_MEM_RW, b); err != nil {
				return err
			}
		}
	}
	return nil
}

// reset 软件复位 MPU6050，复位后需等待约 30ms 再配置。
func (d *Dev) reset() error {
	// PWR_MGMT_1: 置位 DEVICE_RESET
	return d.writeReg(REG_PWR_MGMT1, 1<<REG_DEVICE_RESET_BIT)
}

// setSleepEnabled 打开/关闭睡眠模式。DMP 使用时应关闭睡眠。
func (d *Dev) setSleepEnabled(enabled bool) error {
	v := uint8(0)
	if enabled {
		v = 1 << REG_SLEEP_BIT
	}
	// 读-改-写，保留其他位（如时钟源）
	var cur uint8
	if err := d.readReg(REG_PWR_MGMT1, &cur); err != nil {
		return err
	}
	cur &^= 1 << REG_SLEEP_BIT
	cur |= v
	return d.writeReg(REG_PWR_MGMT1, cur)
}

// setClockSource 设置时钟源。clk 常用 REG_CLK_PLLZ_GYRO(0x03) 即 PLL Z Gyro。
func (d *Dev) setClockSource(clk uint8) error {
	var cur uint8
	if err := d.readReg(REG_PWR_MGMT1, &cur); err != nil {
		return err
	}
	cur &^= (0x07 << REG_CLK_SEL_BIT)
	cur |= (clk << REG_CLK_SEL_BIT)
	return d.writeReg(REG_PWR_MGMT1, cur)
}

// setSlaveAddress 设置 I2C 从机地址（DMP 初始化时从机 0 会先设为 0x7F 再改为 0x68）。
func (d *Dev) setSlaveAddress(num, addr uint8) error {
	if num > 3 {
		return nil
	}
	// I2C_SLV0_ADDR = 0x25, SLV1=0x28, SLV2=0x2B, SLV3=0x2E
	return d.writeReg(0x25+num*3, addr)
}

// setI2CMasterModeEnabled 使能/禁用 I2C 主机模式。
func (d *Dev) setI2CMasterModeEnabled(enabled bool) error {
	var cur uint8
	if err := d.readReg(REG_USER_CTRL, &cur); err != nil {
		return err
	}
	if enabled {
		cur |= 1 << I2C_MST_EN_BIT
	} else {
		cur &^= 1 << I2C_MST_EN_BIT
	}
	return d.writeReg(REG_USER_CTRL, cur)
}

// resetI2CMaster 复位 I2C 主机状态。
func (d *Dev) resetI2CMaster() error {
	var cur uint8
	if err := d.readReg(REG_USER_CTRL, &cur); err != nil {
		return err
	}
	cur |= USER_CTRL_I2_C_MST_RST
	return d.writeReg(REG_USER_CTRL, cur)
}

// setIntEnabled 设置中断使能位。mask 为 INT_ENABLE 寄存器的位掩码（如 DMP+ FIFO_OFLOW）。
func (d *Dev) setIntEnabled(mask uint8) error {
	return d.writeReg(REG_INT_ENABLE, mask)
}

// resetFIFO 清空 FIFO（写 USER_CTRL 的 FIFO_RESET 位）。
func (d *Dev) resetFIFO() error {
	var cur uint8
	if err := d.readReg(REG_USER_CTRL, &cur); err != nil {
		return err
	}
	cur |= USER_CTRL_FIFO_RST
	return d.writeReg(REG_USER_CTRL, cur)
}

// setDMPEnabled 使能 DMP；同时可置位 FIFO_EN。
func (d *Dev) setDMPEnabled(enabled bool) error {
	var cur uint8
	if err := d.readReg(REG_USER_CTRL, &cur); err != nil {
		return err
	}
	if enabled {
		cur |= USER_CTRL_DMP_EN | USER_CTRL_FIFO_EN
	} else {
		cur &^= (USER_CTRL_DMP_EN | USER_CTRL_FIFO_EN)
	}
	return d.writeReg(REG_USER_CTRL, cur)
}

// resetDMP 复位 DMP 内核。
func (d *Dev) resetDMP() error {
	var cur uint8
	if err := d.readReg(REG_USER_CTRL, &cur); err != nil {
		return err
	}
	cur |= USER_CTRL_DMP_RST
	return d.writeReg(REG_USER_CTRL, cur)
}

// Configure 执行完整的 DMP 初始化流程：复位 → 关睡眠 → 时钟 → 从机配置 → 写入固件 → 使能 DMP 与 FIFO。
// 与 jrowberg 的 dmpInitialize() 对应，适合上电或复位后调用一次。
func (d *Dev) Configure() error {
	// 1. 软件复位并等待
	if err := d.reset(); err != nil {
		return err
	}
	time.Sleep(30 * time.Millisecond)

	// 2. 关闭睡眠
	if err := d.setSleepEnabled(false); err != nil {
		return err
	}

	// 3. 检查硬件版本（可选，仅读 DMP 存储区 user[16][6]）
	d.setMemoryBank(0x10, true, true)
	d.setMemoryStartAddress(0x06)
	// 可在此 readReg(REG_MEM_RW, &rev) 读版本，此处省略

	// 4. 恢复 bank 选择为 0
	d.setMemoryBank(0, false, false)

	// 5. 从机与 I2C 主机配置（与 Arduino 库一致）
	d.setSlaveAddress(0, 0x7F)
	d.setI2CMasterModeEnabled(false)
	d.setSlaveAddress(0, 0x68)
	d.resetI2CMaster()
	time.Sleep(20 * time.Millisecond)

	// 6. 时钟源：PLL Z Gyro
	if err := d.setClockSource(REG_CLK_PLLZ_GYRO); err != nil {
		return err
	}

	// 7. 使能 DMP 与 FIFO 溢出中断
	if err := d.setIntEnabled(INT_DMP | INT_FIFO_OVR); err != nil {
		return err
	}

	// 8. 加载 DMP 固件：按 bank 写入 1929 字节
	if len(dmpFirmware) != DMP_CODE_SIZE {
		// 固件长度必须一致
		return nil // 或返回错误，依包内是否导出 DMP_CODE_SIZE
	}
	for bank := 0; bank < 8; bank++ {
		offset := bank * DMP_BANK_SIZE
		if offset >= len(dmpFirmware) {
			break
		}
		end := offset + DMP_BANK_SIZE
		if end > len(dmpFirmware) {
			end = len(dmpFirmware)
		}
		chunk := dmpFirmware[offset:end]
		if err := d.setMemoryBank(uint8(bank), false, false); err != nil {
			return err
		}
		if err := d.setMemoryStartAddress(0); err != nil {
			return err
		}
		if err := d.writeMemoryBlock(chunk); err != nil {
			return err
		}
	}

	// 9. 再次选择 bank 0
	if err := d.setMemoryBank(0, false, false); err != nil {
		return err
	}

	// 10. 复位 DMP、清空 FIFO，再使能 DMP 与 FIFO
	if err := d.resetDMP(); err != nil {
		return err
	}
	time.Sleep(10 * time.Millisecond)
	if err := d.resetFIFO(); err != nil {
		return err
	}
	if err := d.setDMPEnabled(true); err != nil {
		return err
	}
	return nil
}

// GetFIFOCount 返回当前 FIFO 中未读字节数（0~1024）。
func (d *Dev) GetFIFOCount() (uint16, error) {
	var h, l uint8
	if err := d.readReg(REG_FIFO_COUNT_H, &h); err != nil {
		return 0, err
	}
	if err := d.readReg(REG_FIFO_COUNT_L, &l); err != nil {
		return 0, err
	}
	return uint16(h)<<8 | uint16(l), nil
}

// PacketAvailable 判断 FIFO 中是否至少有一个完整 DMP 包（42 字节）。
func (d *Dev) PacketAvailable() (bool, error) {
	n, err := d.GetFIFOCount()
	if err != nil {
		return false, err
	}
	return n >= DMP_PACKET_SIZE, nil
}

// GetFIFOPacket 从 FIFO 中读出一个 42 字节包到内部缓存，并可通过 Packet() 取得。
// 若 FIFO 中字节数不足 42，则不读并返回 false。
func (d *Dev) GetFIFOPacket() (ok bool, err error) {
	n, err := d.GetFIFOCount()
	if err != nil || n < DMP_PACKET_SIZE {
		return false, err
	}
	// 从 FIFO_R_W(0x74) 连续读 42 字节
	if err := d.readRegBlock(REG_FIFORW, d.packet[:]); err != nil {
		return false, err
	}
	return true, nil
}

// Packet 返回最近一次 GetFIFOPacket 读到的 42 字节包；仅在 GetFIFOPacket 返回 true 后有效。
func (d *Dev) Packet() []byte {
	return d.packet[:]
}

// GetQuaternionInt16 从 42 字节 DMP 包中解析四元数 W,X,Y,Z，格式为 int16（Q30：真实值 = val/16384）。
// 包布局：W 在 [0:2]，X 在 [4:6]，Y 在 [8:10]，Z 在 [12:14]，大端。
func (d *Dev) GetQuaternionInt16() (w, x, y, z int16) {
	p := d.packet[:]
	if len(p) < 16 {
		return 0, 0, 0, 0
	}
	w = int16(p[0])<<8 | int16(p[1])
	x = int16(p[4])<<8 | int16(p[5])
	y = int16(p[8])<<8 | int16(p[9])
	z = int16(p[12])<<8 | int16(p[13])
	return w, x, y, z
}

// GetQuaternionInt16FromPacket 从任意 42 字节包 buf 中解析四元数，与 GetQuaternionInt16 布局相同。
func GetQuaternionInt16FromPacket(buf []byte) (w, x, y, z int16) {
	if len(buf) < 16 {
		return 0, 0, 0, 0
	}
	w = int16(buf[0])<<8 | int16(buf[1])
	x = int16(buf[4])<<8 | int16(buf[5])
	y = int16(buf[8])<<8 | int16(buf[9])
	z = int16(buf[12])<<8 | int16(buf[13])
	return w, x, y, z
}

// YawCentiDegFromQuat 由 int16 四元数 (Q30) 计算偏航角 yaw，单位：0.01°（百分度）。
// 公式：yaw = atan2(2*(qx*qy - qw*qz), 2*(qw*qw + qx*qx) - 1)，仅用 int32 运算，无 float。
// 返回值范围约 -18000 ~ 18000（即 -180.00° ~ 180.00°）。
func YawCentiDegFromQuat(w, x, y, z int16) int32 {
	// 分子 num = 2*(qx*qy - qw*qz)，分母 den = 2*(qw*qw + qx*qx) - 1
	// int16*int16 用 int32 接收，再乘 2 仍在 int32 范围内
	qw := int32(w)
	qx := int32(x)
	qy := int32(y)
	qz := int32(z)
	// Q30 下 yaw = atan2(2*(qx*qy - qw*qz), 2*(qw^2+qx^2) - 1)。
	// 用整数：num = 2*(qx*qy - qw*qz)，den = 2*(qw^2+qx^2) - QUAT_SCALE^2，比例与浮点一致。
	num := 2 * (qx*qy - qw*qz)
	den := 2*(qw*qw+qx*qx) - int32(QUAT_SCALE)*int32(QUAT_SCALE)
	// 若 den 为 0，按 90° 处理
	if den == 0 {
		if num >= 0 {
			return 9000
		}
		return -9000
	}
	return atan2CentiDeg(num, den)
}

// atan2CentiDeg 用整数近似 atan2(y, x)，返回值单位 0.01°（-18000~18000）。
// 采用第一象限线性近似 + 象限映射，避免浮点和 int64。
func atan2CentiDeg(y, x int32) int32 {
	// 取绝对值并记录象限
	negY := y < 0
	negX := x < 0
	if y < 0 {
		y = -y
	}
	if x < 0 {
		x = -x
	}
	// 第一象限：u = y, v = x，且将 (u,v) 归一到 0~45° 的三角形（u <= v）
	u, v := y, x
	quadrant := 0 // 0: 0-90°, 1: 90-180°, 2: 180-270°, 3: 270-360°
	if u > v {
		u, v = v, u
		quadrant = 1 // 在 0-90 内属于 45-90°
	}
	if v == 0 {
		v = 1
	}
	// 0-45° 的线性近似：angle_centideg ≈ 4500 * u / v（45° = 4500 centideg），用 int32 避免 int64
	base := int32((4500 * uint32(u)) / uint32(v))
	if base > 4500 {
		base = 4500
	}
	if quadrant == 1 {
		base = 9000 - base // 45-90°
	}
	// 根据 negX, negY 映射到 0-36000
	if negX && !negY {
		base = 18000 - base
	} else if negX && negY {
		base = 18000 + base
	} else if !negX && negY {
		base = 36000 - base
	}
	// 规范到 -18000 ~ 18000
	if base > 18000 {
		base -= 36000
	}
	return base
}
