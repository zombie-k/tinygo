package mpudmp

// FIFOCount 当前 FIFO 未读字节数。
func (d *Dev) FIFOCount() (uint16, error) {
	h, err := d.readReg(regFIFOCountH)
	if err != nil {
		return 0, err
	}
	l, err := d.readReg(regFIFOCountL)
	if err != nil {
		return 0, err
	}
	return uint16(h)<<8 | uint16(l), nil
}

// PacketAvailable FIFO 是否至少有一个 42 字节包。
func (d *Dev) PacketAvailable() (bool, error) {
	n, err := d.FIFOCount()
	if err != nil {
		return false, err
	}
	return n >= dmpPacketSize, nil
}

// Update 若有完整包则读入并更新四元数/姿态角。返回 ok=是否更新成功。
func (d *Dev) Update() (ok bool, err error) {
	n, err := d.FIFOCount()
	if err != nil {
		return false, err
	}
	if n > 1024 {
		// 溢出：复位 FIFO
		cur, e := d.readReg(regUserCtrl)
		if e != nil {
			return false, e
		}
		_ = d.writeReg(regUserCtrl, cur|userFIFORst)
		return false, nil
	}
	if n < dmpPacketSize {
		return false, nil
	}
	// 若积压多个包，丢掉旧的只留最新（最多读几包）
	for n >= 2*dmpPacketSize {
		var discard [dmpPacketSize]byte
		if err := d.readBlock(regFIFORW, discard[:]); err != nil {
			return false, err
		}
		n -= dmpPacketSize
	}
	if err := d.readBlock(regFIFORW, d.packet[:]); err != nil {
		return false, err
	}
	d.parsePacket()
	return true, nil
}

func (d *Dev) parsePacket() {
	p := d.packet[:]
	d.qw = int16(p[0])<<8 | int16(p[1])
	d.qx = int16(p[4])<<8 | int16(p[5])
	d.qy = int16(p[8])<<8 | int16(p[9])
	d.qz = int16(p[12])<<8 | int16(p[13])
	d.yawCenti = YawCentiDegFromQuat(d.qw, d.qx, d.qy, d.qz)
	d.pitchCenti, d.rollCenti = PitchRollCentiDegFromQuat(d.qw, d.qx, d.qy, d.qz)
}
