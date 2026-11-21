package mpudmp

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/i2cbus"
)

// Configure：复位 → 传感器参数 → 写入 MotionApps v2 DMP 固件 → 使能 DMP/FIFO。
// 对齐 jrowberg dmpInitialize() + 随后 setDMPEnabled(true)。整段约 1s，期间占 I2C。
func (d *Dev) Configure() error {
	if !d.Connected() {
		return ErrNotConnected
	}

	var err error
	i2cbus.RunControl(func() {
		err = d.configureLocked()
	})
	return err
}

func (d *Dev) configureLocked() error {
	bus, addr := d.bus, d.addr

	// 1. 复位
	if err := writeRegRaw(bus, addr, regPWRMgmt1, 1<<bitDeviceReset); err != nil {
		return err
	}
	time.Sleep(30 * time.Millisecond)

	// 2. 唤醒
	if err := writeRegRaw(bus, addr, regPWRMgmt1, 0); err != nil {
		return err
	}

	// 3. 硬件版本探测（与官方一致，读后忽略）
	_ = writeRegRaw(bus, addr, regBankSel, 0x10| (1<<6)|(1<<5))
	_ = writeRegRaw(bus, addr, regMemStart, 0x06)
	_, _ = readRegRaw(bus, addr, regMemRW)
	_ = writeRegRaw(bus, addr, regBankSel, 0)

	// 4. 从机自检套路
	_ = writeRegRaw(bus, addr, regI2CSlv0Addr, 0x7F)
	cur, _ := readRegRaw(bus, addr, regUserCtrl)
	_ = writeRegRaw(bus, addr, regUserCtrl, cur&^userI2CMst)
	_ = writeRegRaw(bus, addr, regI2CSlv0Addr, 0x68)
	cur, _ = readRegRaw(bus, addr, regUserCtrl)
	_ = writeRegRaw(bus, addr, regUserCtrl, cur|userI2CRst)
	time.Sleep(20 * time.Millisecond)

	// 5. 时钟 PLL Z Gyro
	cur, err := readRegRaw(bus, addr, regPWRMgmt1)
	if err != nil {
		return err
	}
	cur = (cur &^ 0x07) | clkPLLZGyro
	if err := writeRegRaw(bus, addr, regPWRMgmt1, cur); err != nil {
		return err
	}

	// 6. 中断：DMP + FIFO overflow
	if err := writeRegRaw(bus, addr, regIntEnable, (1<<bitFIFOOflowInt)|(1<<bitDMPInt)); err != nil {
		return err
	}

	// 7. 200Hz 采样、EXT_SYNC、DLPF 42Hz、陀螺 ±2000、加速度 ±2g
	if err := writeRegRaw(bus, addr, regSMPLRTDiv, 4); err != nil { // 1k/(1+4)=200
		return err
	}
	if err := writeRegRaw(bus, addr, regConfig, extSyncTemp|dlpfBW42); err != nil {
		return err
	}
	if err := writeRegRaw(bus, addr, regGyroConfig, gyroFS2000); err != nil {
		return err
	}
	if err := writeRegRaw(bus, addr, regAccelConfig, 0); err != nil { // ±2g
		return err
	}

	// 8. 写入 DMP 固件
	if len(dmpFirmware) != dmpCodeSize {
		return ErrFirmware
	}
	if err := loadFirmwareRaw(bus, addr, dmpFirmware); err != nil {
		return err
	}

	// 9. FIFO rate 分频补丁 bank2 @ 0x16
	if err := writeMemAtRaw(bus, addr, 0x02, 0x16, []byte{0x00, fifoRateDivisor}); err != nil {
		return err
	}

	// 10. DMP 启动地址
	if err := writeRegRaw(bus, addr, regDMPCfg1, 0x03); err != nil {
		return err
	}
	if err := writeRegRaw(bus, addr, regDMPCfg2, 0x00); err != nil {
		return err
	}

	// 11. 清 OTP valid
	offs, _ := readRegRaw(bus, addr, regXGOffsTC)
	_ = writeRegRaw(bus, addr, regXGOffsTC, offs&^0x01)

	// 12. 运动检测阈值（与官方一致，可忽略）
	_ = writeRegRaw(bus, addr, regMotThr, 2)
	_ = writeRegRaw(bus, addr, regZrmotThr, 156)
	_ = writeRegRaw(bus, addr, regMotDur, 80)
	_ = writeRegRaw(bus, addr, regZrmotDur, 0)

	// 13. 使能 FIFO + 复位 DMP + 使能 DMP
	cur, _ = readRegRaw(bus, addr, regUserCtrl)
	_ = writeRegRaw(bus, addr, regUserCtrl, cur|userFIFOEn)
	cur, _ = readRegRaw(bus, addr, regUserCtrl)
	_ = writeRegRaw(bus, addr, regUserCtrl, cur|userDMPRst)
	time.Sleep(10 * time.Millisecond)

	cur, _ = readRegRaw(bus, addr, regUserCtrl)
	_ = writeRegRaw(bus, addr, regUserCtrl, (cur|userDMPEn|userFIFOEn)&^userDMPRst)

	// 清 FIFO / INT
	cur, _ = readRegRaw(bus, addr, regUserCtrl)
	_ = writeRegRaw(bus, addr, regUserCtrl, cur|userFIFORst)
	_, _ = readRegRaw(bus, addr, regIntStatus)
	return nil
}

func loadFirmwareRaw(bus i2cBus, addr uint16, fw []byte) error {
	for bank := 0; bank < 8; bank++ {
		off := bank * dmpBankSize
		if off >= len(fw) {
			break
		}
		end := off + dmpBankSize
		if end > len(fw) {
			end = len(fw)
		}
		if err := writeMemAtRaw(bus, addr, uint8(bank), 0, fw[off:end]); err != nil {
			return err
		}
	}
	return writeRegRaw(bus, addr, regBankSel, 0)
}

func writeMemAtRaw(bus i2cBus, addr uint16, bank, start uint8, data []byte) error {
	if err := writeRegRaw(bus, addr, regBankSel, bank&0x1F); err != nil {
		return err
	}
	for i := 0; i < len(data); i += dmpChunkSize {
		end := i + dmpChunkSize
		if end > len(data) {
			end = len(data)
		}
		if err := writeRegRaw(bus, addr, regMemStart, start+uint8(i)); err != nil {
			return err
		}
		for _, b := range data[i:end] {
			if err := writeRegRaw(bus, addr, regMemRW, b); err != nil {
				return err
			}
		}
	}
	return nil
}
