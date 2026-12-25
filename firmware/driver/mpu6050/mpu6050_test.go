package mpu6050

import (
	"errors"
	"testing"
)

type fakeI2C struct {
	gx, gy, gz int16
	fail       bool
	lastReg    byte
	lastRLen   int
}

func (f *fakeI2C) Tx(addr uint16, w, r []byte) error {
	if f.fail {
		return errors.New("i2c nack")
	}
	if len(w) > 0 && len(r) > 0 {
		f.lastReg = w[0]
		f.lastRLen = len(r)
		put := func(dst []byte, v int16) {
			dst[0] = byte(uint16(v) >> 8)
			dst[1] = byte(v)
		}
		switch {
		case w[0] == GYRO_XOUT_H && len(r) == 6:
			put(r[0:2], f.gx)
			put(r[2:4], f.gy)
			put(r[4:6], f.gz)
		case w[0] == GYRO_XOUT_H && len(r) == 2:
			put(r[0:2], f.gx)
		case w[0] == GYRO_YOUT_H && len(r) == 2:
			put(r[0:2], f.gy)
		case w[0] == GYRO_ZOUT_H && len(r) == 2:
			put(r[0:2], f.gz)
		case w[0] == WHO_AM_I && len(r) == 1:
			r[0] = 0x68
		}
	}
	return nil
}

func TestMPU6050Burst2BAnd32BitIntegration(t *testing.T) {
	bus := &fakeI2C{gx: 100, gy: -50, gz: 20}
	dev, err := New(bus)
	if err != nil {
		t.Fatalf("New failed: %v", err)
	}
	dev.SetYawAxis(YAW_AXIS_X, 1)
	dev.calibrateWithDelay(0)
	if !dev.Healthy() {
		t.Fatal("expected healthy after calibrate")
	}
	if bus.lastReg != GYRO_XOUT_H || bus.lastRLen != 6 {
		t.Fatalf("calibrate burst = reg 0x%x len %d, want 0x43 len 6", bus.lastReg, bus.lastRLen)
	}

	// 90 °/s = 90 * 131.072 = 11796.48 LSB; 加上 bias=100 -> 11896。
	// 从静止(0)起步，50 拍 +90°/s 再回到静止(0)：梯形面积 = (0.5 + 49 + 0.5) × 1.80° = +90.00°。
	bus.gx = 100
	dev.UpdateAt(0) // 首拍建立基线，不积分
	if bus.lastReg != GYRO_XOUT_H || bus.lastRLen != 6 {
		t.Fatalf("runtime burst = reg 0x%x len %d, want 0x43 len 6 (avoid STM32F103 2B I2C POS/ACK bug)", bus.lastReg, bus.lastRLen)
	}
	if got := dev.GetYawCentiDeg(); got != 0 {
		t.Fatalf("first tick yaw = %d, want 0", got)
	}

	bus.gx = 100 + 11796
	for i := uint32(1); i <= 50; i++ {
		dev.UpdateAt(i * 20)
	}
	bus.gx = 100
	dev.UpdateAt(51 * 20)
	yaw := dev.GetYawCentiDeg()
	if yaw < 8990 || yaw > 9010 {
		t.Fatalf("1s @ +90 deg/s yaw = %d cdeg, want ~9000", yaw)
	}

	// 对称反向旋转（-90 °/s × 50 拍再回零）：梯形面积 = -90.00°，精确回到 0°
	bus.gx = 100 - 11796
	for i := uint32(52); i <= 101; i++ {
		dev.UpdateAt(i * 20)
	}
	bus.gx = 100
	dev.UpdateAt(102 * 20)
	yaw = dev.GetYawCentiDeg()
	if yaw < -15 || yaw > 15 {
		t.Fatalf("after return yaw = %d cdeg, want ~0", yaw)
	}
}

func TestMPU6050SignDeadzoneErrorAndZeroAllocs(t *testing.T) {
	bus := &fakeI2C{gz: 0}
	dev, err := New(bus)
	if err != nil {
		t.Fatalf("New failed: %v", err)
	}
	dev.SetYawAxis(YAW_AXIS_Z, -1)
	dev.UpdateAt(0)

	// 死区内（<197 LSB）不积分
	bus.gz = 150
	dev.UpdateAt(20)
	if got := dev.GetYawCentiDeg(); got != 0 {
		t.Fatalf("deadzone leaked: yaw=%d", got)
	}

	// yawSign = -1 时正原始角速度积分向负方向
	bus.gz = 11796
	dev.UpdateAt(40)
	dev.UpdateAt(540) // 500ms -> -4500 cdeg
	if got := dev.GetYawCentiDeg(); got > -4400 || got < -4600 {
		t.Fatalf("negative yawSign yaw = %d, want ~-4500", got)
	}

	// I2C 故障后恢复首拍不应跳变
	before := dev.GetYawCentiDeg()
	bus.fail = true
	dev.UpdateAt(600)
	if dev.Healthy() {
		t.Fatal("expected unhealthy on I2C failure")
	}
	bus.fail = false
	dev.UpdateAt(2600) // 恢复首拍只重建基线
	if got := dev.GetYawCentiDeg(); got != before {
		t.Fatalf("recovery tick jumped yaw from %d to %d", before, got)
	}

	// ResetYaw 清零
	dev.ResetYaw()
	if got := dev.GetYawCentiDeg(); got != 0 {
		t.Fatalf("ResetYaw got %d, want 0", got)
	}

	// 热路径零堆分配
	var tick uint32 = 3000
	allocs := testing.AllocsPerRun(200, func() {
		tick += 20
		_ = dev.UpdateAt(tick)
	})
	if allocs != 0 {
		t.Fatalf("UpdateAt allocs = %v, want 0", allocs)
	}
}
