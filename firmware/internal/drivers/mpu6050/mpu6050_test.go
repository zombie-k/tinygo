package mpu6050

import (
	"errors"
	"testing"
	"time"
)

// fakeI2C 实现 drivers.I2C，用固定寄存器数据模拟 MPU6050；同时统计配置写和
// 突发读的次数，供测试断言。
type fakeI2C struct {
	data   [14]byte // accel X/Y/Z、温度、gyro X/Y/Z，大端
	fail   bool
	reads  int
	writes int
}

// Tx 区分写配置（无读缓冲）和 14 字节突发读，并校验地址与寄存器。
func (f *fakeI2C) Tx(addr uint16, w, r []byte) error {
	if addr != address {
		return errors.New("unexpected address")
	}
	if f.fail {
		return errors.New("i2c failure")
	}
	if len(r) == 0 {
		f.writes++
		return nil
	}
	if len(w) != 1 || w[0] != regAccelXout {
		return errors.New("unexpected register")
	}
	f.reads++
	copy(r, f.data[:])
	return nil
}

// setRaw 在突发缓冲的指定偏移写入一个大端有符号 16 位值。
func setRaw(data *[14]byte, off int, v int16) {
	data[off] = byte(uint16(v) >> 8)
	data[off+1] = byte(uint16(v))
}

// TestFirstUpdateReadsAndSecondIntegrates 锁定核心契约：New 加一次 Update
// 就应让 Healthy 为 true，且首次 Update 只返回刚读到的轴值、不积分
// （此时 dt 还没有定义）。
func TestFirstUpdateReadsAndSecondIntegrates(t *testing.T) {
	bus := &fakeI2C{}
	setRaw(&bus.data, 0, 16384) // accel X = 1 g（16384 LSB/g）
	setRaw(&bus.data, 12, 1000) // gyro Z = +1000 LSB
	d, err := New(bus)
	if err != nil {
		t.Fatalf("New: %v", err)
	}
	// 仅配置成功不算健康，必须有一次真实读取。
	if d.Healthy() {
		t.Fatal("Healthy must be false after New alone")
	}

	yaw, ax, _, _, _, _, gz := d.Update()
	if !d.Healthy() {
		t.Fatal("Healthy must be true after one successful Update")
	}
	if bus.reads != 1 {
		t.Fatalf("first Update did %d reads, want 1", bus.reads)
	}
	// ax: 16384*15625/256 µg = 1e6 µg -> 1000 mg；
	// gz: 1000*15625/2048*1000 µ°/s ≈ 7.63e6 -> 7 °/s（截断）。
	if yaw != 0 || ax != 1000 || gz != 7 {
		t.Fatalf("first Update = yaw %d, ax %d, gz %d; want 0, 1000, 7", yaw, ax, gz)
	}
	if got := d.GetYawCentiDeg(); got != 0 {
		t.Fatalf("first Update must not integrate, yaw = %d centideg", got)
	}

	// 等 20 ms 让 dt>0，第二次 Update 才真正积分出正 yaw。
	time.Sleep(20 * time.Millisecond)
	d.Update()
	if bus.reads != 2 {
		t.Fatalf("second Update did %d reads total, want 2", bus.reads)
	}
	if got := d.GetYawCentiDeg(); got <= 0 {
		t.Fatalf("second Update should integrate positive yaw, got %d centideg", got)
	}
}

// TestUpdateFailureClearsHealthyAndZeroesAxes 验证读失败时 Healthy 清零、
// yaw 保持原值而六个轴值全部返回 0。
func TestUpdateFailureClearsHealthyAndZeroesAxes(t *testing.T) {
	bus := &fakeI2C{}
	setRaw(&bus.data, 12, 1000)
	d, err := New(bus)
	if err != nil {
		t.Fatalf("New: %v", err)
	}
	d.Update()
	if !d.Healthy() {
		t.Fatal("expected Healthy after a good read")
	}

	bus.fail = true
	yaw, ax, ay, az, gx, gy, gz := d.Update()
	if d.Healthy() {
		t.Fatal("Healthy must be false after a failed read")
	}
	if yaw != 0 || ax != 0 || ay != 0 || az != 0 || gx != 0 || gy != 0 || gz != 0 {
		t.Fatalf("failed Update returned non-zero values: %d %d %d %d %d %d %d",
			yaw, ax, ay, az, gx, gy, gz)
	}
}

// TestNewReturnsConfigureError 验证配置写失败时 New 返回错误并返回 nil 设备，
// 调用方可以据此选择无 IMU 运行。
func TestNewReturnsConfigureError(t *testing.T) {
	d, err := New(&fakeI2C{fail: true})
	if err == nil {
		t.Fatal("New should return the configure error")
	}
	if d != nil {
		t.Fatal("New should return a nil device on configure failure")
	}
}
