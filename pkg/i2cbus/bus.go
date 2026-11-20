// Package i2cbus 为共享 I2C1（OLED DMA / PCA9685 / MPU6050）提供总线仲裁。
//
// 澄清（重要）：
//   - I2C 硬件不能「同时」发两笔从机事务；阻塞刷屏时总线也被 OLED 独占同样久。
//   - DMA 的收益是：刷屏期间 CPU 空出来跑电机 PWM、PS2、超声波等非 I2C 工作。
//   - 舵机/MPU 通过 Run() 串行上总线：若 OLED DMA 未结束会短等（通常 <3ms @400kHz），
//     绝不是「刷屏时禁止动舵机」，而是「等当前 I2C 字节传完再发下一笔」——与阻塞方案等价的总线语义，
//     但 CPU 利用率更高。
//
// 推荐主循环：
//
//	i2cbus.Run(func() { servos.Set…; mpu.Update() }) // 短 I2C
//	driver.SetSpeed…; ps2.Read…; ultrasonic…          // 非 I2C，可与 OLED DMA 重叠
//	oled.FlushAsync()                                  // 踢 DMA，立即返回
package i2cbus

import "sync/atomic"

var locked uint32

// Busy 总线是否被占用（含 OLED DMA）。
func Busy() bool {
	return atomic.LoadUint32(&locked) != 0
}

// TryLock 非阻塞尝试占用。
func TryLock() bool {
	return atomic.CompareAndSwapUint32(&locked, 0, 1)
}

// Lock 自旋直到占用成功（带上限，防止死锁挂死）。
func Lock() bool {
	for i := 0; i < 5_000_000; i++ {
		if TryLock() {
			return true
		}
	}
	return false
}

// Unlock 释放。OLED DMA 完成中断与 Run() 正常路径都会调用。
func Unlock() {
	atomic.StoreUint32(&locked, 0)
}

// Run 持锁执行短 I2C 事务。OLED DMA 进行中会等到其 Unlock。
func Run(fn func()) {
	if !Lock() {
		return
	}
	fn()
	Unlock()
}

// TryRun 忙则跳过本周期 I2C，返回是否执行。
func TryRun(fn func()) bool {
	if !TryLock() {
		return false
	}
	fn()
	Unlock()
	return true
}
