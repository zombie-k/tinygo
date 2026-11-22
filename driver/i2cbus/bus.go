// Package i2cbus：I2C1 上多从机（OLED / PCA9685 舵机 / MPU6050）的软件仲裁。
//
// # 为何需要
//
// 物理上一条 I2C 同时只能有一笔 START…STOP 事务。
// OLED 刷一整屏要发约 1025 字节，用 DMA 时总线会被占用一两毫秒；
// 若舵机此时也去 Tx，两笔会搅在一起 → 花屏/舵机乱跳/总线挂死。
//
// 本包用一把 CAS 锁串行化「谁在用总线」。
//
// # 优先级（设计约束）
//
//	高：RunControl —— 舵机、MPU（可 Abort OLED DMA）
//	低：OLED FlushAsync —— 仅 TryLock，失败就丢帧
//
// 显示花一帧没关系；控制被刷屏拖住不行。
package i2cbus

import "sync/atomic"

// locked：0=空闲，1=有人占用（OLED DMA 或某次 RunControl）。
var locked uint32

// displayPreempt：oleddma.New 时注册为 AbortDMA。
// RunControl 先调它，把未完成的刷屏掐掉并 Unlock。
var displayPreempt func()

// SetDisplayPreempt 由显示驱动注册；传 nil 清除。
func SetDisplayPreempt(fn func()) {
	displayPreempt = fn
}

func preemptDisplay() {
	if displayPreempt != nil {
		displayPreempt()
	}
}

// Busy 仅表示软件锁；不读 I2C_SR2.BUSY。
func Busy() bool {
	return atomic.LoadUint32(&locked) != 0
}

// TryLock：OLED 用。抢不到说明控制正在用总线 → 本帧不刷。
func TryLock() bool {
	return atomic.CompareAndSwapUint32(&locked, 0, 1)
}

// Lock：自旋。Init/Flush 首帧等必须完成的路径用；控制路径也会在抢占后再 Lock。
func Lock() bool {
	for i := 0; i < 5_000_000; i++ {
		if TryLock() {
			return true
		}
	}
	return false
}

// Unlock：DMA 完成中断、AbortDMA、RunControl 结束时调用。
func Unlock() {
	atomic.StoreUint32(&locked, 0)
}

// RunControl：高优先级短事务模板。
//
//	i2cbus.RunControl(func() {
//	    servos.SetPhased(...) // 内部会 I2C Tx
//	    mpu.Update()
//	})
//
// 步骤：Abort 显示 → 持锁 → fn → 解锁。
func RunControl(fn func()) {
	preemptDisplay()
	if !Lock() {
		preemptDisplay()
		if !Lock() {
			return
		}
	}
	fn()
	Unlock()
}

// Run 即 RunControl（默认按控制优先级理解）。
func Run(fn func()) { RunControl(fn) }

// TryRunControl :抢占后仍拿不到锁则跳过本周期控制（极少用）。
func TryRunControl(fn func()) bool {
	preemptDisplay()
	if !TryLock() {
		return false
	}
	fn()
	Unlock()
	return true
}

// TryRun 同 TryRunControl。
func TryRun(fn func()) bool { return TryRunControl(fn) }
