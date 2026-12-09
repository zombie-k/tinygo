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

// displayPreempt：oled.New 时注册为 AbortDMA。
// RunControl / EnterControl 先调它，把未完成的刷屏掐掉并 Unlock。
var displayPreempt func()

// busRecover：应用层注册的硬件总线恢复回调（SWRST + 9-clock RecoverI2C + Reconfigure），
// 当 STOP 超时或从机拉死 SDA 时由 EnterControl 触发。
var busRecover func()

// SetDisplayPreempt 由显示驱动注册；传 nil 清除。
func SetDisplayPreempt(fn func()) {
	displayPreempt = fn
}

// SetBusRecover 注册 I2C1 硬件总线锁死恢复回调；传 nil 清除。
func SetBusRecover(fn func()) {
	busRecover = fn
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

// Lock：有界自旋（72MHz 下约 30~50ms 上限，远小于 IWDG 看门狗超时）。
func Lock() bool {
	for i := 0; i < 200_000; i++ {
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

// EnterControl 是零闭包分配的高优先级控制事务入口：
// 1) 抢占在途低优先级 OLED DMA；
// 2) 获取软件总线锁；
// 3) 等待物理总线 STOP 完成且 SR2.BUSY==0（防 STM32F103 STOP→START 硬件竞态）；
// 4) 若硬件仍卡死（从机拉低 SDA），触发 busRecover 恢复总线。
// 返回 true 时调用方必须在短事务结束后调用 LeaveControl()。
func EnterControl() bool {
	preemptDisplay()
	if !Lock() {
		preemptDisplay()
		if !Lock() {
			return false
		}
	}
	if !waitHardwareIdle() && busRecover != nil {
		busRecover()
	}
	return true
}

// LeaveControl 释放由 EnterControl 获取的总线锁。
func LeaveControl() {
	Unlock()
}

// RunControl：高优先级短事务模板。
//
//	i2cbus.RunControl(func() {
//	    servos.SetPhased(...) // 内部会 I2C Tx
//	    mpu.Update()
//	})
//
// 步骤：Abort 显示 → 持锁 → 等硬件 STOP 完成 → fn → 解锁。
func RunControl(fn func()) {
	if !EnterControl() {
		return
	}
	fn()
	LeaveControl()
}

// Run 即 RunControl（默认按控制优先级理解）。
func Run(fn func()) { RunControl(fn) }

// TryRunControl：抢占后仍拿不到锁则跳过本周期控制（极少用）。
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
