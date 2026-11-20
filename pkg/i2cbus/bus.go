// Package i2cbus 为共享 I2C1（OLED DMA / PCA9685 / MPU6050）提供带优先级的总线仲裁。
//
// 优先级（高 → 低）：
//  1. 控制类：舵机、MPU —— RunControl / Run（可抢占 OLED DMA）
//  2. 显示类：OLED —— 仅 TryLock；被抢占时中止刷屏（花一帧可接受）
//
// DMA 收益：刷屏不堵 CPU。控制要总线时不傻等整帧显示。
package i2cbus

import "sync/atomic"

var locked uint32

// 由 oleddma.Init/New 注册：中止 OLED DMA 并 Unlock。
var displayPreempt func()

// SetDisplayPreempt 注册/清除显示抢占回调。
func SetDisplayPreempt(fn func()) {
	displayPreempt = fn
}

func preemptDisplay() {
	if displayPreempt != nil {
		displayPreempt()
	}
}

// Busy 总线是否被占用。
func Busy() bool {
	return atomic.LoadUint32(&locked) != 0
}

// TryLock 非阻塞占用（OLED 刷屏用这个，抢不到就本帧不刷）。
func TryLock() bool {
	return atomic.CompareAndSwapUint32(&locked, 0, 1)
}

// Lock 自旋占用（仅用于必须完成的路径，如 Init 后首帧 Flush）。
func Lock() bool {
	for i := 0; i < 5_000_000; i++ {
		if TryLock() {
			return true
		}
	}
	return false
}

// Unlock 释放总线。
func Unlock() {
	atomic.StoreUint32(&locked, 0)
}

// RunControl 高优先级：先抢占 OLED DMA，再持锁执行舵机/MPU 等短事务。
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

// Run 默认即控制优先级（别名）。
func Run(fn func()) { RunControl(fn) }

// TryRunControl 抢占后仍拿不到锁则跳过。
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
