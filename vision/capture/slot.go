// Package capture 提供与具体业务解耦的通用视频采集管线：
//   - Slot[T]：容量为 1 的线程安全最新值槽；
//   - FrameSlot：单生产者/单消费者无撕裂三缓冲帧槽（含 1-buffered 通知通道 WaitAcquire，消除 5ms 忙轮询）；
//   - Rpicam 采集管道：强制 64B ISP stride 对齐 + 180° 硬件 --rotation 卸载 + 进程组 SIGTERM/SIGKILL 回收；
//   - GoCV 采集与零 Mat.Clone() JPEG 编码（//go:build ort）。
package capture

import (
	"context"
	"sync"

	"github.com/zombie-k/tinygo/vision/detect"
)

// Slot 只保留一份最新值并附带单调递增序号 seq，后写覆盖先写，零值可用。
type Slot[T any] struct {
	mu  sync.Mutex
	v   T
	seq uint64
	ok  bool
}

// Store 覆写最新值并递增序号，返回本次写入的单调序号。
func (s *Slot[T]) Store(v T) uint64 {
	s.mu.Lock()
	s.v = v
	s.seq++
	s.ok = true
	seq := s.seq
	s.mu.Unlock()
	return seq
}

// Clear 复位槽位内容（保留单调序号语义，令 Load 返回 ok=false）。
func (s *Slot[T]) Clear() {
	s.mu.Lock()
	var zero T
	s.v = zero
	s.ok = false
	s.mu.Unlock()
}

// Load 返回最新值与是否有效。
func (s *Slot[T]) Load() (T, bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.v, s.ok
}

// LoadSeq 返回最新值、写入序号与是否有效。
func (s *Slot[T]) LoadSeq() (T, uint64, bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.v, s.seq, s.ok
}

// FrameSlot 是面向单生产者（采图）与单消费者（推理）的无撕裂三缓冲槽，
// 附带容量 1 的通知通道 notify，供 WaitAcquire 阻塞唤醒（零忙轮询、零漏唤醒）。
type FrameSlot struct {
	mu       sync.Mutex
	bufs     [3]detect.RawFrame
	writeIdx int
	readyIdx int
	readIdx  int
	seq      uint64
	hasData  bool
	inited   bool
	notify   chan struct{}
}

func (f *FrameSlot) ensureInitLocked() {
	if !f.inited {
		f.writeIdx = 0
		f.readyIdx = 1
		f.readIdx = 2
		f.notify = make(chan struct{}, 1)
		f.inited = true
	}
}

// WriteBuffer 返回生产者当前独占的可写帧缓冲（仅限单一采集协程调用）。
func (f *FrameSlot) WriteBuffer() *detect.RawFrame {
	f.mu.Lock()
	f.ensureInitLocked()
	idx := f.writeIdx
	f.mu.Unlock()
	return &f.bufs[idx]
}

// Publish 发布刚写入完成的帧并唤醒等待中的消费者。
func (f *FrameSlot) Publish() uint64 {
	f.mu.Lock()
	f.ensureInitLocked()
	f.writeIdx, f.readyIdx = f.readyIdx, f.writeIdx
	f.seq++
	f.hasData = true
	seq := f.seq
	ch := f.notify
	f.mu.Unlock()
	select {
	case ch <- struct{}{}:
	default:
	}
	return seq
}

// Acquire 非阻塞获取比 lastSeq 更新的最新一帧。
func (f *FrameSlot) Acquire(lastSeq uint64) (detect.RawFrame, uint64, bool) {
	f.mu.Lock()
	f.ensureInitLocked()
	if !f.hasData || f.seq == lastSeq {
		f.mu.Unlock()
		return detect.RawFrame{}, lastSeq, false
	}
	f.readIdx, f.readyIdx = f.readyIdx, f.readIdx
	frame := f.bufs[f.readIdx]
	seq := f.seq
	f.mu.Unlock()
	return frame, seq, true
}

// WaitAcquire 阻塞等待比 lastSeq 更新的新帧或 ctx 取消（彻底取代 5ms 忙轮询）。
func (f *FrameSlot) WaitAcquire(ctx context.Context, lastSeq uint64) (detect.RawFrame, uint64, bool) {
	for {
		if ctx.Err() != nil {
			return detect.RawFrame{}, lastSeq, false
		}
		f.mu.Lock()
		f.ensureInitLocked()
		if f.hasData && f.seq != lastSeq {
			f.readIdx, f.readyIdx = f.readyIdx, f.readIdx
			frame := f.bufs[f.readIdx]
			seq := f.seq
			f.mu.Unlock()
			return frame, seq, true
		}
		ch := f.notify
		f.mu.Unlock()

		select {
		case <-ctx.Done():
			return detect.RawFrame{}, lastSeq, false
		case <-ch:
		}
	}
}
