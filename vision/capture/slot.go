// Package capture 提供与具体视觉业务解耦的通用采集管线：
//   - Slot[T]：容量为 1 的线程安全最新值槽（零排队延迟）；
//   - FrameSlot：单生产者/单消费者无撕裂三缓冲帧槽（输出 detect.RawFrame）；
//   - NormalizeRotateDeg / RotateImage / RotateMat：0/90/180/270° 旋转（倒装/侧装摄像头）；
//   - CaptureLatest / CaptureLatestWithRotate（//go:build ort）：OpenCV 实时采图协程。
package capture

import (
	"sync"

	"github.com/zombie-k/tinygo/vision/detect"
)

// Slot 只保留一份最新值，并附带单调递增的写入序号 seq。
// 容量是 1，后写入直接覆盖先写入，不堆积过期指令/旧帧。零值可用，不必 New。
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

// Load 返回最新值与是否曾写入。
func (s *Slot[T]) Load() (T, bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.v, s.ok
}

// LoadSeq 返回最新值、写入序号与是否曾写入；消费方据此跳过未更新的旧帧。
func (s *Slot[T]) LoadSeq() (T, uint64, bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.v, s.seq, s.ok
}

// FrameSlot 是面向单生产者（相机采集）与单消费者（推理引擎）的无撕裂三缓冲槽。
// 任意时刻 writeIdx / readyIdx / readIdx 始终是 {0,1,2} 的置换：
//   - 生产者独占 bufs[writeIdx]，写完后调用 Publish() 与 readyIdx 交换；
//   - 消费者调用 Acquire(lastSeq) 将 readIdx 与 readyIdx 交换，随后独占 bufs[readIdx]
//     直到下一次 Acquire()。
//
// 即使相机帧率远高于推理帧率（如 30fps vs 5fps），生产者也绝不会覆盖消费者正在读取的像素内存，
// 消除数据竞争与画面撕裂，且预热后全程零堆分配。
type FrameSlot struct {
	mu       sync.Mutex
	bufs     [3]detect.RawFrame
	writeIdx int
	readyIdx int
	readIdx  int
	seq      uint64
	hasData  bool
	inited   bool
}

func (f *FrameSlot) ensureInit() {
	if !f.inited {
		f.writeIdx = 0
		f.readyIdx = 1
		f.readIdx = 2
		f.inited = true
	}
}

// WriteBuffer 返回生产者当前独占的可写帧缓冲（仅限单一采集协程调用）。
func (f *FrameSlot) WriteBuffer() *detect.RawFrame {
	f.mu.Lock()
	f.ensureInit()
	idx := f.writeIdx
	f.mu.Unlock()
	return &f.bufs[idx]
}

// Publish 发布刚写入完成的帧，并与中间槽交换，使生产者立即获得下一块空闲缓冲。
func (f *FrameSlot) Publish() uint64 {
	f.mu.Lock()
	f.ensureInit()
	f.writeIdx, f.readyIdx = f.readyIdx, f.writeIdx
	f.seq++
	f.hasData = true
	seq := f.seq
	f.mu.Unlock()
	return seq
}

// Acquire 获取比 lastSeq 更新的最新一帧。若无新帧返回 (zero, lastSeq, false)；
// 若有新帧则交换进消费者独占槽并返回，直到下次 Acquire 前该帧像素不会被生产者改写。
func (f *FrameSlot) Acquire(lastSeq uint64) (detect.RawFrame, uint64, bool) {
	f.mu.Lock()
	f.ensureInit()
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
