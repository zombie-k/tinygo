package follow

import "sync"

// Slot 只留一份最新值，并附带单调递增的写入序号 seq。
// 检测比 100ms 的发送慢时，发送循环不能等推理返回；推理侧也通过 LoadSeq
// 判断摄像头是否真的送来了新帧，避免对卡死的旧帧重复推理导致小车失控。
// 容量是 1，后写入的直接盖掉先写入的。零值可用，不必 New。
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
