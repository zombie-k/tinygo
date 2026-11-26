package follow

import "sync"

// Slot 只留一份最新值。检测比 100ms 的发送慢时，发送循环不能等推理返回，
// 也不能把旧框排成队列跟着跑：人已经走开了，队列里的旧指令还会把车开走。
// 所以容量是 1，后写入的直接盖掉先写入的。零值可用，不必 New。
type Slot[T any] struct {
	mu sync.Mutex
	v  T
	ok bool
}

func (s *Slot[T]) Store(v T) {
	s.mu.Lock()
	s.v = v
	s.ok = true
	s.mu.Unlock()
}

func (s *Slot[T]) Load() (T, bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.v, s.ok
}
