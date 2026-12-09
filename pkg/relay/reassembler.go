package relay

import "time"

// Reassembler 对单通道或按通道区分的多片 UDP 逻辑帧进行容错重组。
// 设计目标：
//   - 乱序到达可正确拼装；
//   - 重复分片幂等忽略；
//   - 任意分片丢失时不会拼接前后两帧，也不会永久阻塞——槽位满或超时即淘汰最旧残帧；
//   - 无需 EndMarker；
//   - 槽位复用连续平铺缓冲（buf/offs/lens/got），彻底消除每分片一次 make([]byte) 的高频 GC 抖动。
type Reassembler struct {
	slots   []reasmSlot
	timeout time.Duration
}

type reasmSlot struct {
	used       bool
	ch         Channel
	frameID    uint32
	total      uint16
	received   uint16
	totalBytes int
	inOrder    bool
	updatedAt  time.Time
	buf        []byte // 跨帧复用的连续分片缓冲
	offs       []int  // 各分片在 buf 中的起始偏移
	lens       []int  // 各分片字节长度
	got        []bool // 各分片是否已到达
}

func (s *reasmSlot) reset(ch Channel, frameID uint32, total uint16, now time.Time) {
	n := int(total)
	if cap(s.offs) < n {
		s.offs = make([]int, n)
	} else {
		s.offs = s.offs[:n]
	}
	if cap(s.lens) < n {
		s.lens = make([]int, n)
	} else {
		s.lens = s.lens[:n]
	}
	if cap(s.got) < n {
		s.got = make([]bool, n)
	} else {
		s.got = s.got[:n]
		for i := range s.got {
			s.got[i] = false
		}
	}
	s.buf = s.buf[:0]
	s.used = true
	s.ch = ch
	s.frameID = frameID
	s.total = total
	s.received = 0
	s.totalBytes = 0
	s.inOrder = true
	s.updatedAt = now
}

func (s *reasmSlot) release() {
	s.used = false
	s.received = 0
	s.totalBytes = 0
	s.buf = s.buf[:0]
}

// NewReassembler 创建带 maxSlots 并发重组槽位与残帧超时（默认 250ms）的重组器。
func NewReassembler(maxSlots int, timeout time.Duration) *Reassembler {
	if maxSlots < 2 {
		maxSlots = 4
	}
	if timeout <= 0 {
		timeout = 250 * time.Millisecond
	}
	return &Reassembler{
		slots:   make([]reasmSlot, maxSlots),
		timeout: timeout,
	}
}

// Feed 喂入一个已解码的分片。当该逻辑帧全部分片收齐时返回 (payload, true)；否则返回 (nil, false)。
func (r *Reassembler) Feed(pkt Packet, now time.Time) ([]byte, bool) {
	if pkt.TotalChunks == 0 || int(pkt.TotalChunks) > MaxChunks || pkt.ChunkIdx >= pkt.TotalChunks {
		return nil, false
	}
	if pkt.TotalChunks == 1 {
		if len(pkt.Payload) > MaxFrameBytes {
			return nil, false
		}
		out := make([]byte, len(pkt.Payload))
		copy(out, pkt.Payload)
		return out, true
	}

	// 清理超时残帧（保留底层切片容量供下帧复用）
	for i := range r.slots {
		if r.slots[i].used && now.Sub(r.slots[i].updatedAt) > r.timeout {
			r.slots[i].release()
		}
	}

	// 查找同 (Channel, FrameID) 槽位，或选空闲/最旧槽位复用
	idx := -1
	freeIdx := -1
	oldestIdx := 0
	for i := range r.slots {
		s := &r.slots[i]
		if s.used && s.ch == pkt.Channel && s.frameID == pkt.FrameID {
			idx = i
			break
		}
		if !s.used && freeIdx == -1 {
			freeIdx = i
		}
		if s.used && (!r.slots[oldestIdx].used || s.updatedAt.Before(r.slots[oldestIdx].updatedAt)) {
			oldestIdx = i
		}
	}

	if idx == -1 {
		if freeIdx != -1 {
			idx = freeIdx
		} else {
			idx = oldestIdx
		}
		r.slots[idx].reset(pkt.Channel, pkt.FrameID, pkt.TotalChunks, now)
	}

	s := &r.slots[idx]
	if s.total != pkt.TotalChunks {
		// 异常元信息不一致，释放槽位
		s.release()
		return nil, false
	}
	ci := int(pkt.ChunkIdx)
	if !s.got[ci] {
		s.updatedAt = now
		if s.totalBytes+len(pkt.Payload) > MaxFrameBytes {
			s.release()
			return nil, false
		}
		if ci != int(s.received) {
			s.inOrder = false
		}
		off := len(s.buf)
		s.buf = append(s.buf, pkt.Payload...)
		s.offs[ci] = off
		s.lens[ci] = len(pkt.Payload)
		s.got[ci] = true
		s.received++
		s.totalBytes += len(pkt.Payload)
	}

	if s.received < s.total {
		return nil, false
	}

	out := make([]byte, s.totalBytes)
	if s.inOrder {
		copy(out, s.buf[:s.totalBytes])
	} else {
		pos := 0
		for i := 0; i < int(s.total); i++ {
			l := s.lens[i]
			copy(out[pos:pos+l], s.buf[s.offs[i]:s.offs[i]+l])
			pos += l
		}
	}
	s.release()
	return out, true
}
