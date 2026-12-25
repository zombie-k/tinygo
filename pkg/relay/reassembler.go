package relay

import "time"

// ReassemblerStats 记录重组器的运行统计，便于诊断无线链路丢包、乱序回放与超时淘汰。
type ReassemblerStats struct {
	Completed         uint64 // 成功重组交付的逻辑帧数
	DroppedTimeout    uint64 // 因超时未收齐而被淘汰的残帧数
	DroppedEvicted    uint64 // 因 4 槽满载而被 LRU 淘汰的最旧残帧数
	DroppedStaleMedia uint64 // 因 FrameID <= lastMediaFrameID 被丢弃的迟到/乱序媒体分片数
	DroppedMalformed  uint64 // 因非法分片元信息或超长载荷被丢弃的分片数
}

// Reassembler 对多片 UDP 逻辑帧进行容错重组：
//   - 固定 4 槽扁平缓冲（复用 buf/offs/lens/got），稳态零每分片堆分配；
//   - 对 ChanMediaFrame 维护单调 lastMediaFrameID（回绕安全），丢弃迟到/乱序回放旧视频帧并统计。
type Reassembler struct {
	slots            []reasmSlot
	timeout          time.Duration
	hasMediaFrameID  bool
	lastMediaFrameID uint32
	stats            ReassemblerStats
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
	buf        []byte
	offs       []int
	lens       []int
	got        []bool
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

// NewReassembler 创建带 maxSlots（默认 4）并发重组槽位与残帧超时（默认 250ms）的重组器。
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

// Stats 返回当前重组器的累积统计快照。
func (r *Reassembler) Stats() ReassemblerStats {
	return r.stats
}

func frameIDNotNewer(id, last uint32) bool {
	return int32(id-last) <= 0
}

func (r *Reassembler) acceptMediaFrameID(frameID uint32) {
	r.hasMediaFrameID = true
	r.lastMediaFrameID = frameID
	// 交付更新的视频帧后，立即释放槽位中所有更旧的在途视频残帧。
	for i := range r.slots {
		if r.slots[i].used && r.slots[i].ch == ChanMediaFrame && frameIDNotNewer(r.slots[i].frameID, frameID) {
			r.slots[i].release()
			r.stats.DroppedStaleMedia++
		}
	}
}

// Feed 喂入一个已解码的分片。当逻辑帧全部分片收齐时返回 (payload, true)，否则返回 (nil, false)。
func (r *Reassembler) Feed(pkt Packet, now time.Time) ([]byte, bool) {
	if pkt.TotalChunks == 0 || int(pkt.TotalChunks) > MaxChunks || pkt.ChunkIdx >= pkt.TotalChunks {
		r.stats.DroppedMalformed++
		return nil, false
	}
	// 单调媒体帧防乱序回放：已交付更新视频帧时直接丢弃旧 FrameID 分片。
	if pkt.Channel == ChanMediaFrame && r.hasMediaFrameID && frameIDNotNewer(pkt.FrameID, r.lastMediaFrameID) {
		r.stats.DroppedStaleMedia++
		return nil, false
	}
	if pkt.TotalChunks == 1 {
		if len(pkt.Payload) > MaxFrameBytes {
			r.stats.DroppedMalformed++
			return nil, false
		}
		out := make([]byte, len(pkt.Payload))
		copy(out, pkt.Payload)
		r.stats.Completed++
		if pkt.Channel == ChanMediaFrame {
			r.acceptMediaFrameID(pkt.FrameID)
		}
		return out, true
	}

	// 1. 清理超时残帧
	for i := range r.slots {
		if r.slots[i].used && now.Sub(r.slots[i].updatedAt) > r.timeout {
			r.slots[i].release()
			r.stats.DroppedTimeout++
		}
	}

	// 2. 查找同 (Channel, FrameID) 槽位，或选空闲/最旧槽位
	idx, freeIdx, oldestIdx := -1, -1, 0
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
			if r.slots[idx].used {
				r.stats.DroppedEvicted++
			}
		}
		r.slots[idx].reset(pkt.Channel, pkt.FrameID, pkt.TotalChunks, now)
	}

	s := &r.slots[idx]
	if s.total != pkt.TotalChunks {
		s.release()
		r.stats.DroppedMalformed++
		return nil, false
	}
	ci := int(pkt.ChunkIdx)
	if !s.got[ci] {
		s.updatedAt = now
		if s.totalBytes+len(pkt.Payload) > MaxFrameBytes {
			s.release()
			r.stats.DroppedMalformed++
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
	ch, fid := s.ch, s.frameID
	s.release()
	r.stats.Completed++
	if ch == ChanMediaFrame {
		r.acceptMediaFrameID(fid)
	}
	return out, true
}
