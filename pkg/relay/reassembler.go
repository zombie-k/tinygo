package relay

import "time"

// Reassembler 对单通道或按通道区分的多片 UDP 逻辑帧进行容错重组。
// 设计目标：
//   - 乱序到达可正确拼装；
//   - 重复分片幂等忽略；
//   - 任意分片丢失时不会拼接前后两帧，也不会永久阻塞——槽位满或超时即淘汰最旧残帧；
//   - 无需 EndMarker。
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
	updatedAt  time.Time
	chunks     [][]byte
	got        []bool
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

	// 清理超时残帧
	for i := range r.slots {
		if r.slots[i].used && now.Sub(r.slots[i].updatedAt) > r.timeout {
			r.slots[i] = reasmSlot{}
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
		r.slots[idx] = reasmSlot{
			used:      true,
			ch:        pkt.Channel,
			frameID:   pkt.FrameID,
			total:     pkt.TotalChunks,
			updatedAt: now,
			chunks:    make([][]byte, pkt.TotalChunks),
			got:       make([]bool, pkt.TotalChunks),
		}
	}

	s := &r.slots[idx]
	if s.total != pkt.TotalChunks {
		// 异常元信息不一致，重置槽位
		r.slots[idx] = reasmSlot{}
		return nil, false
	}
	ci := int(pkt.ChunkIdx)
	if !s.got[ci] {
		s.updatedAt = now
		if s.totalBytes+len(pkt.Payload) > MaxFrameBytes {
			r.slots[idx] = reasmSlot{}
			return nil, false
		}
		cp := make([]byte, len(pkt.Payload))
		copy(cp, pkt.Payload)
		s.chunks[ci] = cp
		s.got[ci] = true
		s.received++
		s.totalBytes += len(cp)
	}

	if s.received < s.total {
		return nil, false
	}

	out := make([]byte, 0, s.totalBytes)
	for _, c := range s.chunks {
		out = append(out, c...)
	}
	r.slots[idx] = reasmSlot{}
	return out, true
}
