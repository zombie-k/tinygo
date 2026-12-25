package main

import (
	"context"
	"encoding/json"
	"fmt"
	"net"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
)

type subscriber struct {
	addr        *net.UDPAddr
	wantVideo   bool
	jpegQuality int
	lastSeen    time.Time
}

type peerReassembler struct {
	r        *relay.Reassembler
	lastSeen time.Time
}

func (h *Hub) LocalUDPAddr() string {
	if h.udpConn == nil {
		return ""
	}
	return h.udpConn.LocalAddr().String()
}

// HasVideoSubscribers 供视觉管线决定是否执行推理/JPEG 编码（无订阅者时跳过编码节省 CPU）。
func (h *Hub) HasVideoSubscribers() (bool, int) {
	if h.udpConn == nil {
		return false, 0
	}
	now := time.Now()
	h.subMu.RLock()
	defer h.subMu.RUnlock()
	bestQ := 0
	for _, s := range h.subs {
		if now.Sub(s.lastSeen) <= subscriberTTL && s.wantVideo {
			q := s.jpegQuality
			if q <= 0 {
				q = 70
			}
			if q > bestQ {
				bestQ = q
			}
		}
	}
	return bestQ > 0, bestQ
}

func (h *Hub) PublishMedia(mf relay.MediaFrame) {
	if h.udpConn == nil {
		return
	}
	h.mediaSlot.Store(mf)
	select {
	case h.mediaNotify <- struct{}{}:
	default:
	}
}

func (h *Hub) udpRxLoop(ctx context.Context) {
	buf := make([]byte, relay.MaxPacketBytes)
	peers := make(map[string]*peerReassembler)
	var lastPrune time.Time

	for ctx.Err() == nil {
		_ = h.udpConn.SetReadDeadline(time.Now().Add(100 * time.Millisecond))
		n, raddr, err := h.udpConn.ReadFromUDP(buf)
		if err != nil {
			if ne, ok := err.(net.Error); ok && ne.Timeout() {
				continue
			}
			return
		}
		pkt, err := relay.DecodeChunk(buf[:n])
		if err != nil {
			continue
		}
		now := time.Now()
		if now.Sub(lastPrune) > subscriberTTL {
			for k, p := range peers {
				if now.Sub(p.lastSeen) > subscriberTTL {
					delete(peers, k)
				}
			}
			lastPrune = now
		}
		var payload []byte
		if pkt.TotalChunks == 1 {
			payload = make([]byte, len(pkt.Payload))
			copy(payload, pkt.Payload)
		} else {
			key := raddr.String()
			pr, ok := peers[key]
			if !ok {
				if len(peers) >= maxUDPPeers {
					continue
				}
				pr = &peerReassembler{r: relay.NewReassembler(4, 250*time.Millisecond)}
				peers[key] = pr
			}
			pr.lastSeen = now
			var done bool
			payload, done = pr.r.Feed(pkt, now)
			if !done {
				continue
			}
		}
		switch pkt.Channel {
		case relay.ChanProtoTx:
			h.touchSubscriber(raddr)
			h.handleProtoTx(payload, raddr)
		case relay.ChanAgentCmd:
			h.handleAgentCmd(payload, raddr)
		}
	}
}

func (h *Hub) handleProtoTx(raw []byte, raddr *net.UDPAddr) {
	var dec protocol.Decoder
	for _, b := range raw {
		fr, ok := dec.Feed(b)
		if !ok {
			continue
		}
		// 1. 最高优先级急停（System.Stop / Chassis.Stop）
		if fr.Type == protocol.TYPE_REQ &&
			((fr.Dev == protocol.DEV_SYSTEM && fr.Cmd == protocol.CMD_SYSTEM_STOP) ||
				(fr.Dev == protocol.DEV_CHASSIS && fr.Cmd == protocol.CMD_CHASSIS_STOP)) {
			changed := h.preemptToPC()
			_ = h.sendCarFrame(fr)
			if changed {
				h.broadcastAgentRspExcept(nil)
			}
			continue
		}

		// 1b. 安全撤防抢占（CMD_SYSTEM_SET_READY(0)）：不锁 Failsafe，从视觉抢占时先发 Drive(0,0) 清速。
		if fr.Type == protocol.TYPE_REQ &&
			fr.Dev == protocol.DEV_SYSTEM &&
			fr.Cmd == protocol.CMD_SYSTEM_SET_READY &&
			fr.Len >= 1 && fr.Payload[0] == 0 {
			wasVision, changed := h.preemptToPCWithPrev()
			if wasVision {
				_ = h.sendCarFrame(protocol.DriveFrame(h.nextCarSeq(), 0, 0))
			}
			_ = h.sendCarFrame(fr)
			if changed {
				h.broadcastAgentRspExcept(nil)
			}
			continue
		}

		// 2. 只读白名单放行（Protocol v2: Ping / Status）
		if isReadOnlyFrame(fr) {
			_ = h.sendCarFrame(fr)
			continue
		}

		// 3. 受控写帧仲裁：视觉主导时拒绝并回 RESULT_BUSY；OwnerPC 写帧取消在途 pendingRelease 并持代际令牌受控写入。
		h.ownerMu.Lock()
		if h.owner == relay.OwnerVision {
			h.ownerMu.Unlock()
			h.replyProtoBusy(fr, raddr)
			continue
		}
		h.pendingRelease = false
		h.ownerGen++
		gen := h.ownerGen
		h.ownerMu.Unlock()

		// 若在写帧瞬间被切走控制权，则拒绝写串口并回 RESULT_BUSY，彻底消除 PC 写帧无锁竞态窗口。
		if !h.sendControlledFrame(relay.OwnerPC, gen, fr) {
			h.replyProtoBusy(fr, raddr)
		}
	}
}

func (h *Hub) preemptToPC() bool {
	_, changed := h.preemptToPCWithPrev()
	return changed
}

func (h *Hub) preemptToPCWithPrev() (wasVision bool, changed bool) {
	h.ownerMu.Lock()
	prevOwner := h.owner
	prevMode := h.visionMode
	wasVision = prevOwner == relay.OwnerVision
	h.owner = relay.OwnerPC
	h.ownerGen++
	h.pendingRelease = false
	h.visionLinkReady = false
	if h.visionMode == relay.VisionTrack {
		h.visionMode = h.downgradeVisionModeLocked()
	}
	changed = prevOwner != relay.OwnerPC || h.visionMode != prevMode
	h.ownerMu.Unlock()
	return wasVision, changed
}

// isReadOnlyFrame 定义视觉主导时放行的 Protocol v2 只读请求白名单（v2 已移除 3 个空壳读命令）。
func isReadOnlyFrame(f protocol.Frame) bool {
	return f.Type == protocol.TYPE_REQ &&
		f.Dev == protocol.DEV_SYSTEM &&
		(f.Cmd == protocol.CMD_SYSTEM_PING || f.Cmd == protocol.CMD_SYSTEM_STATUS)
}

func (h *Hub) replyProtoBusy(req protocol.Frame, raddr *net.UDPAddr) {
	var buf [protocol.MAX_FRAME]byte
	rsp := protocol.NewFrame(protocol.TYPE_RSP, req.Dev, req.Cmd, req.Seq, []byte{byte(protocol.RESULT_BUSY)})
	if n := protocol.Encode(rsp, buf[:]); n > 0 {
		h.sendTo(raddr, relay.ChanProtoRx, buf[:n])
	}
}

func hasTuningFields(cmd relay.AgentCmd) bool {
	return cmd.TrackMode != "" || cmd.YawKp != nil || cmd.YawKd != nil || cmd.PitchKp != nil || cmd.PitchKd != nil
}

func (h *Hub) handleAgentCmd(raw []byte, raddr *net.UDPAddr) {
	var cmd relay.AgentCmd
	if err := json.Unmarshal(raw, &cmd); err != nil {
		h.sendAgentRsp(raddr, h.buildAgentRsp(0, false, err.Error()))
		return
	}
	switch cmd.Op {
	case relay.OpSubscribe:
		now := time.Now()
		h.subMu.Lock()
		if s := h.touchSubscriberLocked(raddr, now); s != nil {
			if cmd.WantVideo != nil {
				s.wantVideo = *cmd.WantVideo
			}
			if cmd.JPEGQuality >= 20 && cmd.JPEGQuality <= 95 {
				s.jpegQuality = cmd.JPEGQuality
			}
		}
		h.subMu.Unlock()
		h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, true, ""))

	case relay.OpUnsubscribe:
		h.subMu.Lock()
		delete(h.subs, raddr.String())
		h.subMu.Unlock()

	case relay.OpSetOwner:
		h.touchSubscriber(raddr)
		changed, err := h.setOwnerInternal(cmd.Owner)
		if err != nil {
			h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, false, err.Error()))
			return
		}
		// 请求方仅收 1 次带 ReqID 的精确应答，其余订阅者收主动广播（ReqID=0），绝不重复回包。
		h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, true, ""))
		if changed {
			h.broadcastAgentRspExcept(raddr)
		}

	case relay.OpSetVision:
		h.touchSubscriber(raddr)
		if h.vision == nil {
			h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, false, "vision plugin not enabled"))
			return
		}
		// 先全量校验（VisionMode + 调参合法性），任一失败不产生任何半生效副作用。
		if cmd.VisionMode != "" {
			if err := validateVisionMode(cmd.VisionMode, h.vision.HasDetector()); err != nil {
				h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, false, err.Error()))
				return
			}
		}
		if hasTuningFields(cmd) {
			if !h.vision.HasDetector() {
				h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, false, "detector not loaded (start agent with -model)"))
				return
			}
			if err := h.vision.ApplyTuning(cmd); err != nil {
				h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, false, err.Error()))
				return
			}
		}
		changed := false
		if cmd.VisionMode != "" {
			var err error
			changed, err = h.setVisionModeInternal(cmd.VisionMode)
			if err != nil {
				h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, false, err.Error()))
				return
			}
		}
		// 单次精确回包（不与 broadcastAgentRsp 重复发送给调用方）。
		h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, true, ""))
		if changed || hasTuningFields(cmd) {
			h.broadcastAgentRspExcept(raddr)
		}

	case relay.OpResetTracker:
		h.touchSubscriber(raddr)
		// 同步清空 visionCmdSlot，防止复位后继续重放最长 550ms 的陈旧油门指令。
		h.ClearVisionCommand()
		if h.vision != nil {
			h.vision.ResetTracker()
		}
		h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, true, ""))

	case relay.OpGetState:
		h.touchSubscriber(raddr)
		h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, true, ""))

	default:
		h.sendAgentRsp(raddr, h.buildAgentRsp(cmd.ReqID, false, "unknown op: "+cmd.Op))
	}
}

func (h *Hub) buildAgentRsp(reqID uint32, ok bool, errMsg string) relay.AgentRsp {
	h.ownerMu.RLock()
	owner := h.owner
	vmode := h.visionMode
	h.ownerMu.RUnlock()
	rsp := relay.AgentRsp{
		ReqID:      reqID,
		OK:         ok,
		Error:      errMsg,
		Owner:      owner,
		HasVision:  h.vision != nil,
		VisionMode: vmode,
	}
	if h.vision != nil {
		rsp.HasDetector = h.vision.HasDetector()
		if rsp.HasDetector {
			rsp.TrackMode, rsp.YawKp, rsp.YawKd, rsp.PitchKp, rsp.PitchKd = h.vision.Status()
		}
	}
	return rsp
}

func (h *Hub) sendAgentRsp(raddr *net.UDPAddr, rsp relay.AgentRsp) {
	if raw, err := json.Marshal(rsp); err == nil {
		h.sendTo(raddr, relay.ChanAgentRsp, raw)
	}
}

// broadcastAgentRspExcept 向订阅者广播 ReqID=0 的主动状态通知（可跳过已收到直连应答的 except 对端）。
func (h *Hub) broadcastAgentRspExcept(except *net.UDPAddr) {
	if raw, err := json.Marshal(h.buildAgentRsp(0, true, "")); err == nil {
		h.broadcastToSubscribers(relay.ChanAgentRsp, raw, false, except)
	}
}

func (h *Hub) pruneSubsLocked(now time.Time) {
	for k, s := range h.subs {
		if now.Sub(s.lastSeen) > subscriberTTL {
			delete(h.subs, k)
		}
	}
}

func (h *Hub) touchSubscriber(raddr *net.UDPAddr) {
	if raddr == nil {
		return
	}
	now := time.Now()
	h.subMu.Lock()
	h.touchSubscriberLocked(raddr, now)
	h.subMu.Unlock()
}

func (h *Hub) touchSubscriberLocked(raddr *net.UDPAddr, now time.Time) *subscriber {
	if raddr == nil {
		return nil
	}
	key := raddr.String()
	s, ok := h.subs[key]
	if !ok {
		if len(h.subs) >= maxUDPPeers {
			h.pruneSubsLocked(now)
		}
		if len(h.subs) < maxUDPPeers {
			s = &subscriber{addr: raddr, jpegQuality: 70}
			h.subs[key] = s
		}
	}
	if s != nil {
		s.lastSeen = now
	}
	return s
}

func (h *Hub) mediaTxLoop(ctx context.Context) {
	var lastSeq uint64
	var lastErrLog time.Time
	for {
		select {
		case <-ctx.Done():
			return
		case <-h.mediaNotify:
		}
		mf, seq, ok := h.mediaSlot.LoadSeq()
		if !ok || seq == lastSeq {
			continue
		}
		lastSeq = seq
		raw, err := relay.EncodeMediaFrame(mf)
		if err != nil {
			if lastErrLog.IsZero() || time.Since(lastErrLog) >= 5*time.Second {
				fmt.Printf("agent: encode media frame failed: %v\n", err)
				lastErrLog = time.Now()
			}
			continue
		}
		h.broadcastToSubscribers(relay.ChanMediaFrame, raw, true, nil)
	}
}

func (h *Hub) broadcastToSubscribers(ch relay.Channel, payload []byte, videoOnly bool, except *net.UDPAddr) {
	if h.udpConn == nil {
		return
	}
	now := time.Now()
	exceptKey := ""
	if except != nil {
		exceptKey = except.String()
	}
	var targets []*net.UDPAddr
	hasExpired := false
	h.subMu.RLock()
	for k, s := range h.subs {
		if now.Sub(s.lastSeen) > subscriberTTL {
			hasExpired = true
			continue
		}
		if exceptKey != "" && k == exceptKey {
			continue
		}
		if videoOnly && !s.wantVideo {
			continue
		}
		targets = append(targets, s.addr)
	}
	h.subMu.RUnlock()
	if hasExpired {
		h.subMu.Lock()
		h.pruneSubsLocked(now)
		h.subMu.Unlock()
	}
	if len(targets) == 0 {
		return
	}
	fid := h.udpSeq.Add(1)
	chunks, err := relay.Split(ch, fid, payload, relay.DefaultMTU)
	if err != nil {
		return
	}
	const burstSize = 8
	for _, addr := range targets {
		for start := 0; start < len(chunks); start += burstSize {
			end := min(start+burstSize, len(chunks))
			h.udpMu.Lock()
			for _, c := range chunks[start:end] {
				_, _ = h.udpConn.WriteToUDP(c, addr)
			}
			h.udpMu.Unlock()
			if end < len(chunks) && ch == relay.ChanMediaFrame {
				time.Sleep(250 * time.Microsecond)
			}
		}
	}
}

func (h *Hub) sendTo(addr *net.UDPAddr, ch relay.Channel, payload []byte) {
	if h.udpConn == nil || addr == nil {
		return
	}
	fid := h.udpSeq.Add(1)
	chunks, err := relay.Split(ch, fid, payload, relay.DefaultMTU)
	if err != nil {
		return
	}
	h.udpMu.Lock()
	defer h.udpMu.Unlock()
	for _, c := range chunks {
		_, _ = h.udpConn.WriteToUDP(c, addr)
	}
}
