package main

import (
	"context"
	"fmt"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
)

// stm32Port 是 Hub 访问 STM32 串口的最小接口（实车用 *transport.Conn，单测可注入假串口）。
type stm32Port interface {
	Send(f protocol.Frame) error
	Poll(wait time.Duration) (protocol.Frame, bool, error)
	NextSeq() uint8
	Close() error
}

// TxErrors 返回自启动以来的串口 TX 发送失败累计次数。
func (h *Hub) TxErrors() uint64 {
	return h.txErrors.Load()
}

func (h *Hub) nextCarSeq() uint8 {
	h.carMu.Lock()
	defer h.carMu.Unlock()
	if h.car == nil {
		return 0
	}
	return h.car.NextSeq()
}

// sendCarFrame 无条件向串口写帧（仅用于最高优先急停 / 安全撤防 / 退出停车），并统计 TX 错误。
func (h *Hub) sendCarFrame(f protocol.Frame) error {
	h.carMu.Lock()
	defer h.carMu.Unlock()
	if h.car == nil {
		return nil
	}
	if err := h.car.Send(f); err != nil {
		h.txErrors.Add(1)
		return err
	}
	return nil
}

// sendControlledFrame 是全部受控串口写入（PC 驾驶/舵机写帧、视觉驱动帧、退权三帧）的唯一原子栅栏：
// 严格按 carMu -> ownerMu.RLock 锁序校验 (owner, ownerGen) 与预期令牌完全一致后才落盘串口，
// 彻底根除 PC/Vision 并发写帧与迟到退权帧乱序覆盖竞态，并累计 TX 错误。
func (h *Hub) sendControlledFrame(expectedOwner relay.Owner, expectedGen uint64, f protocol.Frame) bool {
	h.carMu.Lock()
	defer h.carMu.Unlock()
	h.ownerMu.RLock()
	ok := h.owner == expectedOwner && h.ownerGen == expectedGen
	h.ownerMu.RUnlock()
	if !ok {
		return false
	}
	if h.car == nil {
		return true
	}
	if err := h.car.Send(f); err != nil {
		h.txErrors.Add(1)
	}
	return true
}

// TelemetrySnapshot 返回新鲜的 STM32 Protocol v2 遥测值拷贝；超时或未收到返回 nil。
func (h *Hub) TelemetrySnapshot() *protocol.Telemetry {
	h.stm32Mu.RLock()
	defer h.stm32Mu.RUnlock()
	if !h.hasSTM32Tel || time.Since(h.stm32TelAt) > telemetryStaleTTL {
		return nil
	}
	cp := h.stm32Tel
	return &cp
}

func (h *Hub) serialRxLoop(ctx context.Context) error {
	var encBuf [protocol.MAX_FRAME]byte
	consecErr := 0
	for ctx.Err() == nil {
		if h.car == nil {
			select {
			case <-ctx.Done():
				return nil
			case <-time.After(50 * time.Millisecond):
			}
			continue
		}
		fr, ok, err := h.car.Poll(20 * time.Millisecond)
		if err != nil {
			consecErr++
			if consecErr >= maxSerialConsecError {
				h.dropVisionToPC(h.OwnerGen(), false)
				return fmt.Errorf("agent: stm32 serial failed %d consecutive times: %w", consecErr, err)
			}
			select {
			case <-ctx.Done():
				return nil
			case <-time.After(20 * time.Millisecond):
			}
			continue
		}
		consecErr = 0
		if !ok {
			continue
		}
		if tel, ok := protocol.DecodeTelemetry(fr); ok {
			h.stm32Mu.Lock()
			h.stm32Tel = tel
			h.stm32TelAt = time.Now()
			h.hasSTM32Tel = true
			h.stm32Mu.Unlock()
		}
		if h.udpConn != nil {
			if n := protocol.Encode(fr, encBuf[:]); n > 0 {
				h.broadcastToSubscribers(relay.ChanProtoRx, encBuf[:n], false, nil)
			}
		}
	}
	return nil
}
