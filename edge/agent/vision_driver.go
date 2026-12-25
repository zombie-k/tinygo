package main

import (
	"context"
	"sync"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/relay"
	"github.com/zombie-k/tinygo/vision/follow"
)

// Run 启动中枢全部后台协程直到 ctx 取消或串口出现持续不可恢复错误。
func (h *Hub) Run(ctx context.Context) error {
	runCtx, cancelRun := context.WithCancel(ctx)
	defer cancelRun()

	var fatalErrMu sync.Mutex
	var fatalErr error
	setFatal := func(err error) {
		if err == nil {
			return
		}
		fatalErrMu.Lock()
		if fatalErr == nil {
			fatalErr = err
		}
		fatalErrMu.Unlock()
		cancelRun()
	}

	var wg sync.WaitGroup
	wg.Add(1)
	go func() {
		defer wg.Done()
		if err := h.serialRxLoop(runCtx); err != nil {
			setFatal(err)
		}
	}()

	if h.vision != nil {
		wg.Add(1)
		go func() {
			defer wg.Done()
			h.visionDriveLoop(runCtx)
		}()
	}

	if h.udpConn != nil {
		wg.Add(2)
		go func() {
			defer wg.Done()
			h.udpRxLoop(runCtx)
		}()
		go func() {
			defer wg.Done()
			h.mediaTxLoop(runCtx)
		}()
	}

	<-runCtx.Done()
	if h.udpConn != nil {
		_ = h.udpConn.Close()
	}
	wg.Wait()

	if h.car != nil && fatalErr == nil && h.Owner() == relay.OwnerVision {
		frames := protocol.OffboardStopFrames(h.nextCarSeq)
		for i, f := range frames {
			_ = h.sendCarFrame(f)
			if i+1 < len(frames) {
				time.Sleep(15 * time.Millisecond)
			}
		}
	}
	return fatalErr
}

// visionDriveLoop 以 100Hz 节拍协同 LinkSched 执行视觉下发、遥测健康看护与异步有序退权三帧。
func (h *Hub) visionDriveLoop(ctx context.Context) {
	ticker := time.NewTicker(10 * time.Millisecond)
	defer ticker.Stop()

	var sched follow.LinkSched
	var startupAt time.Time

	for {
		select {
		case <-ctx.Done():
			return
		case <-h.releaseNotify:
		case <-ticker.C:
		}

		h.ownerMu.Lock()
		if h.pendingRelease {
			relGen := h.releaseGen
			h.pendingRelease = false
			h.ownerMu.Unlock()
			h.releaseOffboardToRC(ctx, relGen)
			continue
		}
		if h.owner != relay.OwnerVision {
			h.ownerMu.Unlock()
			continue
		}
		gen := h.ownerGen
		ready := h.visionLinkReady
		if !ready {
			h.visionLinkReady = true
		}
		h.ownerMu.Unlock()

		if !ready {
			aborted := false
			for _, f := range protocol.OffboardStartupFrames(h.nextCarSeq) {
				if !h.sendControlledFrame(relay.OwnerVision, gen, f) {
					aborted = true
					break
				}
				select {
				case <-ctx.Done():
					return
				case <-time.After(15 * time.Millisecond):
				}
			}
			if !aborted && !h.sendControlledFrame(relay.OwnerVision, gen, protocol.TelemetryEnableFrame(h.nextCarSeq(), true)) {
				aborted = true
			}
			if aborted {
				h.ownerMu.Lock()
				if h.ownerGen == gen {
					h.visionLinkReady = false
				}
				h.ownerMu.Unlock()
				continue
			}
			sched.Reset()
			startupAt = time.Now()
		}

		now := time.Now()
		if !startupAt.IsZero() && now.Sub(startupAt) >= visionStartupGrace {
			h.stm32Mu.RLock()
			hasTel := h.hasSTM32Tel
			tel := h.stm32Tel
			telAt := h.stm32TelAt
			h.stm32Mu.RUnlock()
			telStale := !hasTel || now.Sub(telAt) > telemetryStaleTTL
			if telStale || !tel.OffboardHealthy() {
				h.dropVisionToPC(gen, telStale)
				continue
			}
		}

		stamped, ok := h.visionCmdSlot.Load()
		var cmd follow.Command
		if ok && stamped.gen == gen && !stamped.at.IsZero() && now.Sub(stamped.at) <= visionCmdStaleTTL {
			cmd = stamped.cmd
		}
		sendDrive, sendGimbal, sendPing := sched.Step(now, cmd)
		if sendDrive {
			if !h.sendControlledFrame(relay.OwnerVision, gen, protocol.DriveFrame(h.nextCarSeq(), cmd.Throttle, cmd.Turn)) {
				continue
			}
		}
		if sendGimbal {
			pitch, yaw, dual := cmd.GimbalAngles()
			if !dual {
				yaw = 90
			}
			if !h.sendControlledFrame(relay.OwnerVision, gen, protocol.GimbalFrame(h.nextCarSeq(), pitch, yaw)) {
				continue
			}
		}
		if sendPing {
			if !h.sendControlledFrame(relay.OwnerVision, gen, protocol.PingFrame(h.nextCarSeq())) {
				continue
			}
		}
	}
}
