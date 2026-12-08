//go:build ort

package main

import (
	"context"
	"fmt"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/transport"
	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/follow"
)

// telemetrySilenceTimeout 是收到首帧遥测后允许的最大遥测静默时长；
// 超过此时间无遥测即触发链路故障并发送停机序列。
const telemetrySilenceTimeout = 1500 * time.Millisecond

// runSerialLink 供 preview -port 独占直连串口读写：先用 Request 走完 Offboard 启动三帧，
// 随后按 100ms 节拍发送驾驶与云台帧，并持续监测遥测健康状态。
func runSerialLink(ctx context.Context, conn *transport.Conn, latest *capture.Slot[follow.Command]) error {
	if err := enterOffboard(ctx, conn); err != nil {
		_ = sendOffboardStop(conn)
		return err
	}
	var prev follow.Command
	var lastDrive, lastPing, lastGimbal time.Time
	var lastTelAt time.Time
	var lastSonarLog uint16 = 0xFFFF
	grace := time.Now().Add(400 * time.Millisecond)

	ticker := time.NewTicker(10 * time.Millisecond)
	defer ticker.Stop()

	for {
		select {
		case <-ctx.Done():
			_ = sendOffboardStop(conn)
			return ctx.Err()
		case <-ticker.C:
		}
		var cmd follow.Command
		if latest != nil {
			cmd, _ = latest.Load()
		}
		now := time.Now()
		before := prev

		sinceDrive := now.Sub(lastDrive)
		if lastDrive.IsZero() {
			sinceDrive = follow.DrivePeriod
		}
		if follow.ShouldSendDrive(before, cmd, sinceDrive) {
			if err := conn.Send(protocol.DriveFrame(conn.NextSeq(), cmd.Throttle, cmd.Turn)); err != nil {
				_ = sendOffboardStop(conn)
				return err
			}
			lastDrive = now
		}

		sinceGimbal := now.Sub(lastGimbal)
		if lastGimbal.IsZero() {
			sinceGimbal = follow.DrivePeriod
		}
		if follow.ShouldSendGimbal(before, cmd, sinceGimbal) {
			var f protocol.Frame
			if cmd.YawSet {
				pitch := cmd.Pitch
				if !cmd.PitchSet {
					pitch = 90
				}
				f = protocol.GimbalFrame(conn.NextSeq(), pitch, cmd.Yaw)
			} else {
				f = protocol.PitchFrame(conn.NextSeq(), cmd.Pitch)
			}
			if err := conn.Send(f); err != nil {
				_ = sendOffboardStop(conn)
				return err
			}
			lastGimbal = now
		}

		prev = cmd
		if lastPing.IsZero() || follow.ShouldSendPing(now.Sub(lastPing)) {
			if err := conn.Send(protocol.PingFrame(conn.NextSeq())); err != nil {
				_ = sendOffboardStop(conn)
				return err
			}
			lastPing = now
		}
		if err := drainTelemetry(conn, grace, &lastTelAt, &lastSonarLog); err != nil {
			_ = sendOffboardStop(conn)
			return err
		}
		if !lastTelAt.IsZero() && time.Since(lastTelAt) > telemetrySilenceTimeout {
			_ = sendOffboardStop(conn)
			return fmt.Errorf("telemetry silent for >%v", telemetrySilenceTimeout)
		}
	}
}

func enterOffboard(ctx context.Context, conn *transport.Conn) error {
	for _, f := range protocol.OffboardStartupFrames(conn.NextSeq) {
		if err := ctx.Err(); err != nil {
			return err
		}
		rsp, err := conn.Request(f)
		if err != nil {
			return err
		}
		if len(rsp.Payload) == 0 || rsp.Payload[0] != protocol.RESULT_OK {
			code := byte(0)
			if len(rsp.Payload) > 0 {
				code = rsp.Payload[0]
			}
			return fmt.Errorf("startup dev=0x%02X cmd=0x%02X result=%d", f.Dev, f.Cmd, code)
		}
	}
	if _, err := conn.Request(protocol.TelemetryEnableFrame(conn.NextSeq(), true)); err != nil {
		return fmt.Errorf("enable telemetry: %w", err)
	}
	conn.DiscardPending()
	return nil
}

func drainTelemetry(conn *transport.Conn, grace time.Time, lastTelAt *time.Time, lastSonarLog *uint16) error {
	for i := 0; i < 4; i++ {
		f, ok, err := conn.Poll(5 * time.Millisecond)
		if err != nil {
			return err
		}
		if !ok {
			return nil
		}
		if f.Type == protocol.TYPE_EVT && f.Dev == protocol.DEV_SYSTEM && f.Cmd == protocol.CMD_EVT_TELEMETRY {
			t, ok := protocol.DecodeTelemetry(f)
			if !ok {
				continue
			}
			if lastTelAt != nil {
				*lastTelAt = time.Now()
			}
			if t.DistanceMM != 0xFFFF && lastSonarLog != nil {
				diff := int(t.DistanceMM) - int(*lastSonarLog)
				if diff < 0 {
					diff = -diff
				}
				if *lastSonarLog == 0xFFFF || diff >= 50 || t.DistanceMM < 400 {
					fmt.Printf("sonar %dmm\n", t.DistanceMM)
					*lastSonarLog = t.DistanceMM
				}
			}
			if !t.OffboardHealthy() && !time.Now().Before(grace) {
				return fmt.Errorf("offboard dropped mode=%d flags=0x%02X", t.Mode, t.Flags)
			}
		}
	}
	return nil
}

func sendOffboardStop(conn *transport.Conn) error {
	var first error
	frames := protocol.OffboardStopFrames(conn.NextSeq)
	for i, f := range frames {
		if err := conn.Send(f); err != nil && first == nil {
			first = err
		}
		if i+1 < len(frames) {
			time.Sleep(15 * time.Millisecond)
		}
	}
	return first
}
