package vehicle

import (
	"context"
	"fmt"
	"time"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/vision/capture"
	"github.com/zombie-k/tinygo/vision/follow"
)

// LinkBroken 在遥测已经离开可驾驶状态时返回真。
func LinkBroken(t protocol.Telemetry) bool {
	if t.Mode != link.MODE_LINK {
		return true
	}
	if t.Flags&0x01 == 0 { // bit0 armed
		return true
	}
	if t.Flags&0x80 != 0 { // bit7 failsafe
		return true
	}
	return false
}

// RunLink 独占串口读写。先用 Request 走完启动三帧，立刻开始 100ms DRIVE 续命，
// 之后视觉线程仅通过 Slot[follow.Command] 写入最新指令，由本协程按节拍发送驾驶与云台帧。
func RunLink(ctx context.Context, conn *link.Conn, latest *capture.Slot[follow.Command]) error {
	if err := enterLink(ctx, conn); err != nil {
		_ = sendStop(conn)
		return err
	}
	return hold(ctx, conn, latest, nil)
}

// RunBench 不打开相机、不加载模型。进 Link 并武装后，按 100ms 连发四段（停/直行/右转/左转）各约 1 秒。
func RunBench(ctx context.Context, conn *link.Conn) error {
	if err := enterLink(ctx, conn); err != nil {
		_ = sendStop(conn)
		return err
	}
	phases := []follow.Command{
		{Throttle: 0, Turn: 0},
		{Throttle: 20, Turn: 0},
		{Throttle: 20, Turn: 40},
		{Throttle: 20, Turn: -40},
	}
	return hold(ctx, conn, nil, phases)
}

func enterLink(ctx context.Context, conn *link.Conn) error {
	for _, f := range StartupFrames(conn.NextSeq) {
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
	conn.DiscardPending()
	return nil
}

// TelemetrySilenceTimeout 是收到首帧遥测后允许的最大遥测静默时长；
// 超过此时间无遥测即触发链路故障并发送停机序列。
const TelemetrySilenceTimeout = 1500 * time.Millisecond

func hold(ctx context.Context, conn *link.Conn, latest *capture.Slot[follow.Command], phases []follow.Command) error {
	var prev follow.Command
	var lastDrive, lastPing, lastGimbal time.Time
	var lastTelAt time.Time
	var lastSonarLog uint16 = 0xFFFF
	grace := time.Now().Add(400 * time.Millisecond)

	send := func(cmd follow.Command) error {
		now := time.Now()
		before := prev
		sinceDrive := now.Sub(lastDrive)
		if lastDrive.IsZero() {
			sinceDrive = DrivePeriod
		}
		if ShouldSendDrive(before, cmd, sinceDrive) {
			if err := conn.Send(link.DriveFrame(conn.NextSeq(), cmd.Throttle, cmd.Turn)); err != nil {
				return err
			}
			lastDrive = now
		}

		sinceGimbal := now.Sub(lastGimbal)
		if lastGimbal.IsZero() {
			sinceGimbal = DrivePeriod
		}
		if ShouldSendGimbal(before, cmd, sinceGimbal) {
			var (
				f   protocol.Frame
				err error
			)
			if cmd.YawSet {
				pitch := cmd.Pitch
				if !cmd.PitchSet {
					pitch = 90
				}
				f, err = GimbalFrame(conn.NextSeq(), pitch, cmd.Yaw)
			} else {
				f, err = PitchFrame(conn.NextSeq(), cmd.Pitch)
			}
			if err != nil {
				return err
			}
			if err := conn.Send(f); err != nil {
				return err
			}
			lastGimbal = now
		}

		prev = cmd
		if lastPing.IsZero() || ShouldSendPing(now.Sub(lastPing)) {
			if err := conn.Send(link.PingFrame(conn.NextSeq())); err != nil {
				return err
			}
			lastPing = now
		}
		if err := drain(conn, grace, &lastTelAt, &lastSonarLog); err != nil {
			return err
		}
		if !lastTelAt.IsZero() && time.Since(lastTelAt) > TelemetrySilenceTimeout {
			return fmt.Errorf("telemetry silent for >%v", TelemetrySilenceTimeout)
		}
		return nil
	}
	fail := func(err error) error {
		_ = sendStop(conn)
		return err
	}
	ticker := time.NewTicker(10 * time.Millisecond)
	defer ticker.Stop()

	if len(phases) == 0 {
		for {
			select {
			case <-ctx.Done():
				_ = sendStop(conn)
				return ctx.Err()
			case <-ticker.C:
			}
			var cmd follow.Command
			if latest != nil {
				cmd, _ = latest.Load()
			}
			if err := send(cmd); err != nil {
				return fail(err)
			}
		}
	}
	for _, cmd := range phases {
		fmt.Printf("bench throttle=%d turn=%d\n", cmd.Throttle, cmd.Turn)
		deadline := time.Now().Add(time.Second)
		for time.Now().Before(deadline) {
			select {
			case <-ctx.Done():
				return fail(ctx.Err())
			case <-ticker.C:
			}
			if err := send(cmd); err != nil {
				return fail(err)
			}
		}
	}
	return sendStop(conn)
}

func drain(conn *link.Conn, grace time.Time, lastTelAt *time.Time, lastSonarLog *uint16) error {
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
			if err := telemetryFault(t, grace); err != nil {
				return err
			}
		}
	}
	return nil
}

func telemetryFault(t protocol.Telemetry, grace time.Time) error {
	if !LinkBroken(t) || time.Now().Before(grace) {
		return nil
	}
	return fmt.Errorf("link dropped mode=%d flags=0x%02X", t.Mode, t.Flags)
}

func sendStop(conn *link.Conn) error {
	var first error
	for _, f := range StopFrames(conn.NextSeq) {
		if err := conn.Send(f); err != nil && first == nil {
			first = err
		}
	}
	return first
}
