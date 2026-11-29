package follow

import (
	"context"
	"fmt"
	"time"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// LinkBroken 在遥测已经离开可驾驶状态时返回真。
// 只发 PING、停发 DRIVE 时，操作员会以为链路还在；固件超过 500ms 会解除武装
// 并回到手动。这里只要看见 mode 不是 Link、未武装，或 failsafe 锁存，就停发
// 非零油门。没收到遥测不算断开：遥测是 100ms 一帧的事件，空窗不代表失联。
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

// RunLink 独占这条串口的读和写。先用 Request 走完启动三帧，立刻开始 100ms
// 的 DRIVE，然后调用方才去加载模型和摄像头。视觉循环只往 Slot 里 Store，
// 不调用 Send。稳态驾驶用 Send，不等响应，避免把周期拖过 500ms。
func RunLink(ctx context.Context, conn *link.Conn, latest *Slot[Command]) error {
	if err := enterLink(ctx, conn); err != nil {
		_ = sendStop(conn)
		return err
	}
	return hold(ctx, conn, latest, nil)
}

// RunBench 不打开相机、不加载模型。进 Link 并武装后，按 100ms 连发四段，
// 每段约 1 秒：停、直行、右转、左转。油门 20 低于跟随封顶 25。水平舵机
// 由固件锁在中位，这里不发俯仰，避免架空看轮子时云台一起动。
func RunBench(ctx context.Context, conn *link.Conn) error {
	if err := enterLink(ctx, conn); err != nil {
		_ = sendStop(conn)
		return err
	}
	phases := []Command{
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
	// 三帧都已 OK。队列里剩下的是进 Link 之前的遥测，mode 仍是 0。
	conn.DiscardPending()
	return nil
}

// hold 在 phases 为空时一直读 Slot；否则每段跑约 1 秒后走停机序列。
func hold(ctx context.Context, conn *link.Conn, latest *Slot[Command], phases []Command) error {
	var prev Command
	var lastDrive, lastPing, lastPitch time.Time
	// 武装应答之后，串口缓冲里还可能有一两帧旧遥测。这段时间内 mode=0 不算掉线。
	grace := time.Now().Add(400 * time.Millisecond)
	send := func(cmd Command) error {
		now := time.Now()
		before := prev
		sinceDrive := now.Sub(lastDrive)
		if lastDrive.IsZero() {
			sinceDrive = DrivePeriod
		}
		// 先和上一拍比完再更新 prev。驾驶帧和俯仰帧是两条命令，
		// 不能因为刚发出 DRIVE 就把“俯仰也没变”当成事实。
		if ShouldSendDrive(before, cmd, sinceDrive) {
			if err := conn.Send(link.DriveFrame(conn.NextSeq(), cmd.Throttle, cmd.Turn)); err != nil {
				return err
			}
			lastDrive = now
		}
		sincePitch := now.Sub(lastPitch)
		if lastPitch.IsZero() {
			sincePitch = DrivePeriod
		}
		if ShouldSendPitch(before, cmd, sincePitch) {
			f, err := PitchFrame(conn.NextSeq(), cmd.Pitch)
			if err != nil {
				return err
			}
			if err := conn.Send(f); err != nil {
				return err
			}
			lastPitch = now
		}
		prev = cmd
		if lastPing.IsZero() || ShouldSendPing(now.Sub(lastPing)) {
			if err := conn.Send(link.PingFrame(conn.NextSeq())); err != nil {
				return err
			}
			lastPing = now
		}
		return drain(conn, grace)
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
			var cmd Command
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

func drain(conn *link.Conn, grace time.Time) error {
	for i := 0; i < 8; i++ {
		f, ok, err := conn.Poll(5 * time.Millisecond)
		if err != nil {
			return err
		}
		if !ok {
			return nil
		}
		if f.Type == protocol.TYPE_EVT && f.Cmd == protocol.CMD_EVT_TELEMETRY {
			t, ok := protocol.DecodeTelemetry(f)
			if !ok {
				continue
			}
			if t.DistanceMM != 0xFFFF {
				fmt.Printf("sonar %dmm\n", t.DistanceMM)
			}
			if err := telemetryFault(t, grace); err != nil {
				return err
			}
		}
	}
	return nil
}

// telemetryFault 在链路已经离开可驾驶状态时返回错误。
// grace 之前的 mode=0 是武装前的旧遥测，丢掉，不停车。
func telemetryFault(t protocol.Telemetry, grace time.Time) error {
	if !LinkBroken(t) || time.Now().Before(grace) {
		return nil
	}
	return fmt.Errorf("link dropped mode=%d flags=0x%02X", t.Mode, t.Flags)
}

// sendStop 按停机顺序尽力写出。某一帧失败不中断后面的帧，最后把第一个错误返回。
// 写不出去时，固件仍会在最后一帧驾驶之后超过 500ms 自己停车。
func sendStop(conn *link.Conn) error {
	var first error
	for _, f := range StopFrames(conn.NextSeq) {
		if err := conn.Send(f); err != nil && first == nil {
			first = err
		}
	}
	return first
}
