package follow

import (
	"math"
	"reflect"
	"testing"
	"time"
)

func TestOneEuroSuppressesStaticJitter(t *testing.T) {
	var bf boxOneEuro
	const frameW, frameH = 640.0, 480.0
	const dt = 1.0 / 30.0 // 30 fps

	// 目标实际静止在中心 (cx=320, cy=240, w=100, h=180)，
	// 但检测器逐帧在 X 方向正负抖动 ±12px、框高正负抖动 ±18px。
	var maxCXDev, maxHDev float64
	for i := 0; i < 60; i++ {
		sign := 1.0
		if i%2 == 1 {
			sign = -1.0
		}
		raw := Box{
			X:     320 + sign*12 - 50,
			Y:     240 - (180+sign*18)/2,
			W:     100,
			H:     180 + sign*18,
			Score: 0.9,
		}
		fb := bf.filter(raw, dt, frameW, frameH, 1.2, 5.0, 1.0)
		// 跳过前 10 帧收敛期，评估稳态剩余抖动幅度
		if i >= 10 {
			cx := fb.X + fb.W/2
			if d := math.Abs(cx - 320); d > maxCXDev {
				maxCXDev = d
			}
			if d := math.Abs(fb.H - 180); d > maxHDev {
				maxHDev = d
			}
		}
	}
	// 静止高频正负抖动应被衰减 65% 以上（12px -> <4.2px，18px -> <6.3px）
	if maxCXDev >= 4.2 {
		t.Fatalf("One-Euro static cx jitter too high: %.2fpx (raw 12px)", maxCXDev)
	}
	if maxHDev >= 6.3 {
		t.Fatalf("One-Euro static height jitter too high: %.2fpx (raw 18px)", maxHDev)
	}
}

func TestOneEuroFastMotionHasLessLagThanFixedLPF(t *testing.T) {
	var adaptive, fixed oneEuro1D
	const dt = 1.0 / 20.0 // 20 fps

	// 目标前 10 帧静止在 0.2，随后以 0.6 frame/s 匀速向右快速移动
	var adaptErr, fixedErr float64
	x := 0.2
	for i := 0; i < 25; i++ {
		if i >= 10 {
			x += 0.6 * dt
		}
		ya := adaptive.filter(x, dt, 1.2, 5.0, 1.0)
		yf := fixed.filter(x, dt, 1.2, 0.0, 1.0) // beta=0 退化为固定低通
		if i == 24 {
			adaptErr = math.Abs(x - ya)
			fixedErr = math.Abs(x - yf)
		}
	}
	if adaptErr >= fixedErr*0.6 {
		t.Fatalf("adaptive One-Euro lag (%.4f) should be significantly smaller than fixed LPF (%.4f)", adaptErr, fixedErr)
	}
}

func TestOneEuroResolutionIndependent(t *testing.T) {
	var bfSmall, bfLarge boxOneEuro
	const dt = 1.0 / 20.0
	steps := []float64{0.30, 0.32, 0.31, 0.40, 0.50}
	for _, cxNorm := range steps {
		b1 := Box{X: cxNorm*640 - 32, Y: 100, W: 64, H: 144, Score: 0.9}
		b2 := Box{X: cxNorm*1280 - 64, Y: 200, W: 128, H: 288, Score: 0.9}
		f1 := bfSmall.filter(b1, dt, 640, 480, 1.2, 5.0, 1.0)
		f2 := bfLarge.filter(b2, dt, 1280, 960, 1.2, 5.0, 1.0)
		cx1 := (f1.X + f1.W/2) / 640
		cx2 := (f2.X + f2.W/2) / 1280
		if math.Abs(cx1-cx2) > 1e-6 {
			t.Fatalf("resolution mismatch: 640->%.6f vs 1280->%.6f", cx1, cx2)
		}
	}
}

func TestDeadzoneHysteresisEliminatesBoundaryChatter(t *testing.T) {
	var h deadzoneHysteresis
	const dz = 0.06
	const ratio = 0.5 // 内门槛 0.03，外门槛 0.06

	// 1. 初始静止：0.055 < 0.06，保持 0
	if got := h.apply(0.055, dz, ratio); got != 0 {
		t.Fatalf("below enter threshold got %v, want 0", got)
	}
	// 2. 越过 0.06：激活转向
	if got := h.apply(0.065, dz, ratio); got != 0.065 {
		t.Fatalf("above enter threshold got %v, want 0.065", got)
	}
	// 3. 在 0.050 ~ 0.065 之间来回微抖：因仍 > 0.03 内门槛，始终保持激活，不再“0 ↔ 非 0”抽搐
	for _, e := range []float64{0.055, 0.048, 0.058, 0.040} {
		if got := h.apply(e, dz, ratio); got != e {
			t.Fatalf("inside hysteresis band (e=%v) chattered to %v", e, got)
		}
	}
	// 4. 真正回到内门槛 <= 0.03 以内：干净归零
	if got := h.apply(0.029, dz, ratio); got != 0 {
		t.Fatalf("below exit threshold got %v, want 0", got)
	}
	// 5. 归零后再次小幅晃到 0.05：因未超外门槛 0.06，保持 0
	if got := h.apply(0.050, dz, ratio); got != 0 {
		t.Fatalf("after exit got %v, want 0", got)
	}
}

func TestThrottleSlewRampsSmoothlyAndStopsImmediately(t *testing.T) {
	p := DefaultParams(640, 480)
	tr := NewTracker(p)
	t0 := time.Unix(0, 0)

	// 先经历一拍 IDLE（空帧），建立当前油门为 0 的初始态
	tr.Update(t0, nil)

	// 100ms 后远处出现目标（原始期望油门为 45）：按 65/s 限幅，100ms 内最多爬到 ~7，不会瞬间飙到 45
	farBox := Box{X: 300, Y: 100, W: 40, H: 0.18 * 480, Score: 0.9}
	cmd1 := tr.Update(t0.Add(100*time.Millisecond), []Box{farBox})
	if cmd1.Throttle <= 0 || cmd1.Throttle > 8 {
		t.Fatalf("first ramp frame throttle = %d, want smooth ramp in [1..8]", cmd1.Throttle)
	}

	// 连续运行 1 秒后应平稳爬升到满油门 45
	var cmdSteady Command
	for i := 2; i <= 12; i++ {
		cmdSteady = tr.Update(t0.Add(time.Duration(i*100)*time.Millisecond), []Box{farBox})
	}
	if cmdSteady.Throttle != p.MaxThrottle {
		t.Fatalf("after ramp throttle = %d, want %d", cmdSteady.Throttle, p.MaxThrottle)
	}

	// 安全测试：目标突然靠近至 <1m（期望油门 0），必须 1 帧立即刹停为 0（绕过斜率限幅）
	nearBox := Box{X: 120, Y: 0, W: 400, H: 480, Score: 0.9}
	// 关闭 One-Euro 滤波以测试纯斜率限幅对 0 目标的瞬时急停特性
	pNoBoxFilt := p
	pNoBoxFilt.BoxFilterMinCutoff = 0
	trStop := NewTracker(pNoBoxFilt)
	trStop.Update(t0, []Box{farBox}) // 建立满油门 45
	cmdStop := trStop.Update(t0.Add(50*time.Millisecond), []Box{nearBox})
	if cmdStop.Throttle != 0 {
		t.Fatalf("emergency near-stop must drop to 0 immediately, got %d", cmdStop.Throttle)
	}
}

func TestTrackerSmoothingReducesRealWorldCommandJitter(t *testing.T) {
	// 对比同一段带框抖动序列在“默认三层滤波”与“关闭三层滤波”下的油门/转向总跳变量
	pFilt := DefaultParams(640, 480)
	pRaw := DefaultParams(640, 480)
	pRaw.BoxFilterMinCutoff = 0
	pRaw.DeadzoneHysteresis = 0
	pRaw.ThrottleMaxAccelPerSec = 0
	pRaw.ThrottleMaxDecelPerSec = 0

	trFilt := NewTracker(pFilt)
	trRaw := NewTracker(pRaw)
	t0 := time.Unix(0, 0)

	var prevFilt, prevRaw Command
	var jitterFilt, jitterRaw int
	for i := 0; i < 40; i++ {
		ts := t0.Add(time.Duration(i*50) * time.Millisecond) // 20 fps
		sign := 1.0
		if i%2 == 1 {
			sign = -1.0
		}
		// 人站在死区边缘附近且框高逐帧 ±20px 抖动
		h := 160 + sign*20
		cx := 320 + 20 + sign*8 // 约在 err=+0.0625 死区边缘反复抖动
		b := Box{X: cx - 35, Y: 240 - h/2, W: 70, H: h, Score: 0.85}

		cf, decF := trFilt.UpdateDebug(ts, []Box{b})
		cr := trRaw.Update(ts, []Box{b})
		if i == 0 && !reflect.DeepEqual(decF.RawSelected, b) {
			t.Fatalf("RawSelected mismatch: got %+v want %+v", decF.RawSelected, b)
		}
		if i >= 10 {
			jitterFilt += absInt(int(cf.Throttle)-int(prevFilt.Throttle)) + absInt(int(cf.Turn)-int(prevFilt.Turn))
			jitterRaw += absInt(int(cr.Throttle)-int(prevRaw.Throttle)) + absInt(int(cr.Turn)-int(prevRaw.Turn))
		}
		prevFilt = cf
		prevRaw = cr
	}
	if jitterRaw == 0 || jitterFilt*2 >= jitterRaw {
		t.Fatalf("expected >=50%% command jitter reduction: filtered=%d raw=%d", jitterFilt, jitterRaw)
	}
}

func absInt(x int) int {
	if x < 0 {
		return -x
	}
	return x
}

func TestStallOver500msDoesNotBypassSlewLimiter(t *testing.T) {
	p := DefaultParams(640, 480)
	tr := NewTracker(p)
	t0 := time.Unix(0, 0)
	farBox := Box{X: 300, Y: 100, W: 40, H: 0.18 * 480, Score: 0.9}

	tr.Update(t0, []Box{farBox})
	// 推理卡顿 550ms 后恢复：先触发 timedOut -> resetToZero()，再经斜率限幅（dt 夹紧到 0.5s，35*0.5=17.5 < 25），不得直接飙满 25
	cmd := tr.Update(t0.Add(550*time.Millisecond), []Box{farBox})
	if cmd.Throttle >= p.MaxThrottle {
		t.Fatalf("post-stall throttle bypassed slew limiter: got %d (MaxThrottle=%d)", cmd.Throttle, p.MaxThrottle)
	}
}

func TestNaNBoxAndBackwardTimestampSafe(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	tr := NewTracker(p)
	t0 := time.Unix(100, 0)
	validBox := Box{X: 300, Y: 100, W: 60, H: 120, Score: 0.9}

	tr.Update(t0, []Box{validBox})
	nanBox := Box{X: math.NaN(), Y: 100, W: 60, H: 120, Score: 0.95}
	cmd := tr.Update(t0.Add(50*time.Millisecond), []Box{nanBox})
	if math.IsNaN(tr.pitch.angleF) || math.IsNaN(tr.yaw.angleF) || cmd.Pitch < p.MinPitch || cmd.Pitch > p.MaxPitch {
		t.Fatalf("NaN box poisoned tracker: pitchF=%v yawF=%v cmd=%+v", tr.pitch.angleF, tr.yaw.angleF, cmd)
	}

	// 时间戳回跳（早于 lastSeen）+ 丢目标：不得锁死在 HOLD 重放旧油门，必须立即归零
	cmdBack := tr.Update(t0.Add(-200*time.Millisecond), nil)
	if cmdBack.Throttle != 0 || cmdBack.Turn != 0 {
		t.Fatalf("backward timestamp replayed stale drive: %+v", cmdBack)
	}
}
