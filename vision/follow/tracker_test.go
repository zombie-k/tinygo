package follow

import (
	"encoding/json"
	"math"
	"testing"
	"time"
)

func TestDefaultsAlignedWith75DegAndConfigurableVFOV(t *testing.T) {
	p := DefaultParams(640, 480)
	if p.ForwardPitch != 75 {
		t.Fatalf("DefaultParams.ForwardPitch = %d, want 75", p.ForwardPitch)
	}
	if p.GesturePauseEnabled {
		t.Fatal("GesturePauseEnabled should default to false")
	}
	fp := DefaultFaceParams(640, 480)
	if fp.ForwardPitch != 75 || fp.VFOVDeg != p.VFOVDeg {
		t.Fatalf("DefaultFaceParams drift: ForwardPitch=%d VFOVDeg=%v", fp.ForwardPitch, fp.VFOVDeg)
	}
	// 验证 Params 直接 JSON patch 生效（支撑 simstep 删除 paramOverride）
	if err := json.Unmarshal([]byte(`{"vfov_deg":62.0,"max_throttle":30}`), &fp); err != nil {
		t.Fatal(err)
	}
	if fp.VFOVDeg != 62.0 || fp.MaxThrottle != 30 || fp.ForwardPitch != 75 {
		t.Fatalf("JSON patch unexpected: %+v", fp)
	}
}

func TestHoldKeepsSonarScaleAndProtectsAKFloor(t *testing.T) {
	p := DefaultParams(640, 480)
	p.MinMoveThrottle = 18
	p.MaxThrottle = 45
	p.ThrottleMaxAccelPerSec = 0 // 关闭斜率方便精确检验
	tr := NewTracker(p)
	tr.SetPitch(90) // 水平视角跳过三角俯仰核对，隔离测试超声减速与 AK 地板保护

	t0 := time.Unix(100, 0)
	farBox := Box{X: 280, Y: 180, W: 80, H: 120, Score: 0.9} // 远距，期望满油门 45
	fbAKSlow := SensorFeedback{
		Valid: true, SonarValid: true, SonarMM: 600, // 500..900mm 区间 sonarScale=0.25 -> 45*0.25=11 < 18
		SonarDegValid: true, SonarDeg: 90,
		SteerAckermann: true, HasSteerMode: true,
	}
	cmd, dec := tr.UpdateWithSensors(t0, []Box{farBox}, fbAKSlow)
	if dec.State != "TRACK" || cmd.Throttle != p.MinMoveThrottle {
		t.Fatalf("AK sonar slow breached floor: state=%s thr=%d want=%d", dec.State, cmd.Throttle, p.MinMoveThrottle)
	}

	// 再测 AR 模式下 sonarScale=0.25 可以正常降到 11（不强制 AK 地板）
	trAR := NewTracker(p)
	trAR.SetPitch(90)
	fbARClear := SensorFeedback{Valid: true, SonarValid: true, SonarMM: 1200, SonarDegValid: true, SonarDeg: 90, SteerAckermann: false, HasSteerMode: true}
	cmdClear, _ := trAR.UpdateWithSensors(t0, []Box{farBox}, fbARClear)
	if cmdClear.Throttle != 45 {
		t.Fatalf("expected full throttle 45, got %d", cmdClear.Throttle)
	}
	// 丢目标进入 HOLD（+100ms < 500ms）且超声靠近到 600mm -> HOLD 必须保留 sonarScale 减速！
	fbARSlow := fbARClear
	fbARSlow.SonarMM = 600
	cmdHold, decHold := trAR.UpdateWithSensors(t0.Add(100*time.Millisecond), nil, fbARSlow)
	if decHold.State != "HOLD" {
		t.Fatalf("expected HOLD, got %s", decHold.State)
	}
	if cmdHold.Throttle >= cmdClear.Throttle || cmdHold.Throttle <= 0 {
		t.Fatalf("HOLD dropped sonarScale deceleration: got thr=%d (was %d)", cmdHold.Throttle, cmdClear.Throttle)
	}
}

func TestUnifiedDeadzoneEliminatesHUDControlSplit(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackGimbal)
	p.Deadzone = 0.06
	p.GimbalDeadzone = 0.10
	tr := NewTracker(p)

	// 偏移 rawErr = +0.08（介于 Deadzone=0.06 与 GimbalDeadzone=0.10 之间）
	// 统一单轴单迟滞死区后，HUD 报告的 dec.HorizErr 必须与云台控制一致为 0。
	cx := 320.0 + 0.08*320.0
	b := Box{X: cx - 40, Y: 160, W: 80, H: 160, Score: 0.9}
	_, dec := tr.UpdateDebug(time.Unix(200, 0), []Box{b})
	if dec.HorizErr != 0 || dec.YawMoved {
		t.Fatalf("HUD/control deadzone split: horizErr=%v yawMoved=%v", dec.HorizErr, dec.YawMoved)
	}
}

func TestKeypointUpperTorsoAiming(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackGimbal)
	p.BoxFilterMinCutoff = 0 // 关滤波直观验证瞄准点
	p.GimbalDeadzone = 0.02
	p.Deadzone = 0.02
	p.VertDeadzone = 0.02

	// 构造一个整体偏下（中心在 y=300 > 240），但双肩（上躯干）明显靠上（y=160 < 240）的 17 点人体框：
	// 若使用上躯干瞄准，vertErr 应为负（向上抬头），而非几何中心决定的正值！
	kps := make([]Keypoint, 17)
	kps[5] = Keypoint{X: 300, Y: 160, Conf: 0.95}  // 左肩
	kps[6] = Keypoint{X: 340, Y: 160, Conf: 0.95}  // 右肩
	kps[11] = Keypoint{X: 305, Y: 260, Conf: 0.95} // 左髋
	kps[12] = Keypoint{X: 335, Y: 260, Conf: 0.95} // 右髋
	b := Box{X: 260, Y: 140, W: 120, H: 320, Score: 0.92, Keypoints: kps}

	tr := NewTracker(p)
	cmd, dec := tr.UpdateDebug(time.Unix(300, 0), []Box{b})
	if dec.VertErr >= 0 {
		t.Fatalf("expected negative VertErr from upper-torso aiming, got %v", dec.VertErr)
	}
	if cmd.Pitch >= p.ForwardPitch {
		t.Fatalf("expected gimbal to pitch up (< %d), got %d", p.ForwardPitch, cmd.Pitch)
	}
}

func TestTableDrivenScanAndPausedBoundary(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	p.ScanInterval = 200 * time.Millisecond
	p.ScanDwell = 100 * time.Millisecond
	p.ScanDegPerSec = 120
	tr := NewTracker(p)

	t0 := time.Unix(400, 0)
	_, dec0 := tr.UpdateDebug(t0, nil)
	if dec0.State != "IDLE" {
		t.Fatalf("initial state = %s, want IDLE", dec0.State)
	}
	// 等待满 ScanInterval 后进入表驱动 SCAN
	var sawScan bool
	for i := 1; i <= 15; i++ {
		_, dec := tr.UpdateDebug(t0.Add(time.Duration(i)*50*time.Millisecond), nil)
		if dec.State == "SCAN" {
			sawScan = true
			break
		}
	}
	if !sawScan {
		t.Fatal("expected tracker to enter SCAN state")
	}

	// 置位 PAUSED 必须立即中止扫描并锁零底盘
	tr.SetPaused(true)
	cmdP, decP := tr.UpdateDebug(t0.Add(2*time.Second), nil)
	if decP.State != "PAUSED" || cmdP.Throttle != 0 || cmdP.Turn != 0 {
		t.Fatalf("PAUSED boundary violated: state=%s cmd=%+v", decP.State, cmdP)
	}
}

func TestLinkSchedAndGimbalAngles(t *testing.T) {
	var sched LinkSched
	t0 := time.Unix(500, 0)
	cmd := Command{Throttle: 20, Turn: 5, PitchSet: true, Pitch: 75, YawSet: true, Yaw: 90}
	d, g, p := sched.Step(t0, cmd)
	if !d || !g || !p {
		t.Fatalf("first step should emit all frames: d=%v g=%v p=%v", d, g, p)
	}
	d, g, p = sched.Step(t0.Add(20*time.Millisecond), cmd)
	if d || g || p {
		t.Fatalf("unchanged command within period should emit nothing: d=%v g=%v p=%v", d, g, p)
	}
	pitch, yaw, dual := (Command{YawSet: true, Yaw: 100}).GimbalAngles()
	if !dual || pitch != DefaultForwardPitchDeg || yaw != 100 {
		t.Fatalf("GimbalAngles = (%d, %d, %v), want (%d, 100, true)", pitch, yaw, dual, DefaultForwardPitchDeg)
	}
	if math.IsNaN((Decision{HorizErr: math.NaN()}).Sanitize().HorizErr) {
		t.Fatal("Decision.Sanitize failed to clean NaN")
	}
}
