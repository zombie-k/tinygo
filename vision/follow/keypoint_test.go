package follow

import (
	"math"
	"testing"
	"time"
)

func makePoseBox(x, y, w, h, score, shoulderPx float64, handRaised bool) Box {
	cx := x + w/2
	headY := y + 0.12*h
	shoulderY := y + 0.25*h
	elbowY := y + 0.42*h
	wristY := y + 0.55*h
	if handRaised {
		elbowY = y + 0.18*h
		wristY = y + 0.04*h // 严格高于头部与肘部
	}
	kps := make([]Keypoint, 17)
	kps[0] = Keypoint{X: cx, Y: headY + 4, Conf: 0.9}                // 鼻尖
	kps[1] = Keypoint{X: cx - 6, Y: headY, Conf: 0.9}                // 左眼
	kps[2] = Keypoint{X: cx + 6, Y: headY, Conf: 0.9}                // 右眼
	kps[5] = Keypoint{X: cx - shoulderPx/2, Y: shoulderY, Conf: 0.9} // 左肩
	kps[6] = Keypoint{X: cx + shoulderPx/2, Y: shoulderY, Conf: 0.9} // 右肩
	kps[7] = Keypoint{X: cx - shoulderPx/2, Y: elbowY, Conf: 0.9}    // 左肘
	kps[8] = Keypoint{X: cx + shoulderPx/2, Y: y + 0.42*h, Conf: 0.9}
	kps[9] = Keypoint{X: cx - shoulderPx/2, Y: wristY, Conf: 0.9} // 左腕
	kps[10] = Keypoint{X: cx + shoulderPx/2, Y: y + 0.55*h, Conf: 0.9}
	return Box{X: x, Y: y, W: w, H: h, Score: score, Keypoints: kps}
}

func makeFace5Box(x, y, w, h, score, ipdPx, noseOffsetX float64) Box {
	cx := x + w/2
	eyeY := y + 0.38*h
	return Box{
		X: x, Y: y, W: w, H: h, Score: score,
		Keypoints: []Keypoint{
			{X: cx - ipdPx/2, Y: eyeY, Conf: score},
			{X: cx + ipdPx/2, Y: eyeY, Conf: score},
			{X: cx + noseOffsetX, Y: y + 0.56*h, Conf: score},
			{X: cx - ipdPx*0.4, Y: y + 0.74*h, Conf: score},
			{X: cx + ipdPx*0.4, Y: y + 0.74*h, Conf: score},
		},
	}
}

func TestKeypointDistanceFaceIPDAndSideFallback(t *testing.T) {
	p := DefaultFaceParams(640, 480)
	focal, ok := focalLengthPx(p)
	if !ok {
		t.Fatal("focalLengthPx failed")
	}
	// 1m 处正面人脸：IPD=63mm -> ipdPx = 63 * focal / 1000
	ipdPx := DefaultFaceIPDMM * focal / 1000.0
	// 戴帽子把脸框拉高到 260px（但真实脸高 220mm），瞳距估距仍准确回到 1000mm
	face := makeFace5Box(260, 100, ipdPx/0.45, 260, 0.92, ipdPx, 0)
	dist, equivH, ok := keypointDistanceMM(p, face)
	if !ok {
		t.Fatal("expected valid 5-point face IPD distance")
	}
	if math.Abs(dist-1000.0) > 1.0 {
		t.Fatalf("dist=%.2fmm, want 1000mm", dist)
	}
	wantEquiv := (220.0 * focal / 1000.0) / p.FrameH
	if math.Abs(equivH-wantEquiv) > 1e-4 {
		t.Fatalf("equivH=%.5f, want %.5f", equivH, wantEquiv)
	}

	// 严重侧脸（鼻尖明显偏出双眼外侧）回退到框高估距
	sideFace := makeFace5Box(260, 100, ipdPx/0.45, 160, 0.92, ipdPx, ipdPx*1.2)
	if _, _, ok := keypointDistanceMM(p, sideFace); ok {
		t.Fatal("expected side face to fall back (ok=false)")
	}
	// 过小瞳距 (<6px) 回退
	tinyFace := makeFace5Box(300, 200, 12, 18, 0.9, 5.0, 0)
	if _, _, ok := keypointDistanceMM(p, tinyFace); ok {
		t.Fatal("expected tiny IPD to fall back")
	}
}

func TestKeypointDistanceShoulderAndBottomClippedBrake(t *testing.T) {
	p := DefaultParams(640, 480)
	p.BoxFilterMinCutoff = 0
	p.ThrottleMaxAccelPerSec = 0
	focal, _ := focalLengthPx(p)

	// 1. 1.5m 半身裁切：物理距离制下 1.5m > StopDistMM(1150mm)，应产生正向油门（修复旧版 5.2m 停死 Bug）
	shPx15 := DefaultShoulderWidthMM * focal / 1500.0
	clipped15 := makePoseBox(200, 270, shPx15*1.15, 200, 0.92, shPx15, false)
	dist15, _, ok := keypointDistanceMM(p, clipped15)
	if !ok || math.Abs(dist15-1500.0) > 1.0 {
		t.Fatalf("shoulder dist=(%.1f, ok=%v), want 1500mm", dist15, ok)
	}
	cmd15, dec15 := NewTracker(p).UpdateDebug(time.Unix(100, 0), []Box{clipped15})
	if cmd15.Throttle <= 0 || math.Abs(dec15.BoxDistMM-1500.0) > 1.0 {
		t.Fatalf("1.5m pose want positive throttle & dist=1500mm, got th=%d dist=%.1f", cmd15.Throttle, dec15.BoxDistMM)
	}

	// 2. 近距 1.0m 半身裁切（<= StopDistMM 1150mm）：必须立即刹停 (Throttle == 0)。
	shPx10 := DefaultShoulderWidthMM * focal / 1000.0
	clipped10 := makePoseBox(160, 270, shPx10*1.10, 200, 0.92, shPx10, false)
	cmd10, dec10 := NewTracker(p).UpdateDebug(time.Unix(100, 0), []Box{clipped10})
	if cmd10.Throttle != 0 {
		t.Fatalf("expected brake (throttle=0) on 1.0m close clipped pose, got %d (dist=%.1fmm)", cmd10.Throttle, dec10.BoxDistMM)
	}
	if math.Abs(dec10.BoxDistMM-1000.0) > 1.0 {
		t.Fatalf("dec.BoxDistMM=%.1f, want 1000", dec10.BoxDistMM)
	}

	// 严重侧身（shPx < 0.14 * H）必须回退
	sideBody := makePoseBox(250, 100, 100, 300, 0.9, 30, false)
	if _, _, ok := keypointDistanceMM(p, sideBody); ok {
		t.Fatal("expected side-standing body to fall back")
	}
}

func TestGesturePauseStateMachineAndEdgeCases(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackCascade)
	p.GesturePauseEnabled = true // 显式开启举手暂停以验证状态机完整性
	p.BoxFilterMinCutoff = 0
	p.ThrottleMaxAccelPerSec = 0
	tr := NewTracker(p)
	t0 := time.Unix(1000, 0)

	// 远距偏右行人：正常跟踪应产生油门与云台右转
	normalFar := makePoseBox(380, 160, 80, 120, 0.92, 24, false)
	raisedFar := makePoseBox(380, 160, 80, 120, 0.92, 24, true)

	// 1. 首帧 seenDt==0 即使举手也不立刻切换 PAUSED
	cmd, dec := tr.UpdateDebug(t0, []Box{raisedFar})
	if dec.State == "PAUSED" || tr.Paused() {
		t.Fatalf("first frame must not immediately toggle PAUSED: state=%s", dec.State)
	}
	if cmd.Throttle <= 0 {
		t.Fatalf("expected positive throttle on far target, got %d", cmd.Throttle)
	}

	// 2. 连续举手 0.3s + 单帧手腕漏检 (0.1s < 0.2s) + 再举手 0.2s -> 满 0.5s 触发 PAUSED
	cur := t0
	for i := 0; i < 3; i++ {
		cur = cur.Add(100 * time.Millisecond)
		tr.UpdateDebug(cur, []Box{raisedFar})
	}
	if tr.Paused() {
		t.Fatal("should not pause before 0.5s hold")
	}
	// 单帧放下/漏检（0.1s < 0.2s），不应清零累计计时
	cur = cur.Add(100 * time.Millisecond)
	tr.UpdateDebug(cur, []Box{normalFar})
	for i := 0; i < 2; i++ {
		cur = cur.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateDebug(cur, []Box{raisedFar})
	}
	if !tr.Paused() || dec.State != "PAUSED" || cmd.Throttle != 0 || cmd.Turn != 0 {
		t.Fatalf("expected PAUSED with zero chassis after 0.5s hold, got paused=%v state=%s cmd=%+v", tr.Paused(), dec.State, cmd)
	}

	// 3. PAUSED 态：底盘始终为 0，云台继续追踪大幅移动的操作员
	yawBefore := cmd.Yaw
	movedRight := makePoseBox(500, 160, 80, 120, 0.92, 24, true)
	for i := 0; i < 5; i++ {
		cur = cur.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateDebug(cur, []Box{movedRight})
		if dec.State != "PAUSED" || cmd.Throttle != 0 || cmd.Turn != 0 {
			t.Fatalf("PAUSED must zero chassis even while tracking gimbal: state=%s cmd=%+v", dec.State, cmd)
		}
	}
	if cmd.Yaw <= yawBefore {
		t.Fatalf("gimbal yaw should continue tracking during PAUSED: before=%d after=%d", yawBefore, cmd.Yaw)
	}

	// 4. 防连发锁：一直举着不放下不能自动恢复；放下手 >=0.2s 后才解除锁存
	for i := 0; i < 6; i++ {
		cur = cur.Add(100 * time.Millisecond)
		tr.UpdateDebug(cur, []Box{raisedFar})
	}
	if !tr.Paused() {
		t.Fatal("latched gesture must stay PAUSED until hand lowered >=0.2s")
	}

	// 5. 丢目标超过 LostAfter+PitchHold 后 PAUSED 必须保持（绝不误放行底盘油门）
	for i := 0; i < 12; i++ {
		cur = cur.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateDebug(cur, nil)
		if dec.State != "PAUSED" || cmd.Throttle != 0 || cmd.Turn != 0 {
			t.Fatalf("PAUSED must persist across lost/return: state=%s cmd=%+v", dec.State, cmd)
		}
	}

	// 6. 时间戳回跳不得误放行油门或打断 PAUSED
	cmd, dec = tr.UpdateDebug(cur.Add(-2*time.Second), []Box{normalFar})
	if dec.State != "PAUSED" || cmd.Throttle != 0 || cmd.Turn != 0 {
		t.Fatalf("timestamp rollback during PAUSED leaked chassis cmd=%+v state=%s", cmd, dec.State)
	}

	// 7. 目标重现并再次举手满 0.5s -> 平滑恢复 TRACK（且转向微分不应因长期 PAUSED 产生尖峰）
	cur = cur.Add(100 * time.Millisecond)
	tr.UpdateDebug(cur, []Box{normalFar}) // 建立 seen 基准
	for i := 0; i < 5; i++ {
		cur = cur.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateDebug(cur, []Box{raisedFar})
	}
	if tr.Paused() || dec.State != "TRACK" {
		t.Fatalf("expected resume to TRACK after second 0.5s hold, got paused=%v state=%s", tr.Paused(), dec.State)
	}

	// 8. SetPaused / UpdateParams 切模式组合：PAUSED 期间切 TrackChassis/TrackGimbal/TrackCascade 均不得漏放油门
	tr.SetPaused(true)
	if !tr.Paused() {
		t.Fatal("SetPaused(true) failed")
	}
	for _, m := range []TrackMode{TrackGimbal, TrackChassis, TrackCascade} {
		p2 := p
		p2.ApplyTrackMode(m)
		tr.UpdateParams(p2)
		cur = cur.Add(100 * time.Millisecond)
		cmd, dec = tr.UpdateDebug(cur, []Box{normalFar})
		if dec.State != "PAUSED" || cmd.Throttle != 0 || cmd.Turn != 0 {
			t.Fatalf("mode %s leaked chassis while PAUSED: state=%s cmd=%+v", m, dec.State, cmd)
		}
	}
	tr.SetPaused(false)
	cur = cur.Add(100 * time.Millisecond)
	cmd, dec = tr.UpdateDebug(cur, []Box{normalFar})
	if tr.Paused() || dec.State == "PAUSED" || cmd.Throttle <= 0 {
		t.Fatalf("SetPaused(false) should resume chassis tracking: state=%s cmd=%+v", dec.State, cmd)
	}
}

func TestGestureResumeHasNoDerivativeSpike(t *testing.T) {
	p := DefaultParams(640, 480)
	p.ApplyTrackMode(TrackChassis)
	p.BoxFilterMinCutoff = 0
	p.ThrottleMaxAccelPerSec = 0
	tr := NewTracker(p)
	t0 := time.Unix(2000, 0)

	// 先在左侧跟踪一帧，写入 turnDeriv.prev < 0
	leftBox := makePoseBox(60, 160, 80, 120, 0.92, 24, false)
	tr.UpdateDebug(t0, []Box{leftBox})

	// 暂停期间目标移动到画面中心附近（误差接近 0，但仍在死区外一点点）
	tr.SetPaused(true)
	nearCenter := makePoseBox(320, 160, 80, 120, 0.92, 24, false) // cx=360, rawErr=+0.125
	cur := t0
	for i := 0; i < 10; i++ {
		cur = cur.Add(33 * time.Millisecond)
		tr.UpdateDebug(cur, []Box{nearCenter})
	}

	// 解除暂停，下一帧 dt=33ms：若 turnDeriv 未清零会用旧左侧误差算出巨大正向微分尖峰
	tr.SetPaused(false)
	cur = cur.Add(33 * time.Millisecond)
	_, dec := tr.UpdateDebug(cur, []Box{nearCenter})
	if dec.TurnD != 0 {
		t.Fatalf("expected zero derivative on first frame after resume, got TurnD=%.2f", dec.TurnD)
	}
}

func TestGestureTimerResetsOnTargetSwitch(t *testing.T) {
	p := DefaultParams(640, 480)
	p.GesturePauseEnabled = true
	p.BoxFilterMinCutoff = 0
	tr := NewTracker(p)
	t0 := time.Unix(3000, 0)

	personA := makePoseBox(40, 160, 80, 120, 0.92, 24, true)
	personB := makePoseBox(420, 120, 120, 200, 0.92, 40, true)

	// 跟踪 personA 举手 0.4s（未满 0.5s）
	cur := t0
	tr.UpdateDebug(cur, []Box{personA})
	for i := 0; i < 4; i++ {
		cur = cur.Add(100 * time.Millisecond)
		tr.UpdateDebug(cur, []Box{personA})
	}
	if tr.Paused() {
		t.Fatal("should not pause at 0.4s")
	}

	// personA 消失并切换到更大的 personB（与 A 无 IoU 重叠），同时有另一候选人 -> 触发目标切换复位
	personC := makePoseBox(260, 160, 80, 120, 0.92, 24, false)
	cur = cur.Add(100 * time.Millisecond)
	tr.UpdateDebug(cur, []Box{personB, personC})
	if tr.Paused() {
		t.Fatal("target switch must reset leftover gesture hold timer, not trigger PAUSED immediately")
	}
}
