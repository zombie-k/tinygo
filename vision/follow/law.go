package follow

import (
	"math"
	"time"
)

// Box 是原图像素里的一个人框。检测器先在 320 模型坐标里解码，再 MapBox
// 映回采集分辨率；控制律只看这套原图坐标，不知道相机型号和串口。
type Box struct {
	X, Y, W, H float64 // 左上角 + 宽高
	Score      float64
}

// Command 是一拍要发给车的结果。油门和转向进 CMD_CHASSIS_DRIVE。
// 俯仰不进驾驶帧：PitchSet 为真时，Pitch 是俯仰舵机目标角（0..180 度），
// 走已有的 Steering.SetAngle。水平舵机不在这里，固件自己锁在中位。
type Command struct {
	Throttle int8
	Turn     int8
	Seen     bool
	PitchSet bool
	Pitch    int
}

// Decision 记录单拍 UpdateDebug 的内部决策快照，供 PC 可视化调试窗口
// （cmd/follow-preview）与日志回放直接渲染真实计算过程，不改变控制律语义。
type Decision struct {
	State         string  // "TRACK" / "VETO" / "HOLD" / "RETURN" / "IDLE"
	HasSelected   bool    // 本拍是否选中有效目标框
	SelectedIndex int     // 选中框在 boxes 中的下标；-1 表示无
	Selected      Box     // 选中的目标框
	TrackLocked   bool    // 是否命中上一目标框的 IoU 连续性锁存
	HorizErr      float64 // 归一化水平误差 [-1, 1]（已过死区）
	VertErr       float64 // 归一化垂直误差 [-1, 1]（已过死区）
	HeightRatio   float64 // 框高占画幅高比例 h/H
	BoxDistMM     float64 // 针孔框高估距（mm）；<=0 表示不可用
	PitchDistMM   float64 // 俯仰角三角估距（mm）；<=0 表示不可用
	DistDisagree  bool    // 双估距相对误差是否超 DisagreeRatio
	BottomClipped bool    // 框底边是否贴近画幅底（脚部出画）
	PitchMoved    bool    // 本拍俯仰舵机是否移动
}

// Params 是跟随控制律的常数。框高决定油门，水平误差决定转向。
// 俯仰只在人已经位于水平中央、且这一拍云台不再转动时，用
// (摄像头高度 − 躯干中心高度) / tan(俯角) 估一个距离；它和框高距离差得
// 过大就把油门收成 0。云台还在动时不用这个角，也不用舵机角速度去开车。
type Params struct {
	// FrameW、FrameH 是采集画面的宽和高，单位像素。水平、垂直误差都除以对应半幅，
	// 得到 −1..1。用摄像头分辨率，不用模型输入的 320。
	FrameW, FrameH float64
	// MaxThrottle 是跟随油门的上限（协议 int8）。结果夹在 0..MaxThrottle，不发倒车。
	MaxThrottle int8
	// MaxTurn 是转向绝对值的上限。右为正：人在画面右边时 Turn > 0，左轮更快。
	MaxTurn int8
	// TurnGain 把水平误差换成转向刻度。误差已经归一化到 −1..1（贴在画面最右边是 +1），
	// 乘 TurnGain 后四舍五入，再夹到 ±MaxTurn。默认 70 时满幅会算出 70，被 MaxTurn 55 截断。
	TurnGain float64
	// TurnKd 是连续时间水平误差微分阻尼增益（Turn += TurnKd * d(err)/dt，单位：转向刻度·秒）。
	// 在 5–30fps 下均按真实帧间隔 dt 归一化，抑制小车高速转向或低帧率相位滞后导致的左右画龙；0 表示纯比例。
	TurnKd float64
	// Deadzone 是水平死区，和误差同一套 −1..1。绝对值小于它就当人已在中央，转向记 0。
	// 默认 0.06 大约是半幅的 6%。俯仰距离核对也要求这一拍误差已经落进死区。
	Deadzone float64
	// NearHeight、FarHeight、MinHeight 都是框高除以 FrameH，没有单位，范围 0..1。
	// NearHeight：框已经这么高，人太近，油门 0。
	// FarHeight：框只有这么矮或更矮，油门封顶 MaxThrottle。两者之间按框高线性插值。
	// MinHeight：比这还矮的框直接丢掉，避免把小框当成很远的人并打满油门。
	NearHeight float64
	FarHeight  float64
	MinHeight  float64
	// MinScore 是检测置信度下限。低于它的框不参与选人。
	MinScore float64
	// LostAfter 是「人没了」的等待。连续这么久没有合格框，油门和转向归零；
	// 没到点沿用上一拍，用来跨过单个丢帧。边界取等号就停。
	LostAfter time.Duration

	// 俯仰：按角速度 PitchMaxDegPerSec（°/s）随真实帧间隔 dt 限速，实现帧率解耦；
	// 当 PitchMaxDegPerSec <= 0 或 dt 极小（首帧/合成单测）时退回每拍 PitchStep 度。
	ForwardPitch      int     // 前视角，度。人丢失且 PitchHold 结束后回到这里
	PitchStep         int     // 缺省/退化单拍最大步长（度）
	PitchMaxDegPerSec float64 // 云台最大俯仰角速度（°/s），默认 25°/s，跨 5–30fps 一致
	// PitchGain 把垂直误差换成期望转动的度数。误差 −1..1（人在画面最下方是 +1），
	// 乘 PitchGain 再乘 PitchSign，然后夹到 ±PitchStep。默认 40 时满幅想转 40°，实际只走 2°。
	PitchGain      float64
	VertDeadzone   float64       // 垂直误差绝对值小于它就不再动云台。和 Deadzone 同一套 −1..1
	PitchHold      time.Duration // 油门归零之后，俯仰再停在最后角度这么久，才开始朝 ForwardPitch 收回
	LevelPitch     int           // 舵机读数里「镜头水平」对应的角度。俯角 = (当前角 − LevelPitch) × PitchSign
	PitchSign      float64       // 角度增大的方向。+1 表示读数变大是低头
	CamHeightMM    float64       // 镜头离地高度，毫米。上车前按安装位置改
	TorsoCenterMM  float64       // 框中心离地高度，毫米。全身框且脚在地面上时等于 PersonHeightMM / 2
	PersonHeightMM float64       // 检测框对应的真实身高，毫米。框高距离 = 身高 × 焦距 / 框高像素
	VFOVDeg        float64       // 垂直视场角，度。用来从画面高算焦距。默认按 Camera Module 3 Wide 约 67°
	DisagreeRatio  float64       // |俯仰距离 − 框高距离| / 框高距离。超过它就把这一拍油门收成 0
	MinPitchDeg    float64       // 俯角绝对值小于它时 tan 不可靠，这一拍不拿俯仰核对距离
}

// DefaultParams 的数是上地前的初值。frameW、frameH 用采集分辨率，不是模型的 320。
// 高度和视场角是几何初值，不是已经标定过的测量；差得过大时的反应是停车，不是加速。
// YOLOv8n 的 person 框是全身。人完整入画、脚在地面上时，框中心离地是身高的一半。
func DefaultParams(frameW, frameH float64) Params {
	const personMM = 1700
	return Params{
		FrameW: frameW, FrameH: frameH,
		MaxThrottle: 25,
		MaxTurn:     55,
		TurnGain:    70,
		TurnKd:      8,
		Deadzone:    0.06,
		NearHeight:  0.55,
		FarHeight:   0.18,
		MinHeight:   0.08,
		MinScore:    0.45,
		LostAfter:   300 * time.Millisecond,

		ForwardPitch:      90,
		PitchStep:         2,
		PitchMaxDegPerSec: 25,
		PitchGain:         40,
		VertDeadzone:      0.06,
		PitchHold:         500 * time.Millisecond,
		LevelPitch:        90,
		PitchSign:         1,
		CamHeightMM:       200,
		TorsoCenterMM:     personMM / 2,
		PersonHeightMM:    personMM,
		VFOVDeg:           67,
		DisagreeRatio:     0.40,
		MinPitchDeg:       5,
	}
}

// Tracker 记住上一拍有人时的指令、运动预测速度与水平误差微分状态，用来跨过丢帧、
// 在低帧率横向运动时保持目标锁存，并以帧率无关的角速度驱动俯仰云台。
type Tracker struct {
	p          Params
	last       Command
	lastBox    Box
	velCX      float64 // 目标中心 X 像素速度（px/s，Alpha-Beta 滤波）
	velCY      float64 // 目标中心 Y 像素速度（px/s）
	velW       float64 // 目标宽变化速度（px/s）
	velH       float64 // 目标高变化速度（px/s）
	hasVel     bool
	hasBox     bool
	lastSeen   time.Time
	lastUpdate time.Time
	seen       bool
	pitch      int
	prevErr    float64
	dErrFilt   float64
	hasPrevErr bool
}

func NewTracker(p Params) *Tracker {
	return &Tracker{p: p, pitch: p.ForwardPitch}
}

// Update 根据这一拍的框计算油门、转向和俯仰目标。
// 没有合格的人时：未满 LostAfter 沿用上一拍油门和转向；满了就归零。
// 俯仰在归零之后再保持 PitchHold，然后按角速度朝前视角收回。不做水平搜索。
func (tr *Tracker) Update(now time.Time, boxes []Box) Command {
	cmd, _ := tr.UpdateDebug(now, boxes)
	return cmd
}

// UpdateDebug 与 Update 计算完全相同的控制指令，同时返回本拍内部决策快照，
// 供 PC 可视化工具绘制选中框、误差向量、估距与否决原因。
func (tr *Tracker) UpdateDebug(now time.Time, boxes []Box) (Command, Decision) {
	p := tr.p
	dec := Decision{State: "IDLE", SelectedIndex: -1}
	if p.FrameW == 0 || p.FrameH == 0 {
		return Command{}, dec
	}
	var dt float64
	if !tr.lastUpdate.IsZero() {
		if d := now.Sub(tr.lastUpdate).Seconds(); d > 0 {
			dt = d
		}
	}
	tr.lastUpdate = now

	// 仅在未超过 LostAfter 时启用上一目标框（含恒速运动预测框）的 IoU 连续性锁存，
	// 既防多人交叉横跳，也能在树莓派 5fps 横向走动时保持锁存不丢目标。
	usePrev := tr.hasBox && tr.seen && now.Sub(tr.lastSeen) < p.LostAfter
	predBox := tr.lastBox
	if usePrev && tr.hasVel {
		predDt := now.Sub(tr.lastSeen).Seconds()
		if predDt > 0 && predDt <= 0.5 {
			predBox = predictBox(tr.lastBox, tr.velCX, tr.velCY, tr.velW, tr.velH, predDt, p.FrameW, p.FrameH)
		}
	}
	idx, b, locked, ok := pickIndex(p, boxes, tr.lastBox, predBox, usePrev)
	if !ok {
		return tr.lost(now, dt)
	}
	seenDt := 0.0
	if tr.seen {
		seenDt = now.Sub(tr.lastSeen).Seconds()
	}
	if locked && seenDt >= 0.02 && seenDt <= 0.5 {
		tr.updateBoxVelocity(b, seenDt)
	} else {
		tr.velCX, tr.velCY, tr.velW, tr.velH = 0, 0, 0, 0
		tr.hasVel = false
	}
	cmd, dec := tr.commandFor(b, idx, locked, dt)
	cmd.Seen = true
	tr.last = cmd
	tr.lastBox = b
	tr.hasBox = true
	tr.lastSeen = now
	tr.seen = true
	return cmd, dec
}

// lost 处理这一拍没有合格的人。从未见到人时只把云台放在前视角。
func (tr *Tracker) lost(now time.Time, dt float64) (Command, Decision) {
	p := tr.p
	dec := Decision{State: "IDLE", SelectedIndex: -1}
	if !tr.seen {
		return Command{PitchSet: true, Pitch: tr.pitch}, dec
	}
	since := now.Sub(tr.lastSeen)
	if since < p.LostAfter {
		prev := tr.last
		prev.Seen = false
		dec.State = "HOLD"
		return prev, dec
	}
	// 超过 LostAfter 解除旧目标框与微分记忆，避免重新入画时被陈旧状态冲击。
	tr.hasBox = false
	tr.hasVel = false
	tr.hasPrevErr = false
	tr.dErrFilt = 0
	// 油门和转向到点就停。俯仰先停在最后的角度，避免人只是眨眼就被云台甩回。
	if since < p.LostAfter+p.PitchHold {
		dec.State = "HOLD"
		return Command{PitchSet: true, Pitch: tr.pitch}, dec
	}
	tr.stepToward(p.ForwardPitch, tr.pitchStepForDt(dt))
	dec.State = "RETURN"
	return Command{PitchSet: true, Pitch: tr.pitch}, dec
}

// commandFor 先算连续时间 PD 转向与框高油门，再按帧率解耦角速度驱动俯仰。
// 只有水平误差已在死区里、并且这一步没有真的转动，才允许俯仰距离否决油门。
func (tr *Tracker) commandFor(b Box, idx int, locked bool, dt float64) (Command, Decision) {
	p := tr.p
	err := horizontalErr(p, b)
	verr := verticalErr(p, b)

	dTerm := 0.0
	if tr.hasPrevErr && p.TurnKd > 0 && dt >= 0.02 && dt <= 0.5 {
		rawDeriv := (err - tr.prevErr) / dt
		// 一阶低通滤除 YOLO 框中心像素抖动放大
		tr.dErrFilt = 0.5*tr.dErrFilt + 0.5*rawDeriv
		if err != 0 {
			dTerm = tr.dErrFilt * p.TurnKd
		}
	} else {
		tr.dErrFilt = 0
	}
	tr.prevErr = err
	tr.hasPrevErr = true

	turnRaw := err*p.TurnGain + dTerm
	if err == 0 {
		turnRaw = 0
	}
	turn := int8(clamp(math.Round(turnRaw), float64(-p.MaxTurn), float64(p.MaxTurn)))
	hRatio := b.H / p.FrameH
	th := throttleFromHeight(p, hRatio)

	pitch, moved := tr.trackPitch(b, dt)
	dp, okP := pitchDistanceMM(p, pitch)
	db, okB := boxDistanceMM(p, b.H)
	disagree := okP && okB && db > 0 && math.Abs(dp-db)/db > p.DisagreeRatio
	bottomClipped := b.Y+b.H >= p.FrameH*0.96
	topClipped := b.Y <= p.FrameH*0.04

	state := "TRACK"
	if err == 0 && !moved && !bottomClipped && !topClipped && disagree {
		th = 0
		state = "VETO"
	}
	dec := Decision{
		State:         state,
		HasSelected:   true,
		SelectedIndex: idx,
		Selected:      b,
		TrackLocked:   locked,
		HorizErr:      err,
		VertErr:       verr,
		HeightRatio:   hRatio,
		BoxDistMM:     db,
		PitchDistMM:   dp,
		DistDisagree:  disagree,
		BottomClipped: bottomClipped,
		PitchMoved:    moved,
	}
	return Command{Throttle: th, Turn: turn, PitchSet: true, Pitch: pitch}, dec
}

// horizontalErr 把人框中心相对画面中心的像素差，收成半幅画面的比例。
// 人在正中是 0，中心刚好落在右边缘是 +1，左边缘是 −1。除以半幅而不是整幅，
// 这样 ±1 正好对应「还能看见的最偏位置」，TurnGain 才不用跟着分辨率改。
// 框有一部分已经出画时，中心会算出 ±1 以外，夹回 ±1：再偏也没有更多画面可转。
func horizontalErr(p Params, b Box) float64 {
	cx := b.X + b.W/2
	err := (cx - p.FrameW/2) / (p.FrameW / 2)
	err = clamp(err, -1, 1)
	if math.Abs(err) < p.Deadzone {
		return 0
	}
	return err
}

// throttleFromHeight 把框高比线性映到 0..MaxThrottle。
// 框越高人越近，近到 NearHeight 就停；远到 FarHeight 就封顶。跟随不发倒车。
func throttleFromHeight(p Params, h float64) int8 {
	var throttle float64
	switch {
	case h >= p.NearHeight:
		throttle = 0
	case h <= p.FarHeight:
		throttle = float64(p.MaxThrottle)
	default:
		span := p.NearHeight - p.FarHeight
		if span == 0 {
			return 0
		}
		throttle = float64(p.MaxThrottle) * (p.NearHeight - h) / span
	}
	return int8(clamp(math.Round(throttle), 0, float64(p.MaxThrottle)))
}

// trackPitch 把躯干往画面垂直中央带。正的垂直误差表示人在中线下方，
// PitchSign 为 +1 时增大舵机角（低头）。变化量先按增益算出，再夹到每拍一步。
func verticalErr(p Params, b Box) float64 {
	cy := b.Y + b.H/2
	verr := (cy - p.FrameH/2) / (p.FrameH / 2)
	verr = clamp(verr, -1, 1)
	if math.Abs(verr) < p.VertDeadzone {
		return 0
	}
	return verr
}

// pitchStepForDt 按真实帧间隔 dt 和 PitchMaxDegPerSec 计算本拍允许的最大俯仰步长（度）。
// dt 不在 [0.02s, 0.5s]（如首帧或合成测试）或 PitchMaxDegPerSec<=0 时退回 PitchStep。
func (tr *Tracker) pitchStepForDt(dt float64) int {
	base := tr.p.PitchStep
	if base < 1 {
		base = 1
	}
	if tr.p.PitchMaxDegPerSec <= 0 || dt < 0.02 || dt > 0.5 {
		return base
	}
	step := int(math.Round(tr.p.PitchMaxDegPerSec * dt))
	if step < 1 {
		step = 1
	}
	maxCap := base
	if maxCap < 8 {
		maxCap = 8
	}
	if step > maxCap {
		step = maxCap
	}
	return step
}

func (tr *Tracker) trackPitch(b Box, dt float64) (pitch int, moved bool) {
	p := tr.p
	verr := verticalErr(p, b)
	step := float64(tr.pitchStepForDt(dt))
	delta := math.Round(verr * p.PitchGain * p.PitchSign)
	delta = clamp(delta, -step, step)
	return tr.applyPitchDelta(int(delta))
}

// stepToward 在人已经丢失、保持时间也过了之后，把俯仰角朝前视角度收回。
func (tr *Tracker) stepToward(target, step int) {
	delta := target - tr.pitch
	if step < 1 {
		step = 1
	}
	switch {
	case delta > step:
		delta = step
	case delta < -step:
		delta = -step
	}
	tr.applyPitchDelta(delta)
}

func (tr *Tracker) updateBoxVelocity(b Box, dt float64) {
	newCX := b.X + b.W/2
	newCY := b.Y + b.H/2
	oldCX := tr.lastBox.X + tr.lastBox.W/2
	oldCY := tr.lastBox.Y + tr.lastBox.H/2
	instVCX := (newCX - oldCX) / dt
	instVCY := (newCY - oldCY) / dt
	instVW := (b.W - tr.lastBox.W) / dt
	instVH := (b.H - tr.lastBox.H) / dt
	if !tr.hasVel {
		tr.velCX, tr.velCY, tr.velW, tr.velH = instVCX, instVCY, instVW, instVH
		tr.hasVel = true
		return
	}
	// Alpha-Beta 速度平滑（beta=0.45）：兼顾跟手性与抗框抖动
	const beta = 0.45
	tr.velCX = (1-beta)*tr.velCX + beta*instVCX
	tr.velCY = (1-beta)*tr.velCY + beta*instVCY
	tr.velW = (1-beta)*tr.velW + beta*instVW
	tr.velH = (1-beta)*tr.velH + beta*instVH
}

func predictBox(prev Box, vcx, vcy, vw, vh, dt, frameW, frameH float64) Box {
	cx := prev.X + prev.W/2 + vcx*dt
	cy := prev.Y + prev.H/2 + vcy*dt
	w := prev.W + vw*dt
	h := prev.H + vh*dt
	if w < 1 {
		w = prev.W
	}
	if h < 1 {
		h = prev.H
	}
	return ClipBox(Box{X: cx - w/2, Y: cy - h/2, W: w, H: h, Score: prev.Score}, frameW, frameH)
}

func (tr *Tracker) applyPitchDelta(delta int) (pitch int, moved bool) {
	next := tr.pitch + delta
	if next < 0 {
		next = 0
	}
	if next > 180 {
		next = 180
	}
	moved = next != tr.pitch
	tr.pitch = next
	return next, moved
}

// distancesDisagree 比较两种单目距离。俯仰距离是镜头到躯干中心的斜距投影：
//
//	d = (摄像头高度 − 躯干中心高度) / tan(俯角)
//
// 俯角 = (舵机角 − 水平角) × PitchSign，低头为正。摄像头比躯干低时要抬头，
// 俯角为负，分子也是负的，商才是正的前方距离。
// 框高距离用针孔：焦距 f = (画面高/2) / tan(垂直视场/2)，d = 身高 × f / 框高像素。
// 任一距离不可用（贴着水平、视场或框高为 0）时不否决，油门仍由框高决定。
func distancesDisagree(p Params, pitch int, boxH float64) bool {
	dp, okP := pitchDistanceMM(p, pitch)
	db, okB := boxDistanceMM(p, boxH)
	if !okP || !okB || db <= 0 {
		return false
	}
	return math.Abs(dp-db)/db > p.DisagreeRatio
}

func pitchDistanceMM(p Params, pitch int) (float64, bool) {
	sign := p.PitchSign
	if sign == 0 {
		sign = 1
	}
	depDeg := (float64(pitch) - float64(p.LevelPitch)) * sign
	if math.Abs(depDeg) < p.MinPitchDeg {
		return 0, false
	}
	d := (p.CamHeightMM - p.TorsoCenterMM) / math.Tan(depDeg*math.Pi/180)
	if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) {
		return 0, false
	}
	return d, true
}

func boxDistanceMM(p Params, boxH float64) (float64, bool) {
	if boxH <= 1 || p.FrameH <= 1 || p.VFOVDeg <= 1 || p.PersonHeightMM <= 0 {
		return 0, false
	}
	focal := (p.FrameH / 2) / math.Tan(p.VFOVDeg*math.Pi/180/2)
	d := p.PersonHeightMM * focal / boxH
	if d <= 0 || math.IsNaN(d) || math.IsInf(d, 0) {
		return 0, false
	}
	return d, true
}

// pickIndex 选择本拍跟随目标：先过滤低分/过矮框；若存在正在跟踪的上一目标框且有候选框
// 与其原始位置或恒速预测位置 IoU >= 0.20，则优先锁定 IoU 最高的连续目标，避免多人在场
// 或低帧率横向移动时目标横跳；否则按面积→水平居中→分数回退。
func pickIndex(p Params, boxes []Box, prev, pred Box, hasPrev bool) (idx int, chosen Box, locked bool, ok bool) {
	bestIdx := -1
	var best Box
	trackIdx := -1
	var bestTrack Box
	bestIoU := 0.0
	const minTrackIoU = 0.20

	for i, b := range boxes {
		if b.Score < p.MinScore || p.FrameH == 0 || b.H/p.FrameH < p.MinHeight {
			continue
		}
		if hasPrev {
			ov := iou(b, prev)
			if ovPred := iou(b, pred); ovPred > ov {
				ov = ovPred
			}
			if ov >= minTrackIoU && (ov > bestIoU || (ov == bestIoU && better(p, b, bestTrack))) {
				bestIoU = ov
				bestTrack = b
				trackIdx = i
			}
		}
		if bestIdx < 0 || better(p, b, best) {
			best = b
			bestIdx = i
		}
	}
	if trackIdx >= 0 {
		return trackIdx, bestTrack, true, true
	}
	if bestIdx >= 0 {
		return bestIdx, best, false, true
	}
	return -1, Box{}, false, false
}

// better 为真表示 a 比 b 更该跟。先比面积，再比谁的水平中心更靠近画面中心，
// 再比分数。都一样时留下先出现的那个：调用方只在 a 严格更好时替换。
func better(p Params, a, b Box) bool {
	aa := a.W * a.H
	ba := b.W * b.H
	if aa != ba {
		return aa > ba
	}
	ac := math.Abs(a.X + a.W/2 - p.FrameW/2)
	bc := math.Abs(b.X + b.W/2 - p.FrameW/2)
	if ac != bc {
		return ac < bc
	}
	return a.Score > b.Score
}

func clamp(v, lo, hi float64) float64 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}
