package comm

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/internal/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// cfg 是共享测试配置：速度档上限 90%，允许进入 Link，并声明 AkeMan 形态的
// 转向舵机（行程 500..2500µs）与 IMU，使执行器命令能通过能力检查。
func cfg() control.Config {
	return control.Config{
		MaxLevel: 90, AllowLink: true,
		HasSteeringServo: true, HasIMU: true,
		Servo: control.ServoConfig{
			MinPulseNs: 500_000,
			MidPulseNs: 1_500_000,
			MaxPulseNs: 2_500_000,
		},
	}
}

// bareCfg 是 Arcade 形态配置：没有转向舵机与 IMU，用于能力检查测试。
func bareCfg() control.Config {
	c := cfg()
	c.HasSteeringServo = false
	c.HasIMU = false
	c.Servo = control.ServoConfig{}
	return c
}

// req 构造一个带可选载荷的请求帧（TypeReq）。
func req(dev, cmd, seq uint8, payload ...byte) protocol.Frame {
	return protocol.NewFrame(protocol.TypeReq, dev, cmd, seq, payload)
}

// wantResult 断言第 i 个响应存在、已标记 Valid 且 PAYLOAD[0] 等于期望结果码，
// 然后返回整个响应帧供进一步检查。
func wantResult(t *testing.T, b Batch, i int, want uint8) protocol.Frame {
	t.Helper()
	if i >= b.ReplyN {
		t.Fatalf("reply %d missing (ReplyN=%d)", i, b.ReplyN)
	}
	r := b.Replies[i]
	if !r.Valid {
		t.Fatalf("reply %d not marked valid", i)
	}
	if got := r.Frame.Payload[0]; got != want {
		t.Fatalf("reply %d result = %d, want %d", i, got, want)
	}
	return r.Frame
}

// 验证 Stop 在任何状态下都被接受，并且会解除武装。
func TestStopAlwaysAccepted(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStop, 1, nil)}, &st, cfg(), 0)
	if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] != protocol.ResultOK {
		t.Fatalf("%+v", b)
	}
	if st.Armed {
		t.Fatal("stop should disarm")
	}
}

// 验证非 Link 模式下即使已武装，Drive 也被拒绝。
func TestDriveOnlyInLink(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	st.Mode = control.ModeManual
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, 2, []byte{50, 10})}, &st, cfg(), 0)
	if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] == protocol.ResultOK {
		t.Fatal("drive should be rejected outside Link")
	}
}

// 验证同一批内 SetMode(Link) → SetReady(true) → Drive 的完整链路生效。
func TestLinkArmAndDrive(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	frames := []protocol.Frame{
		protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetMode, 1, []byte{byte(control.ModeLink)}),
		protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, 2, []byte{1}),
		protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, 3, []byte{50, 10}),
	}
	b := h.HandleBatch(frames, &st, cfg(), 100)
	if st.Mode != control.ModeLink || !st.Armed || !b.Host.DriveSet || b.Host.Throttle != 50 || b.Host.Turn != 10 {
		t.Fatalf("st=%+v batch=%+v", st, b)
	}
}

// TestDriveInLinkRequiresArmed 覆盖驾驶权限的 Link 条件：仅进入 Link 仍保持
// 未武装，Drive 必须被拒绝（ResultNotArmed），且不得设置 Host.DriveSet。
func TestDriveInLinkRequiresArmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevChassis, protocol.CmdChassisDrive, 2, 50, 10),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultNotArmed)
	if st.Mode != control.ModeLink || st.Armed {
		t.Fatalf("mode=%v armed=%v", st.Mode, st.Armed)
	}
	if b.Host.DriveSet {
		t.Fatal("rejected drive must not set Host.DriveSet")
	}
}

// TestWheelPermissionsAndValues 遍历 SetWheel 的三种权限情形，并验证轮速
// 按有符号字节解析（0xE2 = -30）。
func TestWheelPermissionsAndValues(t *testing.T) {
	// Link 之外驾驶不受支持，即使已武装。
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevChassis, protocol.CmdChassisWheel, 1, 30, 40)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if b.Host.WheelSet {
		t.Fatal("rejected wheel must not set Host.WheelSet")
	}

	// 已进入 Link 但未武装：报 NotArmed。
	st = control.NewState(cfg())
	h := NewHandler()
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevChassis, protocol.CmdChassisWheel, 2, 30, 40),
	}, &st, cfg(), 0)
	wantResult(t, b, 1, protocol.ResultNotArmed)
	if b.Host.WheelSet {
		t.Fatal("disarmed wheel must not set Host.WheelSet")
	}

	// Link + 已武装：接受；0xE2 作为 int8 是 -30。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 3, 1),
		req(protocol.DevChassis, protocol.CmdChassisWheel, 4, 30, 0xE2),
	}, &st, cfg(), 10)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if !b.Host.WheelSet || b.Host.Left != 30 || b.Host.Right != -30 {
		t.Fatalf("wheel host = %+v", b.Host)
	}
	if b.Host.DriveSet {
		t.Fatal("wheel must not set Host.DriveSet")
	}
}

// TestChassisStopAlwaysAcceptedAndDisarms 验证底盘级 Stop 与 System.Stop 是
// 同一条急停路径：永远接受并锁存式解除武装。
func TestChassisStopAlwaysAcceptedAndDisarms(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevChassis, protocol.CmdChassisStop, 1)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.Armed {
		t.Fatal("chassis stop should disarm")
	}
}

// 验证 Link 之外 SetReady(true) 被拒绝（NotArmed）且不会武装车辆。
func TestSetReadyOutsideLinkRejected(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetReady, 1, 1)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultNotArmed)
	if st.Armed {
		t.Fatal("SetReady outside Link must not arm")
	}
}

// TestSetReadyClearsLinkLost 验证 Link 中武装会清除锁存的 LinkLost 故障，
// 并刷新链路存活时间戳。
func TestSetReadyClearsLinkLost(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink))}, &st, cfg(), 0)

	// 模拟锁存的链路超时：control.UpdateSafety 超时后留下这种状态。
	st.Armed = false
	st.Failsafe = true
	st.Reason = control.FailsafeLinkLost

	b := h.HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1)}, &st, cfg(), 500)
	wantResult(t, b, 0, protocol.ResultOK)
	if !st.Armed || st.Failsafe || st.Reason != control.FailsafeNone {
		t.Fatalf("armed=%v failsafe=%v reason=%v", st.Armed, st.Failsafe, st.Reason)
	}
	if b.Host.LastDriveMs != 500 {
		t.Fatalf("LastDriveMs = %d, want 500", b.Host.LastDriveMs)
	}
}

// 验证 SetReady(false) 是有序解除武装，任何状态都接受。
func TestSetReadyFalseDisarms(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DevSystem, protocol.CmdSystemSetReady, 1, 0)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.Armed {
		t.Fatal("SetReady(false) should disarm")
	}
}

// 验证武装中 SetPID 返回 Busy，PID 不被修改，也不产生动作。
func TestPIDTuningWhileArmedRejected(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	st.PID = control.NewPID(1, 2, 3, 100)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 1, 0x03, 0xE8, 0, 2, 0, 3),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBusy)
	if st.PID.Kp != 1 || st.PID.Ki != 2 || st.PID.Kd != 3 {
		t.Fatalf("PID changed while armed: %+v", st.PID)
	}
	if b.ActionN != 0 {
		t.Fatalf("rejected PID emitted %d actions", b.ActionN)
	}
}

// 验证未武装时 SetPID 生效：0x03E8 按大端解析为 1000（×1000 增益约定），
// 并下发对应的 ActionSetPID 动作。
func TestPIDTuningWhileDisarmed(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 1, 0x03, 0xE8, 0, 2, 0, 3),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.PID.Kp != 1000 || st.PID.Ki != 2 || st.PID.Kd != 3 {
		t.Fatalf("PID = %+v", st.PID)
	}
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionSetPID, A: 1000, B: 2, C: 3}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// 验证速度档 200 被夹到 cfg.MaxLevel=90，并产生夹紧后的 ActionSetLevel。
func TestLevelClampAndAction(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 1, 200),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.Level != cfg().MaxLevel {
		t.Fatalf("level = %d, want %d", st.Level, cfg().MaxLevel)
	}
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionSetLevel, A: int32(cfg().MaxLevel)}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestActuatorTuningWhileArmedRejected 覆盖前面未涉及的 PermTune 命令：
// 转向、声呐舵机、IMU yaw 复位；武装中一律 Busy 且零动作。
func TestActuatorTuningWhileArmedRejected(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 1, 90),
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 2, 0x05, 0xDC),
		req(protocol.DevSteering, protocol.CmdSteeringCenter, 3),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 4, 45),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBusy)
	}
	if b.ActionN != 0 {
		t.Fatalf("rejected tuning emitted %d actions", b.ActionN)
	}

	// 第二个更短的批次单独覆盖 IMU.ResetYaw。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevIMU, protocol.CmdIMUResetYaw, 5),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBusy)
	if b.ActionN != 0 {
		t.Fatalf("rejected yaw reset emitted %d actions", b.ActionN)
	}
}

// 验证未武装时四类执行器命令都生成正确动作，重点是脉宽 1500µs→1_500_000ns。
func TestActuatorActionsWhileDisarmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 1, 45),
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 2, 0x05, 0xDC),
		req(protocol.DevSteering, protocol.CmdSteeringCenter, 3),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 4, 60),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	want := []Action{
		{Kind: ActionSteeringAngle, A: 45},
		{Kind: ActionSteeringPulse, A: 1_500_000}, // 线上 1500 µs，动作内为 ns
		{Kind: ActionSteeringCenter},
		{Kind: ActionSonarAngle, A: 60},
	}
	if b.ActionN != len(want) {
		t.Fatalf("ActionN = %d, want %d", b.ActionN, len(want))
	}
	for i := range want {
		if b.Actions[i] != want[i] {
			t.Fatalf("action %d = %+v, want %+v", i, b.Actions[i], want[i])
		}
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevIMU, protocol.CmdIMUResetYaw, 5),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionResetYaw}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestReadCommandsAlwaysAccepted 覆盖权限表永远允许的只读/状态命令，
// 且它们不应产生任何动作。
func TestReadCommandsAlwaysAccepted(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSonar, protocol.CmdSonarRead, 1),
		req(protocol.DevTracker, protocol.CmdTrackerRead, 2),
		req(protocol.DevIMU, protocol.CmdIMUReadYaw, 3),
		req(protocol.DevSystem, protocol.CmdSystemPing, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if b.ActionN != 0 {
		t.Fatalf("reads emitted %d actions", b.ActionN)
	}
}

// TestTuningAllowedInLinkWhileArmed 是 Link 例外：Link 中即使已武装，
// 上位机仍可调 PID、速度档、舵机、声呐与 IMU。
func TestTuningAllowedInLinkWhileArmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 3, 0, 1, 0, 2, 0, 3),
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 4, 50),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if !st.Armed || st.Mode != control.ModeLink {
		t.Fatalf("mode=%v armed=%v", st.Mode, st.Armed)
	}
	if st.PID.Kp != 1 || st.PID.Ki != 2 || st.PID.Kd != 3 || st.Level != 50 {
		t.Fatalf("PID=%+v level=%d", st.PID, st.Level)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 5, 45),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 6, 80),
		req(protocol.DevIMU, protocol.CmdIMUResetYaw, 7),
	}, &st, cfg(), 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if b.ActionN != 3 ||
		b.Actions[0].Kind != ActionSteeringAngle ||
		b.Actions[1].Kind != ActionSonarAngle ||
		b.Actions[2].Kind != ActionResetYaw {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestSetModeExitsLinkAndDisarms：在 Link 中模式切换即使已武装也接受，
// 且切换后一律处于未武装状态。
func TestSetModeExitsLinkAndDisarms(t *testing.T) {
	for _, mode := range []control.Mode{control.ModeManual, control.ModeTracker, control.ModeAuto} {
		c := cfg()
		c.AllowAuto = true
		st := control.NewState(c)
		h := NewHandler()
		h.HandleBatch([]protocol.Frame{
			req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
			req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		}, &st, c, 0)
		if st.Mode != control.ModeLink || !st.Armed {
			t.Fatalf("setup failed: mode=%v armed=%v", st.Mode, st.Armed)
		}
		b := h.HandleBatch([]protocol.Frame{
			req(protocol.DevSystem, protocol.CmdSystemSetMode, 3, byte(mode)),
		}, &st, c, 0)
		wantResult(t, b, 0, protocol.ResultOK)
		if st.Mode != mode || st.Armed {
			t.Fatalf("mode %v: got mode=%v armed=%v", mode, st.Mode, st.Armed)
		}
	}
}

// TestSetModeRequiresDisarmOutsideLink：Link 之外已武装的车辆不允许切换
// 模式（否则会绕过操作员的武装意图），返回 Busy 且模式不变。
func TestSetModeRequiresDisarmOutsideLink(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeTracker)),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBusy)
	if st.Mode != control.ModeManual {
		t.Fatalf("mode changed while armed: %v", st.Mode)
	}
}

// 验证 cfg.AllowLink=false 时 SetMode(Link) 返回 Unsupported 且模式不变。
func TestSetModeUnsupportedByConfig(t *testing.T) {
	c := cfg()
	c.AllowLink = false
	st := control.NewState(c)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if st.Mode != control.ModeManual {
		t.Fatalf("mode = %v, want Manual", st.Mode)
	}
}

// 验证 cfg.AllowAuto=false 时 SetMode(Auto) 返回 Unsupported。
func TestSetModeAutoUnsupported(t *testing.T) {
	st := control.NewState(cfg()) // AllowAuto is false
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeAuto)),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if st.Mode != control.ModeManual {
		t.Fatalf("mode = %v, want Manual", st.Mode)
	}
}

// 验证未知 DEV/CMD 返回 UnknownCmd，未实现的 System.Reset 返回 Unsupported，
// 且都不产生动作。
func TestUnknownCommands(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(0x7E, 0x01, 1),
		req(protocol.DevSystem, 0x77, 2),
		req(protocol.DevChassis, 0x77, 3),
		req(protocol.DevSteering, 0x77, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultUnknownCmd)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSonar, 0x77, 5),
		req(protocol.DevTracker, 0x02, 6),
		req(protocol.DevIMU, 0x77, 7),
		req(protocol.DevSystem, protocol.CmdSystemReset, 8),
	}, &st, cfg(), 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultUnknownCmd)
	}
	wantResult(t, b, 3, protocol.ResultUnsupported)
	if b.ActionN != 0 {
		t.Fatalf("unknown commands emitted %d actions", b.ActionN)
	}
}

// 验证载荷过短、参数越界（mode=4、ready=2、角度 181、遥测开关 2）都返回
// BadParam，且不修改状态。
func TestBadPayloadLengthsAndValues(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()

	// 载荷长度不足。
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 1, 1),
		req(protocol.DevChassis, protocol.CmdChassisWheel, 2),
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 3, 0, 1, 0, 2, 0),
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBadParam)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 5),
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 6),
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 7),
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 8, 1),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBadParam)
	}

	// 参数取值越界。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 9, 4),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 10, 2),
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 11, 181),
		req(protocol.DevSonar, protocol.CmdSonarSetServo, 12, 181),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.ResultBadParam)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 13, 2),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultBadParam)
}

// 验证 Status 响应 5 字节布局：[OK, mode, armed, level, flags]；
// Link+已武装时期望 flags = bit0(armed)|bit4(IMU 能力)|bit6(Link)，bit3 为 0。
func TestStatusReply(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		req(protocol.DevChassis, protocol.CmdChassisSetLevel, 3, 30),
	}, &st, cfg(), 0)

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemStatus, 9),
	}, &st, cfg(), 10)
	f := wantResult(t, b, 0, protocol.ResultOK)
	if f.Type != protocol.TypeRsp || f.Dev != protocol.DevSystem || f.Cmd != protocol.CmdSystemStatus || f.Seq != 9 {
		t.Fatalf("reply header = %+v", f)
	}
	if f.Len != 5 {
		t.Fatalf("status Len = %d, want 5", f.Len)
	}
	want := [4]byte{byte(control.ModeLink), 1, 30, 1<<0 | 1<<4 | 1<<6}
	for i := range want {
		if f.Payload[1+i] != want[i] {
			t.Fatalf("status byte %d = 0x%02X, want 0x%02X", i+1, f.Payload[1+i], want[i])
		}
	}
}

// 验证响应回显请求的 Dev/Cmd/Seq，且普通应答载荷只有一个结果码字节。
func TestReplyEchoesRequest(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 0x5A),
	}, &st, cfg(), 0)
	f := wantResult(t, b, 0, protocol.ResultOK)
	if f.Type != protocol.TypeRsp || f.Dev != protocol.DevSystem || f.Cmd != protocol.CmdSystemPing || f.Seq != 0x5A {
		t.Fatalf("reply = %+v", f)
	}
	if f.Len != 1 {
		t.Fatalf("ping reply Len = %d, want 1", f.Len)
	}
}

// 验证 SetTelemetry 的 0/1 开关分别关闭/开启 st.TelemetryEnabled。
func TestSetTelemetry(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 1, 0),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.TelemetryEnabled {
		t.Fatal("telemetry not disabled")
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetTelemetry, 2, 1),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if !st.TelemetryEnabled {
		t.Fatal("telemetry not enabled")
	}
}

// TestLatchedDriveReplaysAcrossBatches 是 Link 核心契约：Drive 被接受后，
// 只要车辆保持 Link+已武装，处理器就在每个批次重放该命令，使 20Hz 上位机
// 连续驱动，而不是 10ms 脉冲夹 40ms 停车。LastDriveMs 只反映最近一次被
// 接受的驾驶帧、不因重放刷新；更新的 Wheel 命令会替换锁存的 Drive。
func TestLatchedDriveReplaysAcrossBatches(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 100)
	if b.Host.LastDriveMs != 100 {
		t.Fatalf("after SetReady LastDriveMs = %d, want 100", b.Host.LastDriveMs)
	}
	if b.Host.DriveSet || b.Host.WheelSet {
		t.Fatalf("no drive is latched yet: %+v", b.Host)
	}

	// 0xEC 作为 int8 是 -20。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 40, 0xEC),
	}, &st, cfg(), 300)
	if !b.Host.DriveSet || b.Host.Throttle != 40 || b.Host.Turn != -20 || b.Host.LastDriveMs != 300 {
		t.Fatalf("drive batch host = %+v", b.Host)
	}

	// 空批次仍会重放锁存命令；时间戳是最后一条被接受的驾驶，不是重放时刻。
	b = h.HandleBatch(nil, &st, cfg(), 700)
	if !b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 40 || b.Host.Turn != -20 {
		t.Fatalf("empty batch did not replay drive: %+v", b.Host)
	}
	if b.Host.LastDriveMs != 300 {
		t.Fatalf("empty batch LastDriveMs = %d, want 300", b.Host.LastDriveMs)
	}

	// 0xE2 作为 int8 是 -30。Wheel 命令替换锁存的 Drive。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisWheel, 4, 30, 0xE2),
	}, &st, cfg(), 900)
	if !b.Host.WheelSet || b.Host.DriveSet || b.Host.Left != 30 || b.Host.Right != -30 {
		t.Fatalf("wheel batch host = %+v", b.Host)
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 5),
	}, &st, cfg(), 1000)
	if !b.Host.WheelSet || b.Host.DriveSet || b.Host.Left != 30 || b.Host.Right != -30 {
		t.Fatalf("empty batch did not replay wheel: %+v", b.Host)
	}
	if b.Host.LastDriveMs != 900 {
		t.Fatalf("replay LastDriveMs = %d, want 900", b.Host.LastDriveMs)
	}
}

// TestStopClearsLatchedDrive 验证两种 Stop 都清除锁存（及同批主机驾驶），
// 后续空批次不再产生运动；LastDriveMs 保留原值供安全宽限计时。
func TestStopClearsLatchedDrive(t *testing.T) {
	cases := []struct {
		name string
		stop protocol.Frame
	}{
		{"SystemStop", req(protocol.DevSystem, protocol.CmdSystemStop, 3)},
		{"ChassisStop", req(protocol.DevChassis, protocol.CmdChassisStop, 3)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevChassis, protocol.CmdChassisDrive, 1, 50, 10),
			}, &st, cfg(), 100)

			b := h.HandleBatch([]protocol.Frame{tc.stop}, &st, cfg(), 200)
			wantResult(t, b, 0, protocol.ResultOK)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("stop leaked a drive: %+v", b.Host)
			}
			if st.Armed {
				t.Fatal("stop should disarm")
			}

			b = h.HandleBatch(nil, &st, cfg(), 300)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("latched drive survived stop: %+v", b.Host)
			}
			if b.Host.LastDriveMs != 100 {
				t.Fatalf("LastDriveMs = %d, want 100", b.Host.LastDriveMs)
			}
		})
	}
}

// TestDisarmAndModeChangeClearLatchedDrive 覆盖其余清除路径：SetReady(false)、
// SetMode（离开或重新进入 Link），以及 comm 之外发生的解除武装/退出
// （control.UpdateSafety 的 Link 超时）。
func TestDisarmAndModeChangeClearLatchedDrive(t *testing.T) {
	cases := []struct {
		name   string
		change protocol.Frame
	}{
		{"SetReadyFalse", req(protocol.DevSystem, protocol.CmdSystemSetReady, 4, 0)},
		{"SetModeManual", req(protocol.DevSystem, protocol.CmdSystemSetMode, 5, byte(control.ModeManual))},
		{"SetModeLink", req(protocol.DevSystem, protocol.CmdSystemSetMode, 6, byte(control.ModeLink))},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 60, 20),
			}, &st, cfg(), 100)

			b := h.HandleBatch([]protocol.Frame{tc.change}, &st, cfg(), 200)
			wantResult(t, b, 0, protocol.ResultOK)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("transition leaked a drive: %+v", b.Host)
			}

			b = h.HandleBatch(nil, &st, cfg(), 300)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("latched drive survived transition: %+v", b.Host)
			}
		})
	}

	// Link 超时：control.UpdateSafety 在两次调用之间把状态改为未武装 Manual，
	// 处理器在下一批观察到并清除锁存。
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 0)
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 60, 20),
	}, &st, cfg(), 100)
	st.Armed = false
	st.Mode = control.ModeManual
	b := h.HandleBatch(nil, &st, cfg(), 700)
	if b.Host.DriveSet || b.Host.WheelSet {
		t.Fatalf("latched drive survived Link timeout: %+v", b.Host)
	}
}

// TestStopClearsEarlierActions 是安全顺序回归：应用层先 ApplyDrive（未武装
// 时舵机回中）再 ApplyAction，所以同批中排在 Stop 之前的动作必须丢弃，
// 否则会在安全回中之后再次转动舵机（AkeMan 上还会重新锁存主机覆盖）。
// 与 TestActionAfterStopDiscarded 一起覆盖 stop-wins 的两个方向。
func TestStopClearsEarlierActions(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 1, 45),
		req(protocol.DevSystem, protocol.CmdSystemStop, 2),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.ActionN != 0 {
		t.Fatalf("action survived stop in the same batch: %+v", b.Actions[:b.ActionN])
	}
}

// TestActionAfterStopDiscarded 固化 stop-wins 契约：Stop 之后的帧虽被接受
// （各命令本身合法），但它们追加的动作也必须被丢弃，整批不得执行任何动作。
func TestActionAfterStopDiscarded(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemStop, 1),
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 2, 45),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.ActionN != 0 {
		t.Fatalf("post-stop action survived: %+v", b.Actions[:b.ActionN])
	}

	// 对照：不含 Stop 的批次仍正常产生动作。
	b = NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 3, 45),
	}, &st, cfg(), 10)
	wantResult(t, b, 0, protocol.ResultOK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionSteeringAngle, A: 45}) {
		t.Fatalf("non-stop batch action missing: %+v", b.Actions[:b.ActionN])
	}
}

// TestModeAndArmTransitionsClearEarlierActions 覆盖其余 clearActions 调用点：
// SetReady(false)、通过 SetMode 离开 Link，以及 Link 中未武装时有序
// SetReady(true)。
func TestModeAndArmTransitionsClearEarlierActions(t *testing.T) {
	cases := []struct {
		name   string
		frames []protocol.Frame
	}{
		{
			"SetReadyFalse",
			[]protocol.Frame{
				req(protocol.DevSteering, protocol.CmdSteeringAngle, 3, 45),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 4, 0),
			},
		},
		{
			"SetModeManual",
			[]protocol.Frame{
				req(protocol.DevSteering, protocol.CmdSteeringAngle, 3, 45),
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 4, byte(control.ModeManual)),
			},
		},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			b := h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)
			for i := 0; i < b.ReplyN; i++ {
				wantResult(t, b, i, protocol.ResultOK)
			}
			b = h.HandleBatch(tc.frames, &st, cfg(), 100)
			wantResult(t, b, 0, protocol.ResultOK)
			wantResult(t, b, 1, protocol.ResultOK)
			if b.ActionN != 0 {
				t.Fatalf("action survived transition: %+v", b.Actions[:b.ActionN])
			}
		})
	}

	// SetReady(true) 仅在 Link 中未武装时有效；该状态下已接受的执行器动作
	// 不得在本批武装车辆后继续执行。
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
	}, &st, cfg(), 0)
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 2, 45),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 3, 1),
	}, &st, cfg(), 100)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.ActionN != 0 {
		t.Fatalf("action survived arm: %+v", b.Actions[:b.ActionN])
	}
}

// TestStopClearsEarlierDriveInSameBatch 是陈旧驾驶回归：同一批“驾驶→Stop→
// 重新武装”结束后 Batch.Host 不得残留驾驶，后续无驾驶命令的批次也不得动。
func TestStopClearsEarlierDriveInSameBatch(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 0)

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 60, 20),
		req(protocol.DevSystem, protocol.CmdSystemStop, 4),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 5, 1),
	}, &st, cfg(), 100)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if !st.Armed || st.Mode != control.ModeLink {
		t.Fatalf("re-arm failed: mode=%v armed=%v", st.Mode, st.Armed)
	}
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
		t.Fatalf("stale drive survived stop: %+v", b.Host)
	}

	// 后续批次不含驾驶命令：不得产生驾驶，但持久化的链路时间戳仍保持连接。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 6),
	}, &st, cfg(), 200)
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 {
		t.Fatalf("idle batch yielded drive: %+v", b.Host)
	}
	if b.Host.LastDriveMs != 100 {
		t.Fatalf("LastDriveMs = %d, want 100", b.Host.LastDriveMs)
	}
}

// TestChassisStopClearsEarlierWheelInSameBatch 覆盖 Chassis.Stop 调用点，
// 以及 Wheel 路径的陈旧驾驶清除。
func TestChassisStopClearsEarlierWheelInSameBatch(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, cfg(), 0)

	// 0xD8 作为 int8 是 -40。
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisWheel, 3, 40, 0xD8),
		req(protocol.DevChassis, protocol.CmdChassisStop, 4),
	}, &st, cfg(), 100)
	wantResult(t, b, 0, protocol.ResultOK)
	wantResult(t, b, 1, protocol.ResultOK)
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
		t.Fatalf("stale wheel survived stop: %+v", b.Host)
	}
	if st.Armed {
		t.Fatal("chassis stop should disarm")
	}
}

// TestModeAndArmTransitionsClearEarlierDriveInSameBatch 检查其余清除调用点：
// 通过 SetMode 离开 Link、重新进入 Link、有序 SetReady(false) 都会丢弃同批
// 更早接受的驾驶命令。
func TestModeAndArmTransitionsClearEarlierDriveInSameBatch(t *testing.T) {
	cases := []struct {
		name   string
		change protocol.Frame
	}{
		{"SetModeManual", req(protocol.DevSystem, protocol.CmdSystemSetMode, 4, byte(control.ModeManual))},
		{"SetModeLink", req(protocol.DevSystem, protocol.CmdSystemSetMode, 4, byte(control.ModeLink))},
		{"SetReadyFalse", req(protocol.DevSystem, protocol.CmdSystemSetReady, 4, 0)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
				req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
			}, &st, cfg(), 0)

			// 0xF1 作为 int8 是 -15。
			b := h.HandleBatch([]protocol.Frame{
				req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 70, 0xF1),
				tc.change,
			}, &st, cfg(), 100)
			wantResult(t, b, 0, protocol.ResultOK)
			wantResult(t, b, 1, protocol.ResultOK)
			if st.Armed {
				t.Fatal("transition should disarm")
			}
			if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
				t.Fatalf("stale drive survived transition: %+v", b.Host)
			}
		})
	}
}

// 验证单批最多处理 4 帧：第 5 帧不产生响应，前 4 个响应按输入顺序排列。
func TestBatchCapsAtFourFrames(t *testing.T) {
	st := control.NewState(cfg())
	frames := []protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 1),
		req(protocol.DevSystem, protocol.CmdSystemPing, 2),
		req(protocol.DevSystem, protocol.CmdSystemPing, 3),
		req(protocol.DevSystem, protocol.CmdSystemPing, 4),
		req(protocol.DevSystem, protocol.CmdSystemPing, 5),
	}
	b := NewHandler().HandleBatch(frames, &st, cfg(), 0)
	if b.ReplyN != 4 {
		t.Fatalf("ReplyN = %d, want 4", b.ReplyN)
	}
	for i := 0; i < 4; i++ {
		if got := b.Replies[i].Frame.Seq; got != uint8(i+1) {
			t.Fatalf("reply %d Seq = %d", i, got)
		}
	}
}

// 验证非请求帧（TypeEvt）被忽略：不产生响应也不产生动作。
func TestIgnoresNonRequestFrames(t *testing.T) {
	st := control.NewState(cfg())
	f := protocol.NewFrame(protocol.TypeEvt, protocol.DevSystem, protocol.CmdEvtTelemetry, 1, make([]byte, 16))
	b := NewHandler().HandleBatch([]protocol.Frame{f}, &st, cfg(), 0)
	if b.ReplyN != 0 || b.ActionN != 0 {
		t.Fatalf("non-request produced replies=%d actions=%d", b.ReplyN, b.ActionN)
	}
}

// TestHandleBatchDoesNotAllocate 强制热路径零分配契约：一批混合命令调用
// HandleBatch 不得触发堆分配。
func TestHandleBatchDoesNotAllocate(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	c := cfg()
	frames := []protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
		req(protocol.DevChassis, protocol.CmdChassisDrive, 3, 50, 10),
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 4, 0, 1, 0, 2, 0, 3),
	}
	if n := testing.AllocsPerRun(100, func() {
		b := h.HandleBatch(frames, &st, c, 100)
		_ = b
	}); n != 0 {
		t.Fatalf("HandleBatch allocated %v times per run", n)
	}
}

// 验证没有转向舵机的车型（Arcade）上，三条转向执行器命令都返回
// ResultUnsupported 且不产生动作；车型能力检查优先于武装状态。
func TestSteeringUnsupportedWithoutServo(t *testing.T) {
	c := bareCfg()
	st := control.NewState(c)
	h := NewHandler()
	frames := []protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 1, 45),
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 2, 0x05, 0xDC),
		req(protocol.DevSteering, protocol.CmdSteeringCenter, 3),
	}
	b := h.HandleBatch(frames, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultUnsupported)
	}
	if b.ActionN != 0 {
		t.Fatalf("unsupported steering emitted %d actions", b.ActionN)
	}

	// 即使已武装，无舵机车型仍应报 Unsupported（而非 Busy 或 OK）。
	st.Armed = true
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringAngle, 4, 45),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if b.ActionN != 0 {
		t.Fatalf("armed unsupported steering emitted %d actions", b.ActionN)
	}
}

// 验证没有 IMU 的车型上 IMU.ResetYaw 返回 ResultUnsupported 且不产生动作；
// 只读的 ReadYaw 仍然允许。
func TestIMUResetUnsupportedWithoutIMU(t *testing.T) {
	c := bareCfg()
	st := control.NewState(c)
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevIMU, protocol.CmdIMUResetYaw, 1),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultUnsupported)
	if b.ActionN != 0 {
		t.Fatalf("unsupported yaw reset emitted %d actions", b.ActionN)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevIMU, protocol.CmdIMUReadYaw, 2),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultOK)
}

// 验证 SetPID 的增益范围 [0,10000]（×1000）：越界返回 BadParam、状态与
// 动作均不变；边界 0 与 10000 被接受。
func TestPIDGainRangeValidation(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	orig := st.PID
	h := NewHandler()

	bad := [][6]byte{
		{0xFF, 0xFF, 0, 2, 0, 3}, // Kp = -1
		{0, 1, 0x27, 0x11, 0, 3}, // Ki = 10001
		{0, 1, 0, 2, 0xFF, 0xFF}, // Kd = -1
	}
	for i, p := range bad {
		b := h.HandleBatch([]protocol.Frame{
			req(protocol.DevChassis, protocol.CmdChassisSetPID, byte(i+1), p[:]...),
		}, &st, c, 0)
		wantResult(t, b, 0, protocol.ResultBadParam)
		if b.ActionN != 0 {
			t.Fatalf("case %d: rejected PID emitted %d actions", i, b.ActionN)
		}
		if st.PID != orig {
			t.Fatalf("case %d: PID changed to %+v", i, st.PID)
		}
	}

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetPID, 4, 0, 0, 0x27, 0x10, 0, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.PID.Kp != 0 || st.PID.Ki != 10000 || st.PID.Kd != 0 {
		t.Fatalf("boundary PID = %+v", st.PID)
	}
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ActionSetPID, A: 0, B: 10000, C: 0}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// 验证 Steering.SetPulse 把线上 µs 夹到 cfg.Servo 端点对应的 µs 范围：
// 3000µs→2500µs 上限、100µs→500µs 下限，Action.A 始终为 ns。
func TestSteeringPulseClampsToServoRange(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 1, 0x0B, 0xB8), // 3000µs，超上限
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 2, 0x00, 0x64), // 100µs，低于下限
		req(protocol.DevSteering, protocol.CmdSteeringPulse, 3, 0x09, 0xC4), // 2500µs，恰为上限
	}, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	want := []Action{
		{Kind: ActionSteeringPulse, A: 2_500_000},
		{Kind: ActionSteeringPulse, A: 500_000},
		{Kind: ActionSteeringPulse, A: 2_500_000},
	}
	if b.ActionN != len(want) {
		t.Fatalf("ActionN = %d, want %d", b.ActionN, len(want))
	}
	for i := range want {
		if b.Actions[i] != want[i] {
			t.Fatalf("action %d = %+v, want %+v", i, b.Actions[i], want[i])
		}
	}
}

// 验证 Batch.Stop 只在 System.Stop/Chassis.Stop 被接受时置位；车辆已处于
// FailsafeDisarmed 时重复 Stop 仍置位，普通命令不置位。
func TestBatchStopFlag(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemPing, 1),
	}, &st, c, 0)
	if b.Stop {
		t.Fatal("ping batch must not set Stop")
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemStop, 2),
	}, &st, c, 10)
	wantResult(t, b, 0, protocol.ResultOK)
	if !b.Stop {
		t.Fatal("System.Stop must set Batch.Stop")
	}

	// 已锁存 Disarmed 的车辆重复 Stop：仍要置位，应用层据此清除主机覆盖。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisStop, 3),
	}, &st, c, 20)
	wantResult(t, b, 0, protocol.ResultOK)
	if !b.Stop {
		t.Fatal("repeated Chassis.Stop must set Batch.Stop")
	}
	if !st.Failsafe || st.Reason != control.FailsafeDisarmed {
		t.Fatalf("stop latch lost: %+v", st.Safety)
	}
}

// 验证 Status flags 的 bit4 反映 cfg.HasIMU 能力、bit3 保持 0。
func TestStatusIMUBit(t *testing.T) {
	withIMU := cfg()
	st := control.NewState(withIMU)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemStatus, 1),
	}, &st, withIMU, 0)
	f := wantResult(t, b, 0, protocol.ResultOK)
	if f.Payload[4]&(1<<4) == 0 {
		t.Fatalf("HasIMU config must set bit4: %08b", f.Payload[4])
	}
	if f.Payload[4]&(1<<3) != 0 {
		t.Fatalf("bit3 must stay 0: %08b", f.Payload[4])
	}

	noIMU := bareCfg()
	st = control.NewState(noIMU)
	b = NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemStatus, 2),
	}, &st, noIMU, 0)
	f = wantResult(t, b, 0, protocol.ResultOK)
	if f.Payload[4]&(1<<4) != 0 {
		t.Fatalf("no-IMU config must keep bit4 0: %08b", f.Payload[4])
	}
}

// TestSpeedLoopTuningCommands 验证编码器速度环三条调参命令在未武装时生效：
// SetSpeedPID 写入速度环系数，SetClosedLoop 切换闭环开关，SetMaxPulses
// 写入左右量程；它们直接修改 control.State，不产生硬件动作。
func TestSpeedLoopTuningCommands(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()

	// Kp=500 (0x01F4), Ki=800 (0x0320), Kd=0。
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetSpeedPID, 1, 0x01, 0xF4, 0x03, 0x20, 0, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if kp, ki, kd := st.Speed.PID(); kp != 500 || ki != 800 || kd != 0 {
		t.Fatalf("speed PID = (%d,%d,%d), want (500,800,0)", kp, ki, kd)
	}
	if b.ActionN != 0 {
		t.Fatalf("speed PID emitted %d hardware actions", b.ActionN)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetClosedLoop, 2, 1),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if !st.Speed.Enabled() {
		t.Fatal("SetClosedLoop(1) did not enable the speed loop")
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetClosedLoop, 3, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if st.Speed.Enabled() {
		t.Fatal("SetClosedLoop(0) did not disable the speed loop")
	}

	// 左 400 (0x0190)，右 380 (0x017C)。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetMaxPulses, 4, 0x01, 0x90, 0x01, 0x7C),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultOK)
	if l, r := st.Speed.MaxPulses(); l != 400 || r != 380 {
		t.Fatalf("max pulses = (%d,%d), want (400,380)", l, r)
	}
}

// TestSpeedLoopTuningRequiresPermTune 验证武装中（Link 之外）三条速度环
// 命令都返回 Busy，且状态不被修改。
func TestSpeedLoopTuningRequiresPermTune(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	st.Armed = true
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetSpeedPID, 1, 0, 1, 0, 2, 0, 3),
		req(protocol.DevChassis, protocol.CmdChassisSetClosedLoop, 2, 0),
		req(protocol.DevChassis, protocol.CmdChassisSetMaxPulses, 3, 0, 1, 0, 2),
	}, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultBusy)
	}
	if !st.Speed.Enabled() == false {
		// 默认 Enabled=false；Busy 分支不得把它改成 true。
		t.Fatal("rejected SetClosedLoop changed state")
	}
	if kp, ki, kd := st.Speed.PID(); kp != 0 || ki != 0 || kd != 0 {
		t.Fatalf("rejected speed PID changed state: (%d,%d,%d)", kp, ki, kd)
	}
	if l, r := st.Speed.MaxPulses(); l != 370 || r != 370 {
		t.Fatalf("rejected max pulses changed state: (%d,%d)", l, r)
	}
}

// TestSpeedLoopTuningAllowedInLinkArmed 验证 Link 例外：已武装时仍可调速度环。
func TestSpeedLoopTuningAllowedInLinkArmed(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DevSystem, protocol.CmdSystemSetMode, 1, byte(control.ModeLink)),
		req(protocol.DevSystem, protocol.CmdSystemSetReady, 2, 1),
	}, &st, c, 0)
	if !st.Armed || st.Mode != control.ModeLink {
		t.Fatalf("setup failed: mode=%v armed=%v", st.Mode, st.Armed)
	}
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetSpeedPID, 3, 0, 2, 0, 3, 0, 4),
		req(protocol.DevChassis, protocol.CmdChassisSetClosedLoop, 4, 0),
		req(protocol.DevChassis, protocol.CmdChassisSetMaxPulses, 5, 0, 10, 0, 20),
	}, &st, c, 10)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultOK)
	}
	if kp, ki, kd := st.Speed.PID(); kp != 2 || ki != 3 || kd != 4 {
		t.Fatalf("speed PID = (%d,%d,%d)", kp, ki, kd)
	}
	if st.Speed.Enabled() {
		t.Fatal("SetClosedLoop(0) should disable")
	}
	if l, r := st.Speed.MaxPulses(); l != 10 || r != 20 {
		t.Fatalf("max pulses = (%d,%d)", l, r)
	}
}

// TestSpeedLoopBadParams 验证长度不足、增益越界、开关非 0/1、量程为 0 都
// 返回 BadParam，且不产生动作。
func TestSpeedLoopBadParams(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetSpeedPID, 1, 0, 1, 0, 2, 0),
		req(protocol.DevChassis, protocol.CmdChassisSetClosedLoop, 2, 2),
		req(protocol.DevChassis, protocol.CmdChassisSetMaxPulses, 3, 0, 0, 0, 1),
	}, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.ResultBadParam)
	}
	// 负增益：0xFFFF = -1。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DevChassis, protocol.CmdChassisSetSpeedPID, 4, 0xFF, 0xFF, 0, 2, 0, 3),
		req(protocol.DevChassis, protocol.CmdChassisSetMaxPulses, 5, 0, 0, 0, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.ResultBadParam)
	wantResult(t, b, 1, protocol.ResultBadParam)
	if b.ActionN != 0 {
		t.Fatalf("bad speed params emitted %d actions", b.ActionN)
	}
}
