package comm

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

// cfg 是共享测试配置：速度档上限 90%，允许进入 Offboard，并声明 AkeMan 形态的
// 转向舵机（行程 500..2500µs）与 IMU，使执行器命令能通过能力检查。
func cfg() control.Config {
	return control.Config{
		MaxLevel: 90,
		Caps: control.CAP_OFFBOARD | control.CAP_LINE |
			control.CAP_STEER_SERVO | control.CAP_GIMBAL |
			control.CAP_IMU | control.CAP_ENCODERS | control.CAP_SONAR_SERVO,
		DefaultSteer: control.STEER_ACKERMANN,
		SteerServo: control.ServoConfig{
			MinPulseUs: 500,
			MidPulseUs: 1500,
			MaxPulseUs: 2500,
		},
	}
}

// bareCfg 是 Arcade 形态配置：没有转向舵机与 IMU，用于能力检查测试。
func bareCfg() control.Config {
	c := cfg()
	c.Caps &^= control.CAP_STEER_SERVO | control.CAP_GIMBAL | control.CAP_IMU
	c.DefaultSteer = control.STEER_ARCADE
	c.SteerServo = control.ServoConfig{}
	return c
}

// req 构造一个带可选载荷的请求帧（TYPE_REQ）。
func req(dev, cmd, seq uint8, payload ...byte) protocol.Frame {
	return protocol.NewFrame(protocol.TYPE_REQ, dev, cmd, seq, payload)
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
	b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, 1, nil)}, &st, cfg(), 0)
	if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] != protocol.RESULT_OK {
		t.Fatalf("%+v", b)
	}
	if st.Armed {
		t.Fatal("stop should disarm")
	}
}

// 验证非 Offboard 模式下即使已武装，Drive 也被拒绝。
func TestDriveOnlyInLink(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	st.Mode = control.MODE_RC
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 2, []byte{50, 10})}, &st, cfg(), 0)
	if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] == protocol.RESULT_OK {
		t.Fatal("drive should be rejected outside Link")
	}
}

// 验证同一批内 SetMode(MODE_OFFBOARD) → SetReady(true) → Drive 的完整链路生效。
func TestLinkArmAndDrive(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	frames := []protocol.Frame{
		protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, []byte{byte(control.MODE_OFFBOARD)}),
		protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, []byte{1}),
		protocol.NewFrame(protocol.TYPE_REQ, protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 3, []byte{50, 10}),
	}
	b := h.HandleBatch(frames, &st, cfg(), 100)
	if st.Mode != control.MODE_OFFBOARD || !st.Armed || !b.Host.DriveSet || b.Host.Throttle != 50 || b.Host.Turn != 10 {
		t.Fatalf("st=%+v batch=%+v", st, b)
	}
}

// TestDriveInLinkRequiresArmed 覆盖驾驶权限的 Link 条件：仅进入 Offboard 仍保持
// 未武装，Drive 必须被拒绝（RESULT_NOT_ARMED），且不得设置 Host.DriveSet。
func TestDriveInLinkRequiresArmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 2, 50, 10),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_NOT_ARMED)
	if st.Mode != control.MODE_OFFBOARD || st.Armed {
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
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_WHEEL, 1, 30, 40)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	if b.Host.WheelSet {
		t.Fatal("rejected wheel must not set Host.WheelSet")
	}

	// 已进入 Offboard 但未武装：报 NotArmed。
	st = control.NewState(cfg())
	h := NewHandler()
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_WHEEL, 2, 30, 40),
	}, &st, cfg(), 0)
	wantResult(t, b, 1, protocol.RESULT_NOT_ARMED)
	if b.Host.WheelSet {
		t.Fatal("disarmed wheel must not set Host.WheelSet")
	}

	// Link + 已武装：接受；0xE2 作为 int8 是 -30。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 3, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_WHEEL, 4, 30, 0xE2),
	}, &st, cfg(), 10)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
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
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_STOP, 1)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.Armed {
		t.Fatal("chassis stop should disarm")
	}
}

// 验证 Link 之外 SetReady(true) 被拒绝（NotArmed）且不会武装车辆。
func TestSetReadyOutsideLinkRejected(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 1, 1)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_NOT_ARMED)
	if st.Armed {
		t.Fatal("SetReady outside Link must not arm")
	}
}

// TestSetReadyClearsLinkLost 验证 Offboard 中武装会清除锁存的 LinkLost 故障，
// 并刷新链路存活时间戳。
func TestSetReadyClearsLinkLost(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD))}, &st, cfg(), 0)

	// 模拟锁存的链路超时：control.UpdateSafety 超时后留下这种状态。
	st.Armed = false
	st.Failsafe = true
	st.Reason = control.FAILSAFE_LINK_LOST

	b := h.HandleBatch([]protocol.Frame{req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1)}, &st, cfg(), 500)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if !st.Armed || st.Failsafe || st.Reason != control.FAILSAFE_NONE {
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
	b := NewHandler().HandleBatch([]protocol.Frame{req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 1, 0)}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.Armed {
		t.Fatal("SetReady(false) should disarm")
	}
}

// 验证非 Offboard 已武装时 SetPID 同样直接生效且不额外占用 Action 槽位。
func TestPIDTuningWhileArmedAllowed(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	st.PID = control.NewPID(1, 2, 3, 100)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, 1, 0x03, 0xE8, 0, 2, 0, 3),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.PID.Kp != 1000 || st.PID.Ki != 2 || st.PID.Kd != 3 {
		t.Fatalf("PID not updated while armed: %+v", st.PID)
	}
	if b.ActionN != 0 {
		t.Fatalf("unexpected actions = %+v", b.Actions[:b.ActionN])
	}
}

// 验证未武装时 SetPID 直接更新 st.PID（不再额外占用 Action 队列槽位）。
func TestPIDTuningWhileDisarmed(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, 1, 0x03, 0xE8, 0, 2, 0, 3),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.PID.Kp != 1000 || st.PID.Ki != 2 || st.PID.Kd != 3 {
		t.Fatalf("PID = %+v", st.PID)
	}
	if b.ActionN != 0 {
		t.Fatalf("unexpected actions = %+v", b.Actions[:b.ActionN])
	}
}

// 验证速度档 200 被夹到 cfg.MaxLevel=90（直接写入 st.Level，不再发死动作）。
func TestLevelClampAndAction(t *testing.T) {
	st := control.NewState(cfg())
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_LEVEL, 1, 200),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.Level != cfg().MaxLevel {
		t.Fatalf("level = %d, want %d", st.Level, cfg().MaxLevel)
	}
	if b.ActionN != 0 {
		t.Fatalf("unexpected actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestActuatorTuningWhileArmedAllowed 验证非 Offboard 已武装时舵机、声呐与 IMU 复位同样受理。
func TestActuatorTuningWhileArmedAllowed(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 1, 90),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 2, 0x05, 0xDC),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_CENTER, 3),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_SERVO, 4, 45),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	if b.ActionN != 4 {
		t.Fatalf("ActionN = %d, want 4", b.ActionN)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_IMU, protocol.CMD_IMU_RESET_YAW, 5),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_PULSE, 6, 0x05, 0xDC),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
	if b.ActionN != 2 {
		t.Fatalf("ActionN = %d, want 2", b.ActionN)
	}
}

// 验证未武装时四类执行器命令都生成正确动作，脉宽保持 µs 直通（1500µs）。
func TestActuatorActionsWhileDisarmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 1, 45),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 2, 0x05, 0xDC),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_CENTER, 3),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_SERVO, 4, 60),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	want := []Action{
		{Kind: ACTION_STEERING_ANGLE, A: 45},
		{Kind: ACTION_STEERING_PULSE, A: 1500}, // 线上与动作统一为 µs
		{Kind: ACTION_STEERING_CENTER},
		{Kind: ACTION_SONAR_ANGLE, A: 60},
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
		req(protocol.DEV_IMU, protocol.CMD_IMU_RESET_YAW, 5),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ACTION_RESET_YAW}) {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestReadCommandsAlwaysAccepted 覆盖权限表永远允许的只读/状态命令，
// 且它们不应产生任何动作。
func TestReadCommandsAlwaysAccepted(t *testing.T) {
	st := control.NewState(cfg())
	st.Armed = true
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_READ, 1),
		req(protocol.DEV_LINE, protocol.CMD_LINE_READ, 2),
		req(protocol.DEV_IMU, protocol.CMD_IMU_READ_YAW, 3),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	if b.ActionN != 0 {
		t.Fatalf("reads emitted %d actions", b.ActionN)
	}
}

// TestTuningAllowedInLinkWhileArmed 是 Link 例外：Offboard 中即使已武装，
// 上位机仍可调 PID、速度档、舵机、声呐与 IMU。
func TestTuningAllowedInLinkWhileArmed(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, 3, 0, 1, 0, 2, 0, 3),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_LEVEL, 4, 50),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	if !st.Armed || st.Mode != control.MODE_OFFBOARD {
		t.Fatalf("mode=%v armed=%v", st.Mode, st.Armed)
	}
	if st.PID.Kp != 1 || st.PID.Ki != 2 || st.PID.Kd != 3 || st.Level != 50 {
		t.Fatalf("PID=%+v level=%d", st.PID, st.Level)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 5, 45),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_SERVO, 6, 80),
		req(protocol.DEV_IMU, protocol.CMD_IMU_RESET_YAW, 7),
	}, &st, cfg(), 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	if b.ActionN != 3 ||
		b.Actions[0].Kind != ACTION_STEERING_ANGLE ||
		b.Actions[1].Kind != ACTION_SONAR_ANGLE ||
		b.Actions[2].Kind != ACTION_RESET_YAW {
		t.Fatalf("actions = %+v", b.Actions[:b.ActionN])
	}
}

// TestSetModeExitsLinkAndDisarms：在 Offboard 中模式切换即使已武装也接受，
// 且切换后一律处于未武装状态。
func TestSetModeExitsLinkAndDisarms(t *testing.T) {
	for _, mode := range []control.Mode{control.MODE_RC, control.MODE_AUTO_LINE, control.MODE_AUTO_AVOID} {
		c := cfg()
		c.Caps |= control.CAP_AUTO_AVOID
		st := control.NewState(c)
		h := NewHandler()
		h.HandleBatch([]protocol.Frame{
			req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
			req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
		}, &st, c, 0)
		if st.Mode != control.MODE_OFFBOARD || !st.Armed {
			t.Fatalf("setup failed: mode=%v armed=%v", st.Mode, st.Armed)
		}
		b := h.HandleBatch([]protocol.Frame{
			req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 3, byte(mode)),
		}, &st, c, 0)
		wantResult(t, b, 0, protocol.RESULT_OK)
		if st.Mode != mode || st.Armed {
			t.Fatalf("mode %v: got mode=%v armed=%v", mode, st.Mode, st.Armed)
		}
	}
}

// TestSetModeWhileArmedOutsideLinkDisarms：非 Offboard 已武装时允许切模式，
// 且切换后一律自动撤防并复位控制器（防止切入新模式瞬间窜车）。
func TestSetModeWhileArmedOutsideLinkDisarms(t *testing.T) {
	for _, target := range []control.Mode{control.MODE_AUTO_LINE, control.MODE_OFFBOARD} {
		st := control.NewState(cfg())
		st.Armed = true
		st.Speed.SetTarget(50, 50)
		b := NewHandler().HandleBatch([]protocol.Frame{
			req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(target)),
		}, &st, cfg(), 100)
		wantResult(t, b, 0, protocol.RESULT_OK)
		if st.Mode != target || st.Armed {
			t.Fatalf("target=%v: mode=%v armed=%v, want disarmed in target mode", target, st.Mode, st.Armed)
		}
		if st.Speed.Moving() {
			t.Fatalf("target=%v: SpeedState must be reset on SetMode", target)
		}
	}
}

// 验证缺少 CAP_OFFBOARD 时 SetMode(MODE_OFFBOARD) 返回 Unsupported 且模式不变。
func TestSetModeUnsupportedByConfig(t *testing.T) {
	c := cfg()
	c.Caps &^= control.CAP_OFFBOARD
	st := control.NewState(c)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	if st.Mode != control.MODE_RC {
		t.Fatalf("mode = %v, want Manual", st.Mode)
	}
}

// 验证 cfg.AllowAuto=false 时 SetMode(MODE_AUTO_AVOID) 返回 Unsupported。
func TestSetModeAutoUnsupported(t *testing.T) {
	st := control.NewState(cfg()) // AllowAuto is false
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_AUTO_AVOID)),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	if st.Mode != control.MODE_RC {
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
		req(protocol.DEV_SYSTEM, 0x77, 2),
		req(protocol.DEV_CHASSIS, 0x77, 3),
		req(protocol.DEV_STEERING, 0x77, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_UNKNOWN_CMD)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SONAR, 0x77, 5),
		req(protocol.DEV_LINE, 0x02, 6),
		req(protocol.DEV_IMU, 0x77, 7),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_RESET, 8),
	}, &st, cfg(), 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_UNKNOWN_CMD)
	}
	wantResult(t, b, 3, protocol.RESULT_UNSUPPORTED)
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
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 1, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_WHEEL, 2),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, 3, 0, 1, 0, 2, 0),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 4),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_BAD_PARAM)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 5),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_TELEMETRY, 6),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_LEVEL, 7),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 8, 1),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_BAD_PARAM)
	}

	// 参数取值越界。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 9, 4),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 10, 2),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 11, 181),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_SERVO, 12, 181),
	}, &st, cfg(), 0)
	for i := 0; i < 4; i++ {
		wantResult(t, b, i, protocol.RESULT_BAD_PARAM)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_TELEMETRY, 13, 2),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_PULSE, 14),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_PULSE, 15, 1),
	}, &st, cfg(), 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_BAD_PARAM)
	}
}

// 验证 Status 响应 7 字节布局：[OK, mode, armed, level, flags, caps_hi, caps_lo]；
// Link+已武装时期望 flags = bit0(armed)|bit4(实时 IMUOK)|bit6(Link)，bit3 为 0，尾部携带大端 Caps。
func TestStatusReply(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	st.IMUOK = true
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_LEVEL, 3, 30),
	}, &st, c, 0)

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STATUS, 9),
	}, &st, c, 10)
	f := wantResult(t, b, 0, protocol.RESULT_OK)
	if f.Type != protocol.TYPE_RSP || f.Dev != protocol.DEV_SYSTEM || f.Cmd != protocol.CMD_SYSTEM_STATUS || f.Seq != 9 {
		t.Fatalf("reply header = %+v", f)
	}
	if f.Len != 7 {
		t.Fatalf("status Len = %d, want 7", f.Len)
	}
	want := [6]byte{
		byte(control.MODE_OFFBOARD), 1, 30, 1<<0 | 1<<4 | 1<<6,
		byte(c.Caps >> 8), byte(c.Caps),
	}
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
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 0x5A),
	}, &st, cfg(), 0)
	f := wantResult(t, b, 0, protocol.RESULT_OK)
	if f.Type != protocol.TYPE_RSP || f.Dev != protocol.DEV_SYSTEM || f.Cmd != protocol.CMD_SYSTEM_PING || f.Seq != 0x5A {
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
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_TELEMETRY, 1, 0),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.TelemetryEnabled {
		t.Fatal("telemetry not disabled")
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_TELEMETRY, 2, 1),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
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
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
	}, &st, cfg(), 100)
	if b.Host.LastDriveMs != 100 {
		t.Fatalf("after SetReady LastDriveMs = %d, want 100", b.Host.LastDriveMs)
	}
	if b.Host.DriveSet || b.Host.WheelSet {
		t.Fatalf("no drive is latched yet: %+v", b.Host)
	}

	// 0xEC 作为 int8 是 -20。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 3, 40, 0xEC),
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
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_WHEEL, 4, 30, 0xE2),
	}, &st, cfg(), 900)
	if !b.Host.WheelSet || b.Host.DriveSet || b.Host.Left != 30 || b.Host.Right != -30 {
		t.Fatalf("wheel batch host = %+v", b.Host)
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 5),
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
		{"SystemStop", req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, 3)},
		{"ChassisStop", req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_STOP, 3)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
			}, &st, cfg(), 0)
			h.HandleBatch([]protocol.Frame{
				req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 1, 50, 10),
			}, &st, cfg(), 100)

			b := h.HandleBatch([]protocol.Frame{tc.stop}, &st, cfg(), 200)
			wantResult(t, b, 0, protocol.RESULT_OK)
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
// SetMode（离开或重新进入 Offboard），以及 comm 之外发生的解除武装/退出
// （control.UpdateSafety 的 Offboard 链路超时）。
func TestDisarmAndModeChangeClearLatchedDrive(t *testing.T) {
	cases := []struct {
		name   string
		change protocol.Frame
	}{
		{"SetReadyFalse", req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 4, 0)},
		{"SetModeManual", req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 5, byte(control.MODE_RC))},
		{"SetModeLink", req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 6, byte(control.MODE_OFFBOARD))},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
			}, &st, cfg(), 0)
			h.HandleBatch([]protocol.Frame{
				req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 3, 60, 20),
			}, &st, cfg(), 100)

			b := h.HandleBatch([]protocol.Frame{tc.change}, &st, cfg(), 200)
			wantResult(t, b, 0, protocol.RESULT_OK)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("transition leaked a drive: %+v", b.Host)
			}

			b = h.HandleBatch(nil, &st, cfg(), 300)
			if b.Host.DriveSet || b.Host.WheelSet {
				t.Fatalf("latched drive survived transition: %+v", b.Host)
			}
		})
	}

	// Offboard 链路超时：control.UpdateSafety 在两次调用之间把状态改为未武装 RC，
	// 处理器在下一批观察到并清除锁存。
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
	}, &st, cfg(), 0)
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 3, 60, 20),
	}, &st, cfg(), 100)
	st.Armed = false
	st.Mode = control.MODE_RC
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
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 1, 45),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, 2),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
	if b.ActionN != 0 {
		t.Fatalf("action survived stop in the same batch: %+v", b.Actions[:b.ActionN])
	}
}

// TestActionAfterStopDiscarded 固化 stop-wins 契约：同批中 Stop 之后的修改/动作命令
// 必须返回 RESULT_BUSY 且既不修改状态也不产生动作。
func TestActionAfterStopDiscarded(t *testing.T) {
	st := control.NewState(cfg())
	st.Level = 30
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, 1),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 2, 45),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_LEVEL, 3, 80),
	}, &st, cfg(), 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_BUSY)
	wantResult(t, b, 2, protocol.RESULT_BUSY)
	if b.ActionN != 0 {
		t.Fatalf("post-stop action survived: %+v", b.Actions[:b.ActionN])
	}
	if st.Level != 30 {
		t.Fatalf("post-stop SetLevel mutated state: got %d want 30", st.Level)
	}

	// 对照：不含 Stop 的批次仍正常产生动作。
	b = NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 3, 45),
	}, &st, cfg(), 10)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ACTION_STEERING_ANGLE, A: 45}) {
		t.Fatalf("non-stop batch action missing: %+v", b.Actions[:b.ActionN])
	}
}

// TestModeAndArmTransitionsClearEarlierActions 覆盖其余 clearActions 调用点：
// SetReady(false)、通过 SetMode 离开 Link，以及 Offboard 中未武装时有序
// SetReady(true)。
func TestModeAndArmTransitionsClearEarlierActions(t *testing.T) {
	cases := []struct {
		name   string
		frames []protocol.Frame
	}{
		{
			"SetReadyFalse",
			[]protocol.Frame{
				req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 3, 45),
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 4, 0),
			},
		},
		{
			"SetModeManual",
			[]protocol.Frame{
				req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 3, 45),
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 4, byte(control.MODE_RC)),
			},
		},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			b := h.HandleBatch([]protocol.Frame{
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
			}, &st, cfg(), 0)
			for i := 0; i < b.ReplyN; i++ {
				wantResult(t, b, i, protocol.RESULT_OK)
			}
			b = h.HandleBatch(tc.frames, &st, cfg(), 100)
			wantResult(t, b, 0, protocol.RESULT_OK)
			wantResult(t, b, 1, protocol.RESULT_OK)
			if b.ActionN != 0 {
				t.Fatalf("action survived transition: %+v", b.Actions[:b.ActionN])
			}
		})
	}

	// SetReady(true) 仅在 Offboard 中未武装时有效；该状态下已接受的执行器动作
	// 不得在本批武装车辆后继续执行。
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
	}, &st, cfg(), 0)
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 2, 45),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 3, 1),
	}, &st, cfg(), 100)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
	if b.ActionN != 0 {
		t.Fatalf("action survived arm: %+v", b.Actions[:b.ActionN])
	}
}

// TestStopClearsEarlierDriveInSameBatch 是 stop-wins 回归：同一批“驾驶→Stop→
// 重新武装→驾驶”结束后，Stop 赢过整批（同批后续 SetReady(1)/Drive 均被拒绝且保持
// disarm/无驾驶）；主机必须在下一批重新武装，且不得残留旧驾驶。
func TestStopClearsEarlierDriveInSameBatch(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
	}, &st, cfg(), 0)

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 3, 60, 20),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, 4),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 5, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 6, 80, 0),
	}, &st, cfg(), 100)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
	wantResult(t, b, 2, protocol.RESULT_BUSY)
	wantResult(t, b, 3, protocol.RESULT_NOT_ARMED)
	if !b.Stop || st.Armed || st.Mode != control.MODE_OFFBOARD {
		t.Fatalf("stop-wins violated: stop=%v mode=%v armed=%v", b.Stop, st.Mode, st.Armed)
	}
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
		t.Fatalf("stale drive survived stop: %+v", b.Host)
	}

	// 下一批次显式重新武装，且不含驾驶命令：不得残留旧驾驶。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 7, 1),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 8),
	}, &st, cfg(), 200)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
	if !st.Armed {
		t.Fatal("next batch re-arm failed")
	}
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 {
		t.Fatalf("idle batch yielded drive: %+v", b.Host)
	}
	if b.Host.LastDriveMs != 200 {
		t.Fatalf("LastDriveMs = %d, want 200", b.Host.LastDriveMs)
	}
}

// TestCapabilityGuardsRejectUnsupported 验证无编码器/无 IMU/无超声舵机车型返回 RESULT_UNSUPPORTED。
func TestCapabilityGuardsRejectUnsupported(t *testing.T) {
	c := cfg()
	c.Caps &^= control.CAP_ENCODERS | control.CAP_IMU | control.CAP_SONAR_SERVO
	st := control.NewState(c)
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, 1, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_HEADING_PI, 2, 0, 100, 0, 10, 0, 50),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_SERVO, 3, 90),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_PULSE, 4, 0x05, 0xDC),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	wantResult(t, b, 1, protocol.RESULT_UNSUPPORTED)
	wantResult(t, b, 2, protocol.RESULT_UNSUPPORTED)
	wantResult(t, b, 3, protocol.RESULT_UNSUPPORTED)
}

// TestChassisStopClearsEarlierWheelInSameBatch 覆盖 Chassis.Stop 调用点，
// 以及 Wheel 路径的陈旧驾驶清除。
func TestChassisStopClearsEarlierWheelInSameBatch(t *testing.T) {
	st := control.NewState(cfg())
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
	}, &st, cfg(), 0)

	// 0xD8 作为 int8 是 -40。
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_WHEEL, 3, 40, 0xD8),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_STOP, 4),
	}, &st, cfg(), 100)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
	if b.Host.DriveSet || b.Host.WheelSet || b.Host.Throttle != 0 || b.Host.Turn != 0 || b.Host.Left != 0 || b.Host.Right != 0 {
		t.Fatalf("stale wheel survived stop: %+v", b.Host)
	}
	if st.Armed {
		t.Fatal("chassis stop should disarm")
	}
}

// TestModeAndArmTransitionsClearEarlierDriveInSameBatch 检查其余清除调用点：
// 通过 SetMode 离开 Link、重新进入 Offboard、有序 SetReady(false) 都会丢弃同批
// 更早接受的驾驶命令。
func TestModeAndArmTransitionsClearEarlierDriveInSameBatch(t *testing.T) {
	cases := []struct {
		name   string
		change protocol.Frame
	}{
		{"SetModeManual", req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 4, byte(control.MODE_RC))},
		{"SetModeLink", req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 4, byte(control.MODE_OFFBOARD))},
		{"SetReadyFalse", req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 4, 0)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			st := control.NewState(cfg())
			h := NewHandler()
			h.HandleBatch([]protocol.Frame{
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
				req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
			}, &st, cfg(), 0)

			// 0xF1 作为 int8 是 -15。
			b := h.HandleBatch([]protocol.Frame{
				req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 3, 70, 0xF1),
				tc.change,
			}, &st, cfg(), 100)
			wantResult(t, b, 0, protocol.RESULT_OK)
			wantResult(t, b, 1, protocol.RESULT_OK)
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
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 1),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 2),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 3),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 4),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 5),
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

// 验证非请求帧（TYPE_EVT）被忽略：不产生响应也不产生动作。
func TestIgnoresNonRequestFrames(t *testing.T) {
	st := control.NewState(cfg())
	f := protocol.NewFrame(protocol.TYPE_EVT, protocol.DEV_SYSTEM, protocol.CMD_EVT_TELEMETRY, 1, make([]byte, 16))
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
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 3, 50, 10),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, 4, 0, 1, 0, 2, 0, 3),
	}
	if n := testing.AllocsPerRun(100, func() {
		b := h.HandleBatch(frames, &st, c, 100)
		_ = b
	}); n != 0 {
		t.Fatalf("HandleBatch allocated %v times per run", n)
	}
}

// 验证没有转向舵机的车型（Arcade）上，三条转向执行器命令都返回
// RESULT_UNSUPPORTED 且不产生动作；车型能力检查优先于武装状态。
func TestSteeringUnsupportedWithoutServo(t *testing.T) {
	c := bareCfg()
	st := control.NewState(c)
	h := NewHandler()
	frames := []protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 1, 45),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 2, 0x05, 0xDC),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_CENTER, 3),
	}
	b := h.HandleBatch(frames, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_UNSUPPORTED)
	}
	if b.ActionN != 0 {
		t.Fatalf("unsupported steering emitted %d actions", b.ActionN)
	}

	// 即使已武装，无舵机车型仍应报 Unsupported（而非 Busy 或 OK）。
	st.Armed = true
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 4, 45),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	if b.ActionN != 0 {
		t.Fatalf("armed unsupported steering emitted %d actions", b.ActionN)
	}
}

// 验证没有 IMU 的车型上 IMU.ResetYaw 返回 RESULT_UNSUPPORTED 且不产生动作；
// 只读的 ReadYaw 仍然允许。
func TestIMUResetUnsupportedWithoutIMU(t *testing.T) {
	c := bareCfg()
	st := control.NewState(c)
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_IMU, protocol.CMD_IMU_RESET_YAW, 1),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	if b.ActionN != 0 {
		t.Fatalf("unsupported yaw reset emitted %d actions", b.ActionN)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_IMU, protocol.CMD_IMU_READ_YAW, 2),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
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
			req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, byte(i+1), p[:]...),
		}, &st, c, 0)
		wantResult(t, b, 0, protocol.RESULT_BAD_PARAM)
		if b.ActionN != 0 {
			t.Fatalf("case %d: rejected PID emitted %d actions", i, b.ActionN)
		}
		if st.PID != orig {
			t.Fatalf("case %d: PID changed to %+v", i, st.PID)
		}
	}

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_PID, 4, 0, 0, 0x27, 0x10, 0, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.PID.Kp != 0 || st.PID.Ki != 10000 || st.PID.Kd != 0 {
		t.Fatalf("boundary PID = %+v", st.PID)
	}
	if b.ActionN != 0 {
		t.Fatalf("unexpected actions = %+v", b.Actions[:b.ActionN])
	}
}

func TestHandleBatchWithStopIntoPreservesAll4Replies(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	control.SetMode(&st, c, control.MODE_OFFBOARD, 0)
	control.Arm(&st)
	h := NewHandler()

	frames := []protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 11),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 12),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 13),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 14, 30, 0),
	}
	extraStop := req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_STOP, 99)

	var b Batch
	h.HandleBatchWithStopInto(&b, frames, extraStop, true, &st, c, 100)
	if !b.Stop || st.Armed || b.Host.DriveSet {
		t.Fatalf("expected extraStop to win batch: stop=%v armed=%v host=%+v", b.Stop, st.Armed, b.Host)
	}
	if b.ReplyN != 5 {
		t.Fatalf("expected all 4 normal replies + 1 extraStop reply = 5, got %d", b.ReplyN)
	}
	wantSeqs := []uint8{11, 12, 13, 14, 99}
	for i, ws := range wantSeqs {
		if !b.Replies[i].Valid || b.Replies[i].Frame.Seq != ws {
			t.Fatalf("reply[%d] = %+v, want seq=%d", i, b.Replies[i], ws)
		}
	}
}

// 验证 Steering.SetPulse 把线上 µs 夹到 cfg.SteerServo 端点对应的 µs 范围：
// 3000µs→2500µs 上限、100µs→500µs 下限，Action.A 保持 µs。
func TestSteeringPulseClampsToServoRange(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 1, 0x0B, 0xB8), // 3000µs，超上限
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 2, 0x00, 0x64), // 100µs，低于下限
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 3, 0x09, 0xC4), // 2500µs，恰为上限
	}, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	want := []Action{
		{Kind: ACTION_STEERING_PULSE, A: 2500},
		{Kind: ACTION_STEERING_PULSE, A: 500},
		{Kind: ACTION_STEERING_PULSE, A: 2500},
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

// 验证 Sonar.SetPulse 夹到 cfg.SonarServo（零值归一化为 500–2500µs），且不套用转向舵机 cfg.SteerServo 端点。
func TestSonarPulseClampsToScanServoRange(t *testing.T) {
	c := bareCfg()
	c.Caps |= control.CAP_SONAR_SERVO
	st := control.NewState(c)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_PULSE, 1, 0x05, 0xDC), // 1500µs
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_PULSE, 2, 0x0B, 0xB8), // 3000µs
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_PULSE, 3, 0x00, 0x64), // 100µs
	}, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	want := []Action{
		{Kind: ACTION_SONAR_PULSE, A: 1500},
		{Kind: ACTION_SONAR_PULSE, A: 2500},
		{Kind: ACTION_SONAR_PULSE, A: 500},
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
// FAILSAFE_DISARMED 时重复 Stop 仍置位，普通命令不置位。
func TestBatchStopFlag(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_PING, 1),
	}, &st, c, 0)
	if b.Stop {
		t.Fatal("ping batch must not set Stop")
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STOP, 2),
	}, &st, c, 10)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if !b.Stop {
		t.Fatal("System.Stop must set Batch.Stop")
	}

	// 已锁存 Disarmed 的车辆重复 Stop：仍要置位，应用层据此清除主机覆盖。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_STOP, 3),
	}, &st, c, 20)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if !b.Stop {
		t.Fatal("repeated Chassis.Stop must set Batch.Stop")
	}
	if !st.Failsafe || st.Reason != control.FAILSAFE_DISARMED {
		t.Fatalf("stop latch lost: %+v", st.Safety)
	}
}

// 验证 Status flags 的 bit4 反映实时 st.IMUOK 运行态（而非静态能力位）、bit3 保持 0。
func TestStatusIMUBit(t *testing.T) {
	withIMU := cfg()
	st := control.NewState(withIMU)
	// 未同步 IMUOK（默认 false，例如 MPU 未插或掉线）时 bit4 必须为 0
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STATUS, 1),
	}, &st, withIMU, 0)
	f := wantResult(t, b, 0, protocol.RESULT_OK)
	if f.Payload[4]&(1<<4) != 0 {
		t.Fatalf("unhealthy IMU must keep bit4 0: %08b", f.Payload[4])
	}
	if f.Payload[4]&(1<<3) != 0 {
		t.Fatalf("bit3 must stay 0: %08b", f.Payload[4])
	}

	// 运行态 IMUOK=true 时 bit4 置 1
	st.IMUOK = true
	b = NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_STATUS, 2),
	}, &st, withIMU, 0)
	f = wantResult(t, b, 0, protocol.RESULT_OK)
	if f.Payload[4]&(1<<4) == 0 {
		t.Fatalf("live st.IMUOK=true must set bit4: %08b", f.Payload[4])
	}
}

// 验证 P0-5 修复：同批发生 SetMode/SetReady 状态跳变后，后续延迟 Action 回 RESULT_BUSY 且不入队，
// 保证上位机收到 RESULT_OK 的延迟动作一定被应用层执行。
func TestStateChangeRejectsSubsequentActionsInSameBatch(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
	}, &st, c, 0)

	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 3, 45),
		req(protocol.DEV_SONAR, protocol.CMD_SONAR_SET_SERVO, 4, 90),
	}, &st, c, 10)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_BUSY)
	wantResult(t, b, 2, protocol.RESULT_BUSY)
	if b.ActionN != 0 {
		t.Fatalf("actions after SetReady in same batch must be 0, got %d", b.ActionN)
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
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_SPEED_PID, 1, 0x01, 0xF4, 0x03, 0x20, 0, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if kp, ki, kd := st.Speed.PID(); kp != 500 || ki != 800 || kd != 0 {
		t.Fatalf("speed PID = (%d,%d,%d), want (500,800,0)", kp, ki, kd)
	}
	if b.ActionN != 0 {
		t.Fatalf("speed PID emitted %d hardware actions", b.ActionN)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, 2, 1),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if !st.Speed.Enabled() {
		t.Fatal("SetClosedLoop(1) did not enable the speed loop")
	}
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, 3, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.Speed.Enabled() {
		t.Fatal("SetClosedLoop(0) did not disable the speed loop")
	}

	// 左 400 (0x0190)，右 380 (0x017C)。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_MAX_PULSES, 4, 0x01, 0x90, 0x01, 0x7C),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if l, r := st.Speed.MaxPulses(); l != 400 || r != 380 {
		t.Fatalf("max pulses = (%d,%d), want (400,380)", l, r)
	}
}

// TestSpeedLoopTuningAllowedWhileArmedOutsideLink 验证非 Offboard 已武装时三条速度环命令均直接生效。
func TestSpeedLoopTuningAllowedWhileArmedOutsideLink(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	st.Armed = true
	h := NewHandler()
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_SPEED_PID, 1, 0, 1, 0, 2, 0, 3),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, 2, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_MAX_PULSES, 3, 0, 10, 0, 20),
	}, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	if !st.Speed.Enabled() {
		t.Fatal("SetClosedLoop(1) did not enable speed loop")
	}
	if kp, ki, kd := st.Speed.PID(); kp != 1 || ki != 2 || kd != 3 {
		t.Fatalf("speed PID = (%d,%d,%d), want (1,2,3)", kp, ki, kd)
	}
	if l, r := st.Speed.MaxPulses(); l != 10 || r != 20 {
		t.Fatalf("max pulses = (%d,%d), want (10,20)", l, r)
	}
}

// TestSpeedLoopTuningAllowedInLinkArmed 验证 Link 例外：已武装时仍可调速度环。
func TestSpeedLoopTuningAllowedInLinkArmed(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
	}, &st, c, 0)
	if !st.Armed || st.Mode != control.MODE_OFFBOARD {
		t.Fatalf("setup failed: mode=%v armed=%v", st.Mode, st.Armed)
	}
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_SPEED_PID, 3, 0, 2, 0, 3, 0, 4),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, 4, 0),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_MAX_PULSES, 5, 0, 10, 0, 20),
	}, &st, c, 10)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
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
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_SPEED_PID, 1, 0, 1, 0, 2, 0),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, 2, 2),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_MAX_PULSES, 3, 0, 0, 0, 1),
	}, &st, c, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_BAD_PARAM)
	}
	// 负增益：0xFFFF = -1。
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_SPEED_PID, 4, 0xFF, 0xFF, 0, 2, 0, 3),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_MAX_PULSES, 5, 0, 0, 0, 0),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_BAD_PARAM)
	wantResult(t, b, 1, protocol.RESULT_BAD_PARAM)
	if b.ActionN != 0 {
		t.Fatalf("bad speed params emitted %d actions", b.ActionN)
	}
}

func TestSetHeadingPICommand(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()
	// Kp=180 (0x00B4), Ki=25 (0x0019), Deadband=100 (0x0064)
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_HEADING_PI, 1, 0x00, 0xB4, 0x00, 0x19, 0x00, 0x64),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.Heading.Kp != 180 || st.Heading.Ki != 25 || st.Heading.DeadbandCentiDeg != 100 {
		t.Fatalf("heading PI = (%d,%d,%d), want (180,25,100)", st.Heading.Kp, st.Heading.Ki, st.Heading.DeadbandCentiDeg)
	}
}

func TestSteeringGimbalCommand(t *testing.T) {
	c := cfg()
	st := control.NewState(c)
	h := NewHandler()

	// 合法双轴角：pitch=80, yaw=115
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, 1, 80, 115),
	}, &st, c, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ACTION_GIMBAL_ANGLE, A: 80, B: 115}) {
		t.Fatalf("gimbal actions = %+v", b.Actions[:b.ActionN])
	}

	// 长度不足或越界 (>180) 均报 BadParam
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, 2, 90),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, 3, 181, 90),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, 4, 90, 200),
	}, &st, c, 10)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_BAD_PARAM)
	}

	// 无云台车型（即使有前轮转向舵机，如 AkeMan）报 Unsupported
	noGimbal := cfg()
	noGimbal.Caps &^= control.CAP_GIMBAL
	st2 := control.NewState(noGimbal)
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, 5, 90, 90),
	}, &st2, noGimbal, 0)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)

	// 无编码器车型禁止 SetSpeedPID / SetMaxPulses；无 CAP_LINE 车型禁止 MODE_AUTO_LINE
	noEnc := cfg()
	noEnc.Caps &^= control.CAP_ENCODERS | control.CAP_LINE
	st3 := control.NewState(noEnc)
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_SPEED_PID, 6, 0, 100, 0, 50, 0, 0),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_MAX_PULSES, 7, 1, 100, 1, 100),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 8, byte(control.MODE_AUTO_LINE)),
	}, &st3, noEnc, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_UNSUPPORTED)
	}
}

// 验证双能力共存（akeman: CAP_STEER_SERVO|CAP_GIMBAL）与纯差速云台（arcade: CAP_GIMBAL 无 CAP_STEER_SERVO）
// 下 DEV_STEERING 四条命令的严格语义分离：0x01/0x02/0x03 仅控制 ch0，0x04 仅控制 ch2/ch3。
func TestSteeringAndGimbalStrictSeparation(t *testing.T) {
	// 1. AkeMan（双能力共存）：ch0 转向与 ch2/ch3 云台命令各自产出独立 Action
	akCfg := cfg()
	stAk := control.NewState(akCfg)
	b := NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 1, 45),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, 2, 75, 110),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_CENTER, 3),
	}, &stAk, akCfg, 0)
	for i := 0; i < 3; i++ {
		wantResult(t, b, i, protocol.RESULT_OK)
	}
	want := []Action{
		{Kind: ACTION_STEERING_ANGLE, A: 45},
		{Kind: ACTION_GIMBAL_ANGLE, A: 75, B: 110},
		{Kind: ACTION_STEERING_CENTER},
	}
	if b.ActionN != len(want) {
		t.Fatalf("akeman ActionN = %d, want %d", b.ActionN, len(want))
	}
	for i := range want {
		if b.Actions[i] != want[i] {
			t.Fatalf("akeman action[%d] = %+v, want %+v", i, b.Actions[i], want[i])
		}
	}

	// 2. Arcade（有 CAP_GIMBAL 无 CAP_STEER_SERVO）：0x01/0x02/0x03 必须报 UNSUPPORTED，0x04 正常放行
	arCfg := cfg()
	arCfg.Caps &^= control.CAP_STEER_SERVO
	arCfg.DefaultSteer = control.STEER_ARCADE
	arCfg.SteerServo = control.ServoConfig{}
	stAr := control.NewState(arCfg)
	b = NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_ANGLE, 10, 45),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_PULSE, 11, 0x05, 0xDC),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_CENTER, 12),
		req(protocol.DEV_STEERING, protocol.CMD_STEERING_GIMBAL, 13, 80, 120),
	}, &stAr, arCfg, 10)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	wantResult(t, b, 1, protocol.RESULT_UNSUPPORTED)
	wantResult(t, b, 2, protocol.RESULT_UNSUPPORTED)
	wantResult(t, b, 3, protocol.RESULT_OK)
	if b.ActionN != 1 || b.Actions[0] != (Action{Kind: ACTION_GIMBAL_ANGLE, A: 80, B: 120}) {
		t.Fatalf("arcade actions = %+v, want single ACTION_GIMBAL_ANGLE", b.Actions[:b.ActionN])
	}
}

// 验证 CMD_CHASSIS_SET_STEER 的三重门控：CAP_STEER_SERVO、参数范围与全模式武装行进静止锁。
func TestSetSteerStrategy(t *testing.T) {
	akCfg := cfg()
	st := control.NewState(akCfg)
	h := NewHandler()

	// 1. 未武装可自由切 AR/AK，非法载荷报 BAD_PARAM
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 1, 0),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 2, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 3, 2),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 4),
	}, &st, akCfg, 0)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_OK)
	wantResult(t, b, 2, protocol.RESULT_BAD_PARAM)
	wantResult(t, b, 3, protocol.RESULT_BAD_PARAM)
	if st.Steer != control.STEER_ACKERMANN {
		t.Fatalf("Steer = %d, want STEER_ACKERMANN", st.Steer)
	}

	// 2. RC 已武装：静止时允许切换；行进中（即使纯开环未推进 PWM，只要轮速目标非零）仍拒收（RESULT_BUSY）
	st.Armed = true
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 5, 0),
	}, &st, akCfg, 10)
	wantResult(t, b, 0, protocol.RESULT_OK)
	if st.Steer != control.STEER_ARCADE {
		t.Fatalf("stationary RC switch failed: Steer = %d, want STEER_ARCADE", st.Steer)
	}

	st.Speed.SetTarget(35, 35)
	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 6, 1),
	}, &st, akCfg, 15)
	wantResult(t, b, 0, protocol.RESULT_BUSY)
	if st.Steer != control.STEER_ARCADE {
		t.Fatalf("moving RC must reject switch: Steer = %d, want STEER_ARCADE", st.Steer)
	}
	st.Speed.Reset()
	st.Steer = control.STEER_ACKERMANN

	// 3. Offboard 已武装：静止允许切换，行进（非零 Drive/Wheel）拒绝
	st.Armed = false
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 6, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 7, 1),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 8, 0, 0),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 9, 0),
	}, &st, akCfg, 20)
	if st.Steer != control.STEER_ARCADE {
		t.Fatalf("stationary Offboard switch failed: Steer = %d, want STEER_ARCADE", st.Steer)
	}

	b = h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_DRIVE, 10, 30, 0),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 11, 1),
	}, &st, akCfg, 30)
	wantResult(t, b, 0, protocol.RESULT_OK)
	wantResult(t, b, 1, protocol.RESULT_BUSY)
	if st.Steer != control.STEER_ARCADE {
		t.Fatalf("moving Offboard must reject switch: Steer = %d", st.Steer)
	}

	// 4. Arcade（无 CAP_STEER_SERVO）一律返回 RESULT_UNSUPPORTED
	arCfg := cfg()
	arCfg.Caps &^= control.CAP_STEER_SERVO
	stAr := control.NewState(arCfg)
	b = NewHandler().HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 12, 0),
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 13, 1),
	}, &stAr, arCfg, 40)
	wantResult(t, b, 0, protocol.RESULT_UNSUPPORTED)
	wantResult(t, b, 1, protocol.RESULT_UNSUPPORTED)
}

func TestSetClosedLoopEmptyPayloadWithStaleByte(t *testing.T) {
	arCfg := cfg()
	arCfg.Caps &^= control.CAP_ENCODERS
	st := control.NewState(arCfg)
	f := req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_CLOSED_LOOP, 1)
	f.Len = 0
	f.Payload[0] = 1 // 模拟 Decoder 复用缓冲残留的非零字节
	b := NewHandler().HandleBatch([]protocol.Frame{f}, &st, arCfg, 0)
	wantResult(t, b, 0, protocol.RESULT_BAD_PARAM)
}

func TestSetSteerRejectedWhileSpeedPWMNonZero(t *testing.T) {
	akCfg := cfg()
	akCfg.Speed.Enabled = true
	akCfg.Speed.SlewLimit = 100
	st := control.NewState(akCfg)
	h := NewHandler()
	h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_MODE, 1, byte(control.MODE_OFFBOARD)),
		req(protocol.DEV_SYSTEM, protocol.CMD_SYSTEM_SET_READY, 2, 1),
	}, &st, akCfg, 0)

	// 制造非零实际速度环 PWM（模拟刚清零指令但尚未停稳）
	st.Speed.SetTarget(40, 40)
	st.Speed.Update(0, 0)
	b := h.HandleBatch([]protocol.Frame{
		req(protocol.DEV_CHASSIS, protocol.CMD_CHASSIS_SET_STEER, 3, 0),
	}, &st, akCfg, 10)
	wantResult(t, b, 0, protocol.RESULT_BUSY)
	if st.Steer != control.STEER_ACKERMANN {
		t.Fatalf("Steer changed while PWM non-zero: got %d, want STEER_ACKERMANN", st.Steer)
	}
}
