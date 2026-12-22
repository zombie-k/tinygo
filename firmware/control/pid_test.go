// 本文件覆盖整数 PID：
// 比例输出 ×1000、积分限幅抗饱和、微分冲击与 SetPID/Reset 的清历史语义。
// 另验证 NewState 的初始状态装载。

package control

import "testing"

// 验证纯 P 项输出按 ×1000 缩放，Reset 后对负误差输出对称。
func TestPIDComputeError(t *testing.T) {
	p := NewPID(300, 0, 0, 100000)
	if got := p.ComputeError(200); got != 60000 {
		t.Fatalf("got %d", got)
	}
	p.Reset()
	if got := p.ComputeError(-200); got != -60000 {
		t.Fatalf("got %d", got)
	}
}

// 验证积分累加被 ±maxIntegral 限幅（抗饱和）。
func TestPIDIntegralClamp(t *testing.T) {
	p := NewPID(0, 1, 0, 1000)
	for i := 0; i < 10; i++ {
		p.ComputeError(1000)
	}
	if got := p.ComputeError(0); got != 1000 {
		t.Fatalf("clamp got %d", got)
	}
}

// 验证 D 项：首步无历史不产生微分冲击，误差阶跃时产出微分项，误差稳定后差分为 0。
func TestPIDDerivative(t *testing.T) {
	p := NewPID(300, 0, 800, 100000)
	if got := p.ComputeError(10); got != 3000 {
		t.Fatalf("first got %d, want 3000 (no derivative kick)", got)
	}
	if got := p.ComputeError(20); got != 14000 {
		t.Fatalf("step got %d, want 14000", got)
	}
	if got := p.ComputeError(20); got != 6000 {
		t.Fatalf("steady got %d, want 6000", got)
	}
}

// 验证 SetPID 更新增益的同时清空历史，旧积分不得残留且首拍无微分冲击。
func TestSetPIDResets(t *testing.T) {
	p := NewPID(300, 0, 800, 100000)
	p.ComputeError(100)
	SetPID(&p, 10, 20, 30)
	// 首拍仅 P(10*1) + I(20*1) = 30，不发生微分冲击
	if got := p.ComputeError(1); got != 30 {
		t.Fatalf("got %d, want 30", got)
	}
}

// 验证初始状态：默认模式、level 0、未武装、遥测开启、避障 Idle、
// PID 参数按 cfg 装载。
func TestNewState(t *testing.T) {
	cfg := Config{
		DefaultMode: MODE_AUTO_LINE,
		Line: LineConfig{
			Kp:          300,
			Ki:          0,
			Kd:          800,
			MaxIntegral: 100000,
		},
	}
	st := NewState(cfg)
	if st.Mode != MODE_AUTO_LINE {
		t.Fatalf("mode %d", st.Mode)
	}
	if st.Level != 0 {
		t.Fatalf("level %d", st.Level)
	}
	if st.Armed || st.Failsafe || st.Reason != FAILSAFE_NONE {
		t.Fatalf("safety %+v", st.Safety)
	}
	if !st.TelemetryEnabled {
		t.Fatal("telemetry disabled")
	}
	if st.Avoid.Phase != AVOID_IDLE {
		t.Fatalf("avoid phase %d", st.Avoid.Phase)
	}
	if st.PID.Kp != 300 || st.PID.Ki != 0 || st.PID.Kd != 800 || st.PID.maxIntegral != 100000 {
		t.Fatalf("pid %+v", st.PID)
	}
}
