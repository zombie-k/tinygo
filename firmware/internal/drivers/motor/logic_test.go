package motor

import "testing"

// TestNormalize 锁定限幅边界：±100 原样保留，越界夹紧，-1 是合法反转而
// 不是“无效/停止”哨兵。
func TestNormalize(t *testing.T) {
	cases := []struct{ in, want int16 }{
		{0, 0}, {100, 100}, {-100, -100}, {101, 100}, {-101, -100},
		{1, 1}, {-1, -1}, {32767, 100}, {-32768, -100},
	}
	for _, c := range cases {
		if got := Normalize(c.in); got != c.want {
			t.Fatalf("Normalize(%d) = %d, want %d", c.in, got, c.want)
		}
	}
}

// TestDirectionTruthTable 锁定 TB6612 的方向真值表：
// 正转 IN1=1/IN2=0，反转 IN1=0/IN2=1，零速两脚都低（滑行）。
// 同时确认幅值是绝对值，-1 得到 1% 反转。
func TestDirectionTruthTable(t *testing.T) {
	cases := []struct {
		in       int16
		in1, in2 bool
		mag      int16
	}{
		{50, true, false, 50},
		{100, true, false, 100},
		{-50, false, true, 50},
		{-1, false, true, 1},
		{0, false, false, 0},
		{101, true, false, 100},
		{-101, false, true, 100},
	}
	for _, c := range cases {
		in1, in2, mag := Direction(c.in)
		if in1 != c.in1 || in2 != c.in2 || mag != c.mag {
			t.Fatalf("Direction(%d) = (%v,%v,%d), want (%v,%v,%d)", c.in, in1, in2, mag, c.in1, c.in2, c.mag)
		}
	}
}

// TestDuty 锁定占空比公式 duty = magnitude×top/100，以及 top=0 的保护与
// 幅值越界夹紧。
func TestDuty(t *testing.T) {
	cases := []struct {
		mag  int16
		top  uint32
		want uint32
	}{
		{0, 3600, 0},
		{50, 3600, 1800},
		{100, 3600, 3600},
		{1, 3600, 36},
		{101, 3600, 3600},
		{-5, 3600, 0},
		{50, 0, 0},
	}
	for _, c := range cases {
		if got := Duty(c.mag, c.top); got != c.want {
			t.Fatalf("Duty(%d,%d) = %d, want %d", c.mag, c.top, got, c.want)
		}
	}
}

func TestApplyCalib(t *testing.T) {
	l, r := ApplyCalib(40, 80, Calib{})
	if l != 40 || r != 80 {
		t.Fatalf("identity %d %d", l, r)
	}
	l, r = ApplyCalib(40, 80, Calib{SwapLR: true})
	if l != 80 || r != 40 {
		t.Fatalf("swap %d %d", l, r)
	}
	l, r = ApplyCalib(40, 80, Calib{InvertLeft: true, InvertRight: true})
	if l != -40 || r != -80 {
		t.Fatalf("invert %d %d", l, r)
	}
	l, r = ApplyCalib(3, 50, Calib{Deadzone: 5})
	if l != 0 || r != 50 {
		t.Fatalf("deadzone %d %d", l, r)
	}
	l, r = ApplyCalib(40, 80, Calib{SwapLR: true, InvertLeft: true})
	if l != -80 || r != 40 {
		t.Fatalf("swap then invert-left %d %d", l, r)
	}
}
