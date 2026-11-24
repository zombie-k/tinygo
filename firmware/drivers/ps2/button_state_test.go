package ps2

import "testing"

const (
	selectMask = 0x0001
	crossMask  = 0x4000
	squareMask = 0x8000
)

// TestNoPhantomButtonsBeforeFirstPacket 覆盖曾经的 bug：低有效按键字零初始化，
// 接收器不应答时每个按键都会被误判成按下。首个有效包之前必须全为 false。
func TestNoPhantomButtonsBeforeFirstPacket(t *testing.T) {
	var s ButtonState
	if s.valid {
		t.Fatal("new state must not be valid")
	}
	for _, mask := range []uint16{selectMask, crossMask, squareMask, 0xFFFF} {
		if s.Down(mask) {
			t.Fatalf("Down(%#04x) = true before any valid packet", mask)
		}
		if s.Pressed(mask) {
			t.Fatalf("Pressed(%#04x) = true before any valid packet", mask)
		}
		if s.Released(mask) {
			t.Fatalf("Released(%#04x) = true before any valid packet", mask)
		}
	}
}

// TestDownActiveLow 验证低有效解码：0xFFFF 全 idle；某位清零只影响对应按键。
func TestDownActiveLow(t *testing.T) {
	var s ButtonState
	s.Apply(0xFFFF) // 全 1 是低有效的空闲字
	if s.Down(selectMask) {
		t.Fatal("0xFFFF is the active-low idle word; no button should be down")
	}

	s.Apply(^uint16(crossMask))
	if !s.Down(crossMask) {
		t.Fatal("cleared CROSS bit should read as held")
	}
	if s.Down(squareMask) {
		t.Fatal("cleared CROSS bit must not affect SQUARE")
	}
}

// TestPressedEdges 验证按下边沿：按下报一次、持续按住不重复、释放不报、
// 按住一个键时新按另一个键只报新键。
func TestPressedEdges(t *testing.T) {
	var s ButtonState
	s.Apply(0xFFFF) // 基线

	s.Apply(^uint16(crossMask))
	if !s.Pressed(crossMask) {
		t.Fatal("press after baseline should report an edge")
	}
	if s.Pressed(squareMask) {
		t.Fatal("CROSS press must not report a SQUARE edge")
	}

	s.Apply(^uint16(crossMask)) // 仍按住，无变化
	if s.Pressed(crossMask) {
		t.Fatal("a held button must not repeat a press edge")
	}

	s.Apply(0xFFFF) // 释放
	if s.Pressed(crossMask) {
		t.Fatal("release must not report a press edge")
	}
	if !s.Released(crossMask) {
		t.Fatal("release after held should report a release edge")
	}

	s.Apply(^uint16(crossMask))
	s.Apply(^uint16(crossMask) &^ uint16(squareMask))
	if !s.Pressed(squareMask) {
		t.Fatal("new button press while another is held should report an edge")
	}
	if s.Pressed(crossMask) {
		t.Fatal("held button must not report an edge when another changes")
	}
}

// TestReleasedEdges 验证释放边沿：释放报一次、持续松开不重复、按下不报。
func TestReleasedEdges(t *testing.T) {
	var s ButtonState
	s.Apply(0xFFFF)
	s.Apply(^uint16(crossMask))
	if s.Released(crossMask) {
		t.Fatal("press must not report a release edge")
	}

	s.Apply(0xFFFF)
	if !s.Released(crossMask) {
		t.Fatal("release should report an edge")
	}
	s.Apply(0xFFFF)
	if s.Released(crossMask) {
		t.Fatal("held-up must not repeat a release edge")
	}
}

// TestFirstPacketIsBaseline 验证连接时就按住的键：Down 能报告按住，但首个包
// 只建立基线，不产生按下/释放边沿；释放后再按才会报边沿。
func TestFirstPacketIsBaseline(t *testing.T) {
	var s ButtonState
	s.Apply(^uint16(selectMask))
	if !s.Down(selectMask) {
		t.Fatal("held SELECT should read as down after the first packet")
	}
	if s.Pressed(selectMask) {
		t.Fatal("first packet is the baseline and must not report a press edge")
	}
	if s.Released(selectMask) {
		t.Fatal("first packet must not report a release edge")
	}

	s.Apply(0xFFFF) // 释放
	if s.Down(selectMask) {
		t.Fatal("SELECT should be up after release")
	}
	if s.Pressed(selectMask) {
		t.Fatal("release must not report a press edge")
	}
	if !s.Released(selectMask) {
		t.Fatal("release after baseline-held should report a release edge")
	}

	s.Apply(^uint16(selectMask)) // 再次按下
	if !s.Pressed(selectMask) {
		t.Fatal("SELECT press after release should report an edge")
	}
}
