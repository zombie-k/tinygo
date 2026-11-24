package buttons

import "testing"

const (
	SELECT_MASK = 0x0001
	CROSS_MASK  = 0x4000
	SQUARE_MASK = 0x8000
)

// TestNoPhantomButtonsBeforeFirstPacket 覆盖曾经的 bug：低有效按键字零初始化，
// 接收器不应答时每个按键都会被误判成按下。首个有效包之前必须全为 false。
func TestNoPhantomButtonsBeforeFirstPacket(t *testing.T) {
	var s State
	if s.valid {
		t.Fatal("new state must not be valid")
	}
	for _, mask := range []uint16{SELECT_MASK, CROSS_MASK, SQUARE_MASK, 0xFFFF} {
		if s.Down(mask) {
			t.Fatalf("Down(%#04x) = true before any valid packet", mask)
		}
		if s.Pressed(mask) {
			t.Fatalf("Pressed(%#04x) = true before any valid packet", mask)
		}
	}
}

// TestDownActiveLow 验证低有效解码：0xFFFF 全 idle；某位清零只影响对应按键。
func TestDownActiveLow(t *testing.T) {
	var s State
	s.Apply(0xFFFF) // 全 1 是低有效的空闲字
	if s.Down(SELECT_MASK) {
		t.Fatal("0xFFFF is the active-low idle word; no button should be down")
	}

	s.Apply(^uint16(CROSS_MASK))
	if !s.Down(CROSS_MASK) {
		t.Fatal("cleared CROSS bit should read as held")
	}
	// 只清 CROSS 位不能连带影响 SQUARE。
	if s.Down(SQUARE_MASK) {
		t.Fatal("cleared CROSS bit must not affect SQUARE")
	}
}

// TestPressedEdges 验证边沿判定：按下报一次、持续按住不重复、释放不报、
// 按住一个键时新按另一个键只报新键。
func TestPressedEdges(t *testing.T) {
	var s State
	s.Apply(0xFFFF) // 基线

	s.Apply(^uint16(CROSS_MASK))
	if !s.Pressed(CROSS_MASK) {
		t.Fatal("press after baseline should report an edge")
	}
	if s.Pressed(SQUARE_MASK) {
		t.Fatal("CROSS press must not report a SQUARE edge")
	}

	s.Apply(^uint16(CROSS_MASK)) // 仍按住，无变化
	if s.Pressed(CROSS_MASK) {
		t.Fatal("a held button must not repeat a press edge")
	}

	s.Apply(0xFFFF) // 释放
	if s.Pressed(CROSS_MASK) {
		t.Fatal("release must not report a press edge")
	}

	// CROSS 按住期间再按 SQUARE：只有 SQUARE 是新边沿。
	s.Apply(^uint16(CROSS_MASK))
	s.Apply(^uint16(CROSS_MASK) &^ uint16(SQUARE_MASK))
	if !s.Pressed(SQUARE_MASK) {
		t.Fatal("new button press while another is held should report an edge")
	}
	if s.Pressed(CROSS_MASK) {
		t.Fatal("held button must not report an edge when another changes")
	}
}

// TestFirstPacketIsBaseline 验证连接时就按住的键：Down 能报告按住，但首个包
// 只建立基线，不产生按下边沿；释放后再按才会报边沿。
func TestFirstPacketIsBaseline(t *testing.T) {
	var s State
	s.Apply(^uint16(SELECT_MASK))
	if !s.Down(SELECT_MASK) {
		t.Fatal("held SELECT should read as down after the first packet")
	}
	if s.Pressed(SELECT_MASK) {
		t.Fatal("first packet is the baseline and must not report a press edge")
	}

	s.Apply(0xFFFF) // 释放
	if s.Down(SELECT_MASK) {
		t.Fatal("SELECT should be up after release")
	}
	if s.Pressed(SELECT_MASK) {
		t.Fatal("release must not report a press edge")
	}

	s.Apply(^uint16(SELECT_MASK)) // 再次按下
	if !s.Pressed(SELECT_MASK) {
		t.Fatal("SELECT press after release should report an edge")
	}
}
