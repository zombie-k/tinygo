package follow

import (
	"testing"
	"time"
)

func boxAt(cx, h, score float64) Box {
	const w = 40
	return Box{X: cx - w/2, Y: 0, W: w, H: h, Score: score}
}

func TestTracker(t *testing.T) {
	p := DefaultParams(640, 480)
	farH := 0.18 * 480

	t.Run("center far", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(320, farH, 0.9)})
		if got.Throttle != 25 || got.Turn != 0 || !got.Seen {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("center near", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(320, 0.55*480, 0.9)})
		if got.Throttle != 0 || got.Turn != 0 || !got.Seen {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("mid height", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(320, 0.365*480, 0.9)})
		if got.Throttle != 13 || got.Turn != 0 || !got.Seen {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("right", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(384, farH, 0.9)})
		if got.Throttle != 25 || got.Turn != 14 {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("left", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(256, farH, 0.9)})
		if got.Turn != -14 {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("edge", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(640, farH, 0.9)})
		if got.Turn != 55 {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("deadzone", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(336, farH, 0.9)})
		if got.Turn != 0 {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("area beats height", func(t *testing.T) {
		tall := Box{X: 0, Y: 0, W: 100, H: 200, Score: 0.9}
		wide := Box{X: 220, Y: 0, W: 200, H: 150, Score: 0.5}
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{tall, wide})
		if got.Turn != 0 {
			t.Fatalf("followed the taller box: %+v", got)
		}
	})
	t.Run("same area closer", func(t *testing.T) {
		far := Box{X: 50, Y: 0, W: 100, H: 100, Score: 0.9}
		near := Box{X: 270, Y: 0, W: 100, H: 100, Score: 0.5}
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{far, near})
		if got.Turn != 0 {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("low score", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(320, farH, 0.44)})
		if got.Throttle != 0 || got.Turn != 0 || got.Seen || !got.PitchSet || got.Pitch != p.ForwardPitch {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("too short", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(320, 0.07*480, 0.9)})
		if got.Throttle != 0 || got.Turn != 0 || got.Seen || !got.PitchSet || got.Pitch != p.ForwardPitch {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("throttle non-negative", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), []Box{boxAt(100, farH, 0.9)})
		if got.Throttle < 0 || got.Throttle > 25 || got.Turn < -55 || got.Turn > 55 {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("lost boundary", func(t *testing.T) {
		tr := NewTracker(p)
		t0 := time.Unix(0, 0)
		first := tr.Update(t0, []Box{boxAt(320, farH, 0.9)})
		got := tr.Update(t0.Add(299*time.Millisecond), nil)
		if got.Throttle != first.Throttle || got.Turn != first.Turn || got.Seen {
			t.Fatalf("%+v", got)
		}
		got = tr.Update(t0.Add(300*time.Millisecond), nil)
		if got.Throttle != 0 || got.Turn != 0 || got.Seen || !got.PitchSet || got.Pitch != first.Pitch {
			t.Fatalf("at 300ms %+v", got)
		}
		got = tr.Update(t0.Add(799*time.Millisecond), nil)
		if got.Pitch != first.Pitch {
			t.Fatalf("pitch released early %+v", got)
		}
		got = tr.Update(t0.Add(800*time.Millisecond), nil)
		if got.Throttle != 0 || got.Turn != 0 || got.Seen || got.Pitch == first.Pitch {
			t.Fatalf("pitch should step home %+v want away from %d", got, first.Pitch)
		}
	})
	t.Run("never seen", func(t *testing.T) {
		got := NewTracker(p).Update(time.Unix(0, 0), nil)
		if got.Throttle != 0 || got.Turn != 0 || got.Seen || !got.PitchSet || got.Pitch != p.ForwardPitch {
			t.Fatalf("%+v", got)
		}
	})
	t.Run("zero frame", func(t *testing.T) {
		got := NewTracker(DefaultParams(0, 480)).Update(time.Unix(0, 0), []Box{boxAt(0, 100, 0.9)})
		if got != (Command{}) {
			t.Fatalf("%+v", got)
		}
	})
}

// 俯仰只在水平已经对准、且这一拍云台不再转动时，才用几何距离否决油门。
func TestPitchDistanceVeto(t *testing.T) {
	p := DefaultParams(640, 480)
	if p.TorsoCenterMM != p.PersonHeightMM/2 {
		t.Fatalf("torso %v want half of %v", p.TorsoCenterMM, p.PersonHeightMM)
	}
	p.ForwardPitch = 77 // 相对 90° 水平向上 13°。镜头 200、框中心 850 时前方约 2.8m
	p.CamHeightMM = 200
	p.PersonHeightMM = 1700
	p.TorsoCenterMM = p.PersonHeightMM / 2
	p.VFOVDeg = 67
	p.DisagreeRatio = 0.40

	// 框在垂直中央，云台这一拍不需要再动。
	center := func(h float64) Box {
		return Box{X: 320 - 20, Y: (480 - h) / 2, W: 40, H: h, Score: 0.9}
	}
	// 远框：框高距离大约 7.1m，俯仰距离大约 2.8m，相对误差超过 40%。
	far := center(0.18 * 480)
	got := NewTracker(p).Update(time.Unix(0, 0), []Box{far})
	if got.Throttle != 0 || got.Turn != 0 || !got.Seen || got.Pitch != 77 {
		t.Fatalf("disagree %+v", got)
	}

	// 同一几何下人在右侧：车还在转，俯仰距离不参与，油门仍由框高打满。
	right := far
	right.X = 384 - 20
	got = NewTracker(p).Update(time.Unix(0, 0), []Box{right})
	if got.Throttle != 25 || got.Turn <= 0 {
		t.Fatalf("turning must keep box-height throttle %+v", got)
	}

	// 框高 219px 时框高距离也约 2.8m，相对误差远小于 40%，油门仍由框高决定。
	match := center(219)
	got = NewTracker(p).Update(time.Unix(0, 0), []Box{match})
	if got.Throttle == 0 || got.Turn != 0 || !got.Seen {
		t.Fatalf("agree %+v", got)
	}
}

func TestPitchStepsOneTick(t *testing.T) {
	p := DefaultParams(640, 480)
	tr := NewTracker(p)
	// 人贴在画面上沿，垂直误差很大，但每拍只允许走 PitchStep 度。
	b := Box{X: 300, Y: 0, W: 40, H: 0.18 * 480, Score: 0.9}
	first := tr.Update(time.Unix(0, 0), []Box{b})
	second := tr.Update(time.Unix(0, int64(time.Millisecond)), []Box{b})
	if first.Pitch != p.ForwardPitch-p.PitchStep || second.Pitch != first.Pitch-p.PitchStep {
		t.Fatalf("step %d then %d, forward %d step %d", first.Pitch, second.Pitch, p.ForwardPitch, p.PitchStep)
	}
}
