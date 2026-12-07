package apprun

import (
	"testing"

	"github.com/zombie-k/tinygo/firmware/control"
)

func TestSonarFilterMedianRejectsSpike(t *testing.T) {
	var f SonarFilter
	if mm, ok := f.Reading(0, 150); ok || mm != -1 {
		t.Fatalf("empty: got (%d,%v), want (-1,false)", mm, ok)
	}
	f.Push(500, 10)
	if mm, ok := f.Reading(10, 150); !ok || mm != 500 {
		t.Fatalf("1 sample: got (%d,%v), want (500,true)", mm, ok)
	}
	f.Push(520, 60)
	if mm, ok := f.Reading(60, 150); !ok || mm != 510 {
		t.Fatalf("2 samples: got (%d,%v), want (510,true)", mm, ok)
	}
	// 单次杂波尖峰 50mm 应被 3 点中值滤除
	f.Push(50, 110)
	if mm, ok := f.Reading(110, 150); !ok || mm != 500 {
		t.Fatalf("spike rejected: got (%d,%v), want (500,true)", mm, ok)
	}
	// 超过 150ms 有效窗失效
	if mm, ok := f.Reading(261, 150); ok || mm != -1 {
		t.Fatalf("expired: got (%d,%v), want (-1,false)", mm, ok)
	}
	// 长无回波间隔（>300ms）后重新收到近距障碍应清空陈旧历史，立即输出 150mm 而非被旧 500/520 压制
	f.Push(150, 500)
	if mm, ok := f.Reading(500, 150); !ok || mm != 150 {
		t.Fatalf("after gap: got (%d,%v), want (150,true)", mm, ok)
	}
}

func TestSonarMuteMs(t *testing.T) {
	if got := SonarMuteMs(10, 20, 2, 220); got != 40 {
		t.Fatalf("10 deg = %d, want 40", got)
	}
	if got := SonarMuteMs(-45, 20, 2, 220); got != 110 {
		t.Fatalf("-45 deg = %d, want 110", got)
	}
	if got := SonarMuteMs(90, 20, 2, 220); got != 200 {
		t.Fatalf("90 deg = %d, want 200", got)
	}
	if got := SonarMuteMs(180, 20, 2, 220); got != 220 {
		t.Fatalf("180 deg clamped = %d, want 220", got)
	}
}

func TestUIHelpers(t *testing.T) {
	if ModeName(control.MODE_RC) != "RC" || ModeName(control.MODE_AUTO_LINE) != "LINE" ||
		ModeName(control.MODE_AUTO_AVOID) != "AVOID" || ModeName(control.MODE_OFFBOARD) != "OFFB" ||
		ArmedName(true) != "ARMED" {
		t.Fatal("unexpected mode/armed name")
	}
	if ReasonName(control.FAILSAFE_STALL) != "Stall" {
		t.Fatal("unexpected reason name")
	}
	if ClampInt16(50000) != 32767 || ClampInt16(-50000) != -32768 {
		t.Fatal("clamp int16 failed")
	}
	if WrapYawCenti(36000) != 0 || WrapYawCenti(37000) != 1000 || WrapYawCenti(-19000) != 17000 {
		t.Fatalf("WrapYawCenti failed: 36000=%d 37000=%d -19000=%d", WrapYawCenti(36000), WrapYawCenti(37000), WrapYawCenti(-19000))
	}
	if CountsPerSec(100, 50) != 2000 {
		t.Fatalf("CountsPerSec(100,50) = %d, want 2000", CountsPerSec(100, 50))
	}
}
