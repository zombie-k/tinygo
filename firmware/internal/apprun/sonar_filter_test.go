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
}

func TestUIHelpers(t *testing.T) {
	if ModeName(control.MODE_LINK) != "LINK" || ArmedName(true) != "ARMED" {
		t.Fatal("unexpected mode/armed name")
	}
	if ReasonName(control.FAILSAFE_STALL) != "Stall" {
		t.Fatal("unexpected reason name")
	}
	if ClampInt16(50000) != 32767 || ClampInt16(-50000) != -32768 {
		t.Fatal("clamp int16 failed")
	}
	if CountsPerSec(100, 50) != 2000 {
		t.Fatalf("CountsPerSec(100,50) = %d, want 2000", CountsPerSec(100, 50))
	}
}
