package pid

import (
	"math"
	"testing"
)

func TestComputeBasic(t *testing.T) {
	// 系数放大 1000 倍：Kp=1000 时输出 = err*1000。
	ctrl := New(1000, 0, 0)
	if got := ctrl.Compute(10, 0); got != 10000 {
		t.Fatalf("Compute(10,0) = %d, want 10000", got)
	}
}

func TestComputeSaturatesPositiveOverflow(t *testing.T) {
	ctrl := New(0, 1_000_000, 0)
	ctrl.SetMaxIntegral(100_000)
	// 积分累加到限幅 100000；Ki*integral = 1e11，超出 int32 范围。
	if got := ctrl.Compute(100_000, 0); got != math.MaxInt32 {
		t.Fatalf("positive overflow = %d, want %d", got, int32(math.MaxInt32))
	}
}

func TestComputeSaturatesNegativeOverflow(t *testing.T) {
	ctrl := New(0, 1_000_000, 0)
	ctrl.SetMaxIntegral(100_000)
	if got := ctrl.Compute(-100_000, 0); got != math.MinInt32 {
		t.Fatalf("negative overflow = %d, want %d", got, int32(math.MinInt32))
	}
}
