package textfmt

import "testing"

// 验证 Itoa 的 0、正负数和 32 位最小/最大 int 边界。
func TestItoa(t *testing.T) {
	cases := []struct {
		in   int
		want string
	}{
		{0, "0"}, {42, "42"}, {-1, "-1"},
		{-2147483648, "-2147483648"}, {2147483647, "2147483647"},
	}
	for _, c := range cases {
		if got := Itoa(c.in); got != c.want {
			t.Fatalf("Itoa(%d) = %q, want %q", c.in, got, c.want)
		}
	}
}

// 验证 AppendItoa 与 Itoa 结果一致，并覆盖平台位宽下的 MinInt/MaxInt。
func TestAppendItoa(t *testing.T) {
	minInt := -int(^uint(0)>>1) - 1
	maxInt := int(^uint(0) >> 1)
	cases := []struct {
		in   int
		want string
	}{
		{0, "0"}, {1, "1"}, {-1, "-1"}, {42, "42"}, {-100, "-100"},
		{1234567890, "1234567890"},
		{-2147483648, "-2147483648"},
		{2147483647, "2147483647"},
		{minInt, Itoa(minInt)},
		{maxInt, Itoa(maxInt)},
	}
	for _, c := range cases {
		var buf [24]byte
		if got := string(AppendItoa(buf[:0], c.in)); got != c.want {
			t.Fatalf("AppendItoa(%d) = %q, want %q", c.in, got, c.want)
		}
	}
}

// TestAppendItoaDoesNotAllocate 强制热路径零分配契约：缓冲容量足够时
// AppendItoa 不得触碰堆。
func TestAppendItoaDoesNotAllocate(t *testing.T) {
	var buf [64]byte
	if n := testing.AllocsPerRun(1000, func() {
		_ = AppendItoa(buf[:0], -2147483648)
	}); n != 0 {
		t.Fatalf("AppendItoa allocated %v times per run", n)
	}
}

// 验证 HexString 输出 0x 前缀加 8 位大写 16 进制。
func TestHexString(t *testing.T) {
	if got := HexString(0xDEADBEEF); got != "0xDEADBEEF" {
		t.Fatalf("HexString = %q", got)
	}
}

// 验证 Clamp16 在 ±100 处饱和、区间内原样返回。
func TestClamp16(t *testing.T) {
	if Clamp16(-101) != -100 || Clamp16(101) != 100 || Clamp16(50) != 50 {
		t.Fatal("Clamp16")
	}
}
