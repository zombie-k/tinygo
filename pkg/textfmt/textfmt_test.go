package textfmt

import "testing"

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

// TestAppendItoaDoesNotAllocate enforces the hot-path contract: with enough
// spare capacity the call must not touch the heap.
func TestAppendItoaDoesNotAllocate(t *testing.T) {
	var buf [64]byte
	if n := testing.AllocsPerRun(1000, func() {
		_ = AppendItoa(buf[:0], -2147483648)
	}); n != 0 {
		t.Fatalf("AppendItoa allocated %v times per run", n)
	}
}

func TestHexString(t *testing.T) {
	if got := HexString(0xDEADBEEF); got != "0xDEADBEEF" {
		t.Fatalf("HexString = %q", got)
	}
}

func TestClamp16(t *testing.T) {
	if Clamp16(-101) != -100 || Clamp16(101) != 100 || Clamp16(50) != 50 {
		t.Fatal("Clamp16")
	}
}
