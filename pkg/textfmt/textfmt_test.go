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
