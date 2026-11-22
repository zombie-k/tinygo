package tool

import "testing"

// 验证 Itoa 对零、正数、负数和多位数的十进制转换。
func TestItoa(t *testing.T) {
	cases := []struct {
		in   int
		want string
	}{
		{0, "0"},
		{1, "1"},
		{-1, "-1"},
		{10, "10"},
		{-10, "-10"},
		{123, "123"},
		{-123, "-123"},
	}
	for _, tc := range cases {
		if got := Itoa(tc.in); got != tc.want {
			t.Fatalf("Itoa(%d) = %q, want %q", tc.in, got, tc.want)
		}
	}
}

// 验证 BoolStr 输出小写 true/false。
func TestBoolStr(t *testing.T) {
	if got := BoolStr(true); got != "true" {
		t.Fatalf("BoolStr(true) = %q", got)
	}
	if got := BoolStr(false); got != "false" {
		t.Fatalf("BoolStr(false) = %q", got)
	}
}
