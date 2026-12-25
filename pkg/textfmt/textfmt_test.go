package textfmt

import (
	"math"
	"testing"
)

func TestInt32AndUint32(t *testing.T) {
	int32Cases := []struct {
		in   int32
		want string
	}{
		{0, "0"},
		{1, "1"},
		{-1, "-1"},
		{42, "42"},
		{-9999, "-9999"},
		{math.MinInt32, "-2147483648"},
		{math.MaxInt32, "2147483647"},
	}
	for _, tc := range int32Cases {
		if got := Itoa32(tc.in); got != tc.want {
			t.Fatalf("Itoa32(%d) = %q, want %q", tc.in, got, tc.want)
		}
		var buf [16]byte
		if got := string(AppendInt32(buf[:0], tc.in)); got != tc.want {
			t.Fatalf("AppendInt32(%d) = %q, want %q", tc.in, got, tc.want)
		}
	}

	uint32Cases := []struct {
		in   uint32
		want string
	}{
		{0, "0"},
		{9, "9"},
		{10, "10"},
		{65535, "65535"},
		{math.MaxUint32, "4294967295"},
	}
	for _, tc := range uint32Cases {
		var buf [16]byte
		if got := string(AppendUint32(buf[:0], tc.in)); got != tc.want {
			t.Fatalf("AppendUint32(%d) = %q, want %q", tc.in, got, tc.want)
		}
	}
}

func TestItoaAndAppendItoa(t *testing.T) {
	cases := []struct {
		in   int
		want string
	}{
		{0, "0"},
		{42, "42"},
		{-1, "-1"},
		{math.MinInt32, "-2147483648"},
		{math.MaxInt32, "2147483647"},
		{math.MinInt, Itoa(math.MinInt)},
		{math.MaxInt, Itoa(math.MaxInt)},
	}
	for _, tc := range cases {
		if got := Itoa(tc.in); got != tc.want {
			t.Fatalf("Itoa(%d) = %q, want %q", tc.in, got, tc.want)
		}
		var buf [24]byte
		if got := string(AppendItoa(buf[:0], tc.in)); got != tc.want {
			t.Fatalf("AppendItoa(%d) = %q, want %q", tc.in, got, tc.want)
		}
	}
}

func TestHotPathDoesNotAllocate(t *testing.T) {
	var buf [64]byte
	if n := testing.AllocsPerRun(1000, func() {
		_ = AppendInt32(buf[:0], math.MinInt32)
	}); n != 0 {
		t.Fatalf("AppendInt32 allocated %v times per run", n)
	}
	if n := testing.AllocsPerRun(1000, func() {
		_ = AppendUint32(buf[:0], math.MaxUint32)
	}); n != 0 {
		t.Fatalf("AppendUint32 allocated %v times per run", n)
	}
	if n := testing.AllocsPerRun(1000, func() {
		_ = AppendItoa(buf[:0], math.MinInt)
	}); n != 0 {
		t.Fatalf("AppendItoa allocated %v times per run", n)
	}
}
