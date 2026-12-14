package capture

import "testing"

func TestNormalizeRotateDeg(t *testing.T) {
	cases := []struct {
		in      int
		want    int
		wantErr bool
	}{
		{0, 0, false},
		{90, 90, false},
		{180, 180, false},
		{270, 270, false},
		{360, 0, false},
		{-90, 270, false},
		{-180, 180, false},
		{45, 0, true},
		{181, 0, true},
	}
	for _, tc := range cases {
		got, err := NormalizeRotateDeg(tc.in)
		if (err != nil) != tc.wantErr {
			t.Fatalf("NormalizeRotateDeg(%d) err=%v wantErr=%v", tc.in, err, tc.wantErr)
		}
		if err == nil && got != tc.want {
			t.Fatalf("NormalizeRotateDeg(%d) = %d, want %d", tc.in, got, tc.want)
		}
	}
}
