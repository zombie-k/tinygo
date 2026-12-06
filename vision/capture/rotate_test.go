package capture

import (
	"image"
	"image/color"
	"testing"
)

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

func TestRotateImage(t *testing.T) {
	src := image.NewRGBA(image.Rect(0, 0, 2, 3))
	red := color.RGBA{R: 255, A: 255}
	green := color.RGBA{G: 255, A: 255}
	blue := color.RGBA{B: 255, A: 255}
	src.SetRGBA(0, 0, red)
	src.SetRGBA(1, 0, green)
	src.SetRGBA(0, 2, blue)

	img180, err := RotateImage(src, 180)
	if err != nil {
		t.Fatalf("RotateImage(180): %v", err)
	}
	if img180.Bounds().Dx() != 2 || img180.Bounds().Dy() != 3 {
		t.Fatalf("180 bounds=%v", img180.Bounds())
	}
	if img180.At(1, 2) != red || img180.At(0, 2) != green || img180.At(1, 0) != blue {
		t.Fatalf("180 pixels mismatch")
	}

	img90, err := RotateImage(src, 90)
	if err != nil {
		t.Fatalf("RotateImage(90): %v", err)
	}
	if img90.Bounds().Dx() != 3 || img90.Bounds().Dy() != 2 {
		t.Fatalf("90 bounds=%v", img90.Bounds())
	}
	if img90.At(2, 0) != red || img90.At(2, 1) != green || img90.At(0, 0) != blue {
		t.Fatalf("90 pixels mismatch")
	}

	img270, err := RotateImage(src, 270)
	if err != nil {
		t.Fatalf("RotateImage(270): %v", err)
	}
	if img270.Bounds().Dx() != 3 || img270.Bounds().Dy() != 2 {
		t.Fatalf("270 bounds=%v", img270.Bounds())
	}
	if img270.At(0, 1) != red || img270.At(0, 0) != green || img270.At(2, 1) != blue {
		t.Fatalf("270 pixels mismatch")
	}
}
