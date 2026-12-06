package capture

import (
	"fmt"
	"image"
)

// NormalizeRotateDeg 将画面顺时针旋转角度归一化到 {0, 90, 180, 270}；
// 支持负角度（如 -90 → 270、-180 → 180），非 90° 倍数返回错误。
func NormalizeRotateDeg(deg int) (int, error) {
	if deg%90 != 0 {
		return 0, fmt.Errorf("capture: unsupported rotate=%d (want 0, 90, 180, or 270)", deg)
	}
	norm := ((deg % 360) + 360) % 360
	return norm, nil
}

// RotateImage 对标准 image.Image 做顺时针 0/90/180/270° 旋转（主要用于 -image 离线照片测试）。
// deg=0 时原样返回 src，零拷贝。
func RotateImage(src image.Image, deg int) (image.Image, error) {
	norm, err := NormalizeRotateDeg(deg)
	if err != nil {
		return nil, err
	}
	if norm == 0 || src == nil {
		return src, nil
	}
	b := src.Bounds()
	w, h := b.Dx(), b.Dy()
	var dst *image.RGBA
	switch norm {
	case 90:
		dst = image.NewRGBA(image.Rect(0, 0, h, w))
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				dst.Set(h-1-y, x, src.At(b.Min.X+x, b.Min.Y+y))
			}
		}
	case 180:
		dst = image.NewRGBA(image.Rect(0, 0, w, h))
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				dst.Set(w-1-x, h-1-y, src.At(b.Min.X+x, b.Min.Y+y))
			}
		}
	case 270:
		dst = image.NewRGBA(image.Rect(0, 0, h, w))
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				dst.Set(y, w-1-x, src.At(b.Min.X+x, b.Min.Y+y))
			}
		}
	}
	return dst, nil
}
