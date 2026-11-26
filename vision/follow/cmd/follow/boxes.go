//go:build ort

package main

import (
	"fmt"
	"image"
	"image/color"
	"image/draw"
	"image/jpeg"
	"math"
	"os"
	"path/filepath"
	"strings"

	"github.com/zombie-k/tinygo/vision/follow"
)

// 5×7 点阵，只够把分数写在框角上。从高位到低位，每行 5 个点。
var glyph = map[byte][7]byte{
	'0': {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E},
	'1': {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E},
	'2': {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F},
	'3': {0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E},
	'4': {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02},
	'5': {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E},
	'6': {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E},
	'7': {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08},
	'8': {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E},
	'9': {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C},
	'.': {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C},
}

var boxColors = []color.RGBA{
	{R: 255, G: 32, B: 32, A: 255},
	{R: 32, G: 220, B: 64, A: 255},
	{R: 32, G: 144, B: 255, A: 255},
	{R: 255, G: 200, B: 32, A: 255},
}

// boxesPath 把 vision/img/1.jpg 写成同目录的 vision/img/1.boxes.jpg。
func boxesPath(in string) string {
	ext := filepath.Ext(in)
	return strings.TrimSuffix(in, ext) + ".boxes.jpg"
}

// saveBoxes 把 YOLO 的人框和分数画回原图。框可能伸出画面，只画落在图内的部分。
func saveBoxes(src image.Image, boxes []follow.Box, path string) error {
	b := src.Bounds()
	dst := image.NewRGBA(b)
	draw.Draw(dst, b, src, b.Min, draw.Src)
	thick := b.Dx() / 250
	if thick < 2 {
		thick = 2
	}
	if thick > 8 {
		thick = 8
	}
	for i, box := range boxes {
		c := boxColors[i%len(boxColors)]
		x0, y0, x1, y1, ok := clipBox(b, box)
		if !ok {
			continue
		}
		stroke(dst, x0, y0, x1, y1, thick, c)
		drawLabel(dst, x0, y0, thick, fmt.Sprintf("%.3f", box.Score), c)
	}
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	return jpeg.Encode(f, dst, &jpeg.Options{Quality: 90})
}

func clipBox(b image.Rectangle, box follow.Box) (x0, y0, x1, y1 int, ok bool) {
	x0 = int(math.Floor(box.X))
	y0 = int(math.Floor(box.Y))
	x1 = int(math.Ceil(box.X + box.W))
	y1 = int(math.Ceil(box.Y + box.H))
	if x0 < b.Min.X {
		x0 = b.Min.X
	}
	if y0 < b.Min.Y {
		y0 = b.Min.Y
	}
	if x1 > b.Max.X {
		x1 = b.Max.X
	}
	if y1 > b.Max.Y {
		y1 = b.Max.Y
	}
	return x0, y0, x1, y1, x1 > x0 && y1 > y0
}

func stroke(img *image.RGBA, x0, y0, x1, y1, thick int, c color.RGBA) {
	for t := 0; t < thick; t++ {
		hLine(img, x0, x1, y0+t, c)
		hLine(img, x0, x1, y1-1-t, c)
		vLine(img, y0, y1, x0+t, c)
		vLine(img, y0, y1, x1-1-t, c)
	}
}

func hLine(img *image.RGBA, x0, x1, y int, c color.RGBA) {
	if y < img.Rect.Min.Y || y >= img.Rect.Max.Y {
		return
	}
	for x := x0; x < x1; x++ {
		if x >= img.Rect.Min.X && x < img.Rect.Max.X {
			img.SetRGBA(x, y, c)
		}
	}
}

func vLine(img *image.RGBA, y0, y1, x int, c color.RGBA) {
	if x < img.Rect.Min.X || x >= img.Rect.Max.X {
		return
	}
	for y := y0; y < y1; y++ {
		if y >= img.Rect.Min.Y && y < img.Rect.Max.Y {
			img.SetRGBA(x, y, c)
		}
	}
}

func drawLabel(img *image.RGBA, x, y, scale int, text string, c color.RGBA) {
	if scale < 2 {
		scale = 2
	}
	gw, gh := 6*scale, 8*scale
	if y-gh-scale < img.Rect.Min.Y {
		y = y + scale
	} else {
		y = y - gh - scale
	}
	for i := 0; i < len(text); i++ {
		bits, ok := glyph[text[i]]
		if !ok {
			continue
		}
		ox := x + i*gw
		for row := 0; row < 7; row++ {
			for col := 0; col < 5; col++ {
				if bits[row]&(1<<uint(4-col)) == 0 {
					continue
				}
				for dy := 0; dy < scale; dy++ {
					for dx := 0; dx < scale; dx++ {
						px, py := ox+col*scale+dx, y+row*scale+dy
						if image.Pt(px, py).In(img.Rect) {
							img.SetRGBA(px, py, c)
						}
					}
				}
			}
		}
	}
}
