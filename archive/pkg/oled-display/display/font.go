package display

import (
	"embed"
	"errors"
)

//go:embed fonts/font5x7.bin
var fontFS embed.FS

// Font5x7 5x7字体
type Font5x7 struct {
	data []byte
}

// NewFont5x7 创建5x7字体
func NewFont5x7() (*Font5x7, error) {
	data, err := fontFS.ReadFile("fonts/font5x7.bin")
	if err != nil {
		return nil, err
	}

	// 验证字体数据
	if len(data) != 95*5 {
		return nil, errors.New("invalid font file size")
	}

	return &Font5x7{data: data}, nil
}

// GetChar 获取字符数据
func (f *Font5x7) GetChar(ch byte) []byte {
	if ch < 32 || ch > 126 {
		return nil
	}

	offset := int(ch-32) * 5
	if offset+5 > len(f.data) {
		return nil
	}

	return f.data[offset : offset+5]
}

// CharWidth 字符宽度
func (f *Font5x7) CharWidth() int {
	return 5
}

// CharHeight 字符高度
func (f *Font5x7) CharHeight() int {
	return 7
}

// LineSpacing 行间距
func (f *Font5x7) LineSpacing() int {
	return 8
}

// Font 全局字体实例
var font *Font5x7

// init 初始化字体
func init() {
	var err error
	font, err = NewFont5x7()
	if err != nil {
		// 使用默认字体数据
		font = &Font5x7{}
	}
}
