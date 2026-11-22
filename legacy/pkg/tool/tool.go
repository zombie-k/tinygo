package tool

import "github.com/zombie-k/tinygo/pkg/textfmt"

// Itoa 整数转字符串辅助函数（支持负数）
func Itoa(val int) string {
	return textfmt.Itoa(val)
}

var digits = "0123456789ABCDEF"

func HexString(code uint32) string {
	str := "0x"

	for i := 7; i >= 0; i-- {
		shift := i * 4
		val := (code >> shift) & 0xF
		str += string('0' + digits[val])
	}
	return str
}

func Clamp16(x int16) int16 {
	if x > 100 {
		return 100
	}
	if x < -100 {
		return -100
	}
	return x
}
