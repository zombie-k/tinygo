package tool

// Itoa 整数转字符串辅助函数
func Itoa(val int) string {
	if val == 0 {
		return "0"
	}
	s := ""
	for val > 0 {
		digit := val % 10
		s = string('0'+byte(digit)) + s
		val = val / 10
	}
	return s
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
