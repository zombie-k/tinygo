package tool

// Itoa 整数转字符串，支持负数。
func Itoa(val int) string {
	if val == 0 {
		return "0"
	}
	neg := val < 0
	var u uint
	if neg {
		u = uint(-val)
	} else {
		u = uint(val)
	}
	var buf [20]byte
	i := len(buf)
	for u > 0 {
		i--
		buf[i] = byte('0' + u%10)
		u /= 10
	}
	if neg {
		i--
		buf[i] = '-'
	}
	return string(buf[i:])
}

// BoolStr 返回小写布尔字符串，替代 strconv.FormatBool 以节省 Flash。
func BoolStr(v bool) string {
	if v {
		return "true"
	}
	return "false"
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
