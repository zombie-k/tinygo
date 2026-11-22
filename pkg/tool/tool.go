// Package tool 提供不依赖 strconv/fmt 的轻量字符串与数值工具，
// 用于在 Flash/RAM 紧张的 MCU 上替代重量级的格式化库。
package tool

// Itoa 整数转字符串，支持负数。
//
// 算法：从整数最低位开始反复“取模取余、除以 10”，把得到的 ASCII
// 数字从缓冲区末尾向前填充，因此无需事后反转。负数先取绝对值再处理，
// 最后在最前面补 '-'。
//
// 缓冲区固定为 20 字节：64 位有符号整数最多 19 位数字，加负号共 20 位，
// 定长数组位于栈上，不产生堆分配。对最小负数（如 -2^63），-val 在
// 补码下回绕为自身，转 uint 后恰为其幅值 2^63，算法仍然正确。
// 返回的 string 从 buf[i:] 构造，只复制实际长度。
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

// digits 是十六进制数字查找表，下标 0..15 对应字符 0..9、A..F。
var digits = "0123456789ABCDEF"

// HexString 把 32 位整数格式化为固定 8 位、带 0x 前缀的大写十六进制串，
// 例如 0x0000002A。从最高半字节（bit31..28）向最低半字节遍历，
// 用右移 + 0xF 掩码取出每个 nibble，再查 digits 表转为字符。
func HexString(code uint32) string {
	str := "0x"
	for i := 7; i >= 0; i-- {
		shift := i * 4
		val := (code >> shift) & 0xF
		str += string('0' + digits[val])
	}
	return str
}

// Clamp16 把 16 位有符号值限制在 [-100, 100] 区间（常用于百分比
// 油门/转向量），超出范围时饱和到边界，否则原样返回。
func Clamp16(x int16) int16 {
	if x > 100 {
		return 100
	}
	if x < -100 {
		return -100
	}
	return x
}
