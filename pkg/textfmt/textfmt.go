// Package textfmt 提供不依赖 strconv 的整数格式化工具，固件与上位机共用。
// 用途：OLED 显示、串口调试与测试断言；所有函数为纯计算，无全局状态。
// 内存：Itoa/HexString 各返回一个 string（一次分配）；AppendItoa 写入
// 调用方缓冲，容量足够时零分配，用于显示热路径。
// 数值边界：Itoa/AppendItoa 覆盖完整 int 范围（含 math.MinInt）；
// HexString 固定输出 "0x" + 8 位大写 16 进制。
// 不引入 strconv 是为了控制 TinyGo 固件体积，并让同一实现可在主机测试。
package textfmt

// HEX_DIGITS 是 16 进制大写数字表，下标 0..15 对应 0..F。
const HEX_DIGITS = "0123456789ABCDEF"

// Itoa 将 v 转换为十进制字符串。
//
// 负值（包括最小 int）也能正确处理：最小 int 的绝对值无法用 int 表示，
// 因此先算 -(v+1)（对 MinInt 不会溢出），转成 uint64 后再 +1，得到 |v|：
//
//	u = uint64(-(v + 1)) + 1
//
// 例如 int32 的 MinInt：-(v+1) = 2147483647，+1 后在 uint64 中为 2147483648。
func Itoa(v int) string {
	if v == 0 {
		return "0"
	}

	neg := v < 0
	var u uint64
	if neg {
		u = uint64(-(v + 1)) + 1
	} else {
		u = uint64(v)
	}

	// 20 字节足以容纳 math.MaxUint64 的 20 位数字；最小 int 是 19 位数字
	// 加一个负号。从缓冲区尾部向前填，最后取 buf[i:] 切片。
	var buf [20]byte
	i := len(buf)
	for u >= 10 {
		i--
		buf[i] = byte(u%10) + '0' // 取最低位
		u /= 10
	}
	i--
	buf[i] = byte(u) + '0'
	if neg {
		i--
		buf[i] = '-'
	}
	return string(buf[i:]) // 唯一一次堆分配
}

// AppendItoa 把 v 的十进制表示追加到 dst 并返回扩展后的切片。数字先在栈上
// 的固定 [20]byte 中生成，再 append 到 dst：复用 dst 容量，容量足够时零分配，
// 可安全用于 OLED 显示热路径；容量不足时由 append 自身扩容一次。
//
// 负值（含最小 int）处理方式与 Itoa 相同：用 -(v+1)+1 在 uint64 中求 |v|，
// 避免 int 溢出。
func AppendItoa(dst []byte, v int) []byte {
	if v == 0 {
		return append(dst, '0')
	}

	neg := v < 0
	var u uint64
	if neg {
		u = uint64(-(v + 1)) + 1
	} else {
		u = uint64(v)
	}

	var buf [20]byte
	i := len(buf)
	for u >= 10 {
		i--
		buf[i] = byte(u%10) + '0'
		u /= 10
	}
	i--
	buf[i] = byte(u) + '0'
	if neg {
		i--
		buf[i] = '-'
	}
	return append(dst, buf[i:]...)
}

// HexString 将 v 格式化为 "0x" 加 8 位大写 16 进制（固定宽度，便于日志对齐）。
// 从最高 nibble 开始，移位量为 28-4*i，逐个取 (v>>shift)&0xF 查表。
func HexString(v uint32) string {
	var buf [10]byte
	buf[0] = '0'
	buf[1] = 'x'
	for i := 0; i < 8; i++ {
		shift := uint(28 - 4*i)
		buf[2+i] = HEX_DIGITS[(v>>shift)&0xF]
	}
	return string(buf[:])
}

// Clamp16 将 v 夹到 [-100,100] 并转换为 int16；对应执行器百分比范围，
// 越界值饱和而不是回绕。
func Clamp16(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}
