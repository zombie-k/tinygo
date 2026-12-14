// Package textfmt 提供不依赖 strconv 的整数格式化工具，固件与上位机共用。
// 用途：OLED 显示、串口调试与测试断言；所有函数为纯计算，无全局状态。
// 内存：Itoa 返回一个 string（一次分配）；AppendItoa 写入调用方缓冲，容量足够时零分配，用于显示热路径。
// 数值边界：Itoa/AppendItoa 覆盖完整 int 范围（含 math.MinInt）。
// 不引入 strconv 是为了控制 TinyGo 固件体积，并让同一实现可在主机测试。
package textfmt

// Itoa 将 v 转换为十进制字符串（覆盖完整 int 范围，含 math.MinInt）。
func Itoa(v int) string {
	var buf [20]byte
	return string(AppendItoa(buf[:0], v))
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
