// Package textfmt 提供不依赖 strconv/fmt 的整数十进制格式化工具（固件与宿主机共用）。
//
// 核心约束：
//   - 严禁使用 uint64/int64 除法，避免在 32 位 Cortex-M3（STM32F103）上引入 __aeabi_uldivmod 软除法；
//   - AppendInt32 / AppendUint32 严格使用 32 位硬件 UDIV 指令；
//   - AppendItoa 使用平台原生 uint（Cortex-M3 上为 32 位，64 位宿主机上为 64 位），覆盖完整 int 范围含 MinInt；
//   - 所有 Append* 函数在 dst 容量充足时严格 0 allocs/op，可用于 OLED 与串口热路径。
package textfmt

// AppendUint32 将 u（uint32）以十进制追加到 dst，严格 32 位无符号运算，零堆分配。
func AppendUint32(dst []byte, u uint32) []byte {
	if u == 0 {
		return append(dst, '0')
	}
	var buf [10]byte
	i := len(buf)
	for u >= 10 {
		i--
		q := u / 10
		buf[i] = byte(u-q*10) + '0'
		u = q
	}
	i--
	buf[i] = byte(u) + '0'
	return append(dst, buf[i:]...)
}

// AppendInt32 将 v（int32，含 -2147483648）以十进制追加到 dst，严格 32 位运算，零堆分配。
func AppendInt32(dst []byte, v int32) []byte {
	if v == 0 {
		return append(dst, '0')
	}
	neg := v < 0
	var u uint32
	if neg {
		// 用 -(v+1)+1 在 uint32 内求 |v|，安全处理 math.MinInt32 (-2147483648) 不溢出。
		u = uint32(-(v + 1)) + 1
	} else {
		u = uint32(v)
	}
	var buf [11]byte
	i := len(buf)
	for u >= 10 {
		i--
		q := u / 10
		buf[i] = byte(u-q*10) + '0'
		u = q
	}
	i--
	buf[i] = byte(u) + '0'
	if neg {
		i--
		buf[i] = '-'
	}
	return append(dst, buf[i:]...)
}

// AppendItoa 将 v（平台原生 int，含 MinInt）以十进制追加到 dst。
// 使用原生 uint（在 STM32F103 上为 32 位，杜绝 64 位软除法），dst 容量充足时零堆分配。
func AppendItoa(dst []byte, v int) []byte {
	if v == 0 {
		return append(dst, '0')
	}
	neg := v < 0
	var u uint
	if neg {
		u = uint(-(v + 1)) + 1
	} else {
		u = uint(v)
	}
	var buf [20]byte
	i := len(buf)
	for u >= 10 {
		i--
		q := u / 10
		buf[i] = byte(u-q*10) + '0'
		u = q
	}
	i--
	buf[i] = byte(u) + '0'
	if neg {
		i--
		buf[i] = '-'
	}
	return append(dst, buf[i:]...)
}

// Itoa32 将 int32 格式化为十进制字符串（单次字符串分配）。
func Itoa32(v int32) string {
	var buf [11]byte
	return string(AppendInt32(buf[:0], v))
}

// Itoa 将 int 格式化为十进制字符串（覆盖完整 int 范围，单次字符串分配）。
func Itoa(v int) string {
	var buf [20]byte
	return string(AppendItoa(buf[:0], v))
}
