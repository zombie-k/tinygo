package line

// FormatLevels 将 5 路原始电平格式化为 " 1 0 1 0 1"（主机可单测）。
func FormatLevels(raw [5]bool) string {
	var buf [10]byte
	for i, high := range raw {
		buf[i*2] = ' '
		if high {
			buf[i*2+1] = '1'
		} else {
			buf[i*2+1] = '0'
		}
	}
	return string(buf[:])
}

// PackMask 将 5 路低有效取反后的压线数组打包为低 5 位掩码（bit0..4）。
func PackMask(active [5]bool) uint8 {
	var m uint8
	for i, on := range active {
		if on {
			m |= 1 << uint(i)
		}
	}
	return m
}
