package line

// FormatLevels 把五路原始电平格式化为 " 1 0 1 0 1"；主机可单测。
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
