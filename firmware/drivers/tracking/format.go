package tracking

import "github.com/zombie-k/tinygo/pkg/textfmt"

// FormatLevels 把五路原始电平格式化为 " 1 0 1 0 1"；主机可单测。
func FormatLevels(raw [5]bool) string {
	state := ""
	for i := range raw {
		v := 0
		if raw[i] {
			v = 1
		}
		state += " " + textfmt.Itoa(v)
	}
	return state
}
