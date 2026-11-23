package tracking

/*
================================================================================
5 路权重与计算（先看这里）
================================================================================
下标 i      0      1      2      3      4
位置       最左   左中   正中   右中   最右
权重      +200   +100     0    -100   -200
--------------------------------------------------------------------------------
error = Σ(压线路的权重) / 压线路数
mask  = bit i 置 1（i 压线）
全白：error=0, mask=0
示例：仅最左 → +200；最左+左中 → +150；正中 → 0；最右 → -200。
================================================================================
*/

// Weights 是 5 路循迹从左到右的权重。
var Weights = [5]int32{200, 100, 0, -100, -200}

// Compute 根据 5 路压线状态计算误差与掩码。
func Compute(pins [5]bool) Reading {
	var sum int32
	var mask uint16
	active := 0
	for i, on := range pins {
		if !on {
			continue
		}
		sum += Weights[i]
		mask |= 1 << uint(i)
		active++
	}
	var err int32
	if active > 0 {
		err = sum / int32(active)
	}
	return Reading{Error: err, Mask: mask, Pins: pins, Active: active}
}

// PinState 返回便于 OLED 显示的五路状态，例如 " 1 0 0 1 0"。
func PinState(pins [5]bool) string {
	s := ""
	for _, on := range pins {
		if on {
			s += " 1"
		} else {
			s += " 0"
		}
	}
	return s
}
