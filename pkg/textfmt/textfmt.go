// Package textfmt provides dependency-free integer formatting helpers.
//
// It intentionally avoids strconv so it can be shared by firmware and host
// code and tested on the host.
package textfmt

const hexDigits = "0123456789ABCDEF"

// Itoa converts v to its decimal string representation.
//
// Negative values are handled, including the minimum int, whose magnitude is
// not representable as an int. The magnitude is computed in uint64 via
// -(v+1)+1 to avoid overflow.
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

	// 20 bytes hold the digits of math.MaxUint64 (20 digits) and cover the
	// negative minimum int (19 digits plus a sign).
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
	return string(buf[i:])
}

// AppendItoa appends the decimal representation of v to dst and returns the
// extended slice. It reuses dst's capacity and allocates nothing when the
// capacity is sufficient, so it is safe on the display hot path.
//
// Negative values are handled, including the minimum int, whose magnitude is
// not representable as an int (the magnitude is computed in uint64 via
// -(v+1)+1, exactly like Itoa).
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

// HexString formats v as "0x" followed by eight uppercase hexadecimal digits.
func HexString(v uint32) string {
	var buf [10]byte
	buf[0] = '0'
	buf[1] = 'x'
	for i := 0; i < 8; i++ {
		shift := uint(28 - 4*i)
		buf[2+i] = hexDigits[(v>>shift)&0xF]
	}
	return string(buf[:])
}

// Clamp16 limits v to the range [-100, 100] and converts it to int16.
func Clamp16(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}
