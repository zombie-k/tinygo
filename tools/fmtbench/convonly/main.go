//go:build tinygo

package main

import "strconv"

var sink string
var n int

func main() {
	sink = strconv.Itoa(n)
	for {
		n++
		sink = strconv.Itoa(n)
	}
}