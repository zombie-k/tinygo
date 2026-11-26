//go:build tinygo

package main

import "github.com/zombie-k/tinygo/pkg/textfmt"

var sink string

func main() {
	sink = textfmt.Itoa(42)
	for {
	}
}