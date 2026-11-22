// Command compilecheck 是临时编译检查 app：只做 blank import，确保
// firmware/internal 下的包能被 TinyGo 针对 bluepill 编译通过。不烧录。
package main

import (
	_ "github.com/zombie-k/tinygo/firmware/internal/board"
)

func main() {}
