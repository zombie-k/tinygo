// Command compilecheck 是临时编译检查 app：只做 blank import，确保
// firmware/internal 下的包能被 TinyGo 针对 bluepill 编译通过。不烧录。
package main

import (
	_ "github.com/zombie-k/tinygo/firmware/internal/board"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/dwt"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/encoder"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/motor"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/mpu6050"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/oled"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/oled/fb"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/ps2"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/servo"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/tracking"
	_ "github.com/zombie-k/tinygo/firmware/internal/drivers/ultrasonic"
)

func main() {}
