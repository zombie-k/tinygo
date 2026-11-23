package remote

/*
************************************************
0xBA45FF00 ：开关	0xB946FF00 ：Mode	0xB847FF00 ：静音
0xBB44FF00 ：下一首	0xBF40FF00 ：快退	0xBC43FF00 ：快进
0xF807FF00 ：EQ		0xEA15FF00 ：VOL-	0xF609FF00 ：VOL+
0xE916FF00 ：0		0xE619FF00 ：RPT	0xF20DFF00 ：U/SD
0xF30CFF00 ：1		0xE718FF00 ：2		0xA15EFF00 ：3
0xF708FF00 ：4		0xE31CFF00 ：5		0xA55AFF00 ：6
0xBD42FF00 ：7		0xAD52FF00 ：8		0xB54AFF00 ：9

	************************************************
*/

const (
	KeyOnOff    = 0xBA45FF00
	KeyMode     = 0xB946FF00
	KeyMute     = 0xB847FF00
	KeyNext     = 0xBB44FF00
	KeyBackward = 0xBF40FF00
	KeyForward  = 0xBC43FF00
	KeyEQ       = 0xF807FF00
	KeyVolDecr  = 0xEA15FF00
	KeyVolIncr  = 0xF609FF00
	Key0        = 0xE619FF00
	KeyRPT      = 0xE619FF00
	KeySD       = 0xF20DFF00
	Key1        = 0xF30CFF00
	Key2        = 0xE718FF00
	Key3        = 0xA15EFF00
	Key4        = 0xF708FF00
	Key5        = 0xE31CFF00
	Key6        = 0xA55AFF00
	Key7        = 0xBD42FF00
	Key8        = 0xAD52FF00
	Key9        = 0xB54AFF00
)
