MEMORY
{
    FLASH_TEXT (rw) : ORIGIN = 0x08000000, LENGTH = 64K
    RAM (xrw)       : ORIGIN = 0x20000000, LENGTH = 20K
}

/* 系统/ISR MSP 栈 2KB 足够；goroutine 实际栈由 bluepill-follow.json 的 default-stack-size (4096) 决定。 */
_stack_size = 2K;

INCLUDE "targets/arm.ld"