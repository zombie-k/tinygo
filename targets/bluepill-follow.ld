MEMORY
{
    FLASH_TEXT (rw) : ORIGIN = 0x08000000, LENGTH = 64K
    RAM (xrw)       : ORIGIN = 0x20000000, LENGTH = 20K
}

/* follow 主协程栈：Link+速度环+协议单拍较深，默认 bluepill 2K 不够。 */
_stack_size = 6K;

INCLUDE "targets/arm.ld"