MEMORY
{
    FLASH_TEXT (rw) : ORIGIN = 0x08000000, LENGTH = 64K
    RAM (xrw)       : ORIGIN = 0x20000000, LENGTH = 20K
}

/* 生产固件主协程栈：单拍含控制/避障/速度环/协议批处理/OLED 绘图，扩至 4KB 防默认 2KB 溢出。 */
_stack_size = 4K;

INCLUDE "targets/arm.ld"
