    .section .text.init
    .global _start
_start:
    li   sp, 0x20000        /* dinh RAM 128 KB */
    call main
1:  j    1b
