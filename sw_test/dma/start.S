    .section .text.init
    .global _start
_start:
    li   sp, 0x10000        /* dinh RAM 64 KB */
    call main
1:  j    1b
