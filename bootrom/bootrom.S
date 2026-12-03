.section .initial_jump
.global _start

.align 4
_start:
    li sp, 0x83800000
    call main

    li x1, 0x80000000
    li x11, 0x83fffa00
    jalr x0, x1, 0

//_stop:
//    j _stop
