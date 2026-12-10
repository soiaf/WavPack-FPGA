/* SPDX-License-Identifier: BSD-3-Clause */
# start.S -- the menu processor's start (gbpk_menu.v): the stack at the top of the program's RAM, then main (2026-12-08). BSD.
    .section .text.start
    .global _start
_start:
    la   sp, __stack_top
    la   a0, __bss_start
    la   a1, __bss_end
1:  bgeu a0, a1, 2f
    sw   zero, 0(a0)
    addi a0, a0, 4
    j    1b
2:  call main
3:  j    3b
